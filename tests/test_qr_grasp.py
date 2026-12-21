"""Offline regression tests for QR identity, geometry, and motion gating."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2
import numpy as np

from communication.qr_runtime import QRRecognitionRuntime
from utils.qr_grasp import (camera_marker_in_base, load_config, plan_grasp, read_robot_pose,
                            sdk_pose_from_tcp, set_marker_size, teach_center_tcp, teach_marker_tcp,
                            tcp_pose_from_sdk, validate_motion_config)
from utils.rigid_transform import inverse, pose_difference, pose_to_transform, transform, transform_to_pose
from vision.qr_pose import QRPoseDetector


def calibrated_config():
    config = load_config()
    # 测试用例按 TCP 位姿语义构造观测，避免依赖模板文件的 robot_pose_frame
    config.update(calibration_version="test_fixture", robot_pose_frame="tcp",
                  T_flange_camera=np.eye(4).tolist(), T_flange_tcp=np.eye(4).tolist())
    config["motion"].update(enabled=True, workspace_min_m=[-1,-1,0], workspace_max_m=[1,1,1],
                            settle_seconds=0, stable_frame_count=3)
    for index, can in enumerate(config["cans"].values()):
        offset = np.eye(4)
        offset[:3, 3] = [index*0.02,0,-0.1]
        can.update(size_verified=True, calibrated=True, T_marker_tcp=offset.tolist(),
                   approach_offset_tcp_m=[0,0,-0.05], lift_offset_base_m=[0,0,0.05])
    return config


def explicit_center_config():
    config = calibrated_config()
    for can in config["cans"].values():
        can["T_center_tcp"] = can.pop("T_marker_tcp")
        can["grasp_center_offset_marker_m"] = [-0.05, 0, 0]
        can["approach_offset_marker_m"] = [0, 0, -0.08]
    return config


class CalibrationWizardTests(unittest.TestCase):
    def test_apply_tcp_distance_updates_only_z(self):
        from scripts.qr_calibrate import apply_tcp_distance

        config = load_config()
        helper = config["T_flange_tcp"]
        apply_tcp_distance(config, 275)
        self.assertAlmostEqual(config["T_flange_tcp"][2][3], 0.275)
        self.assertEqual(config["T_flange_tcp"][0][3], helper[0][3])
        self.assertEqual(config["T_flange_tcp"][1][3], helper[1][3])
        with self.assertRaises(ValueError):
            apply_tcp_distance(config, 0)


class QRGeometryTests(unittest.TestCase):
    def test_explicit_center_and_qr_z_approach_geometry(self):
        config = explicit_center_config()
        detected = {"payload": "CAN_A", "pose_valid": True,
                    "T_camera_marker": pose_to_transform([.05, 0, .2, 0, 0, 0]).tolist()}
        plan = plan_grasp(config, detected, [0, 0, .3, 0, 0, 0])
        self.assertAlmostEqual(plan["grasp_pose"][0], 0.0)
        self.assertAlmostEqual(plan["grasp_pose"][2], 0.4)
        self.assertAlmostEqual(plan["pre_grasp_pose"][0], 0.0)
        self.assertAlmostEqual(plan["pre_grasp_pose"][2], 0.32)
        self.assertEqual(plan["approach_direction"], "negative_qr_z_to_target")
        self.assertAlmostEqual(plan["gripper"]["open_length_m"], .30)
        self.assertAlmostEqual(plan["gripper"]["closed_length_m"], .25)
    def test_size_change_invalidates_dependent_calibration(self):
        config = calibrated_config()
        set_marker_size(config, "CAN_A", 22.1)
        self.assertIsNone(config["T_flange_camera"])
        self.assertFalse(config["motion"]["enabled"])
        for can in config["cans"].values():
            self.assertFalse(can["calibrated"])
            self.assertIsNone(can["T_marker_tcp"])
        self.assertTrue(config["cans"]["CAN_A"]["size_verified"])
        config = calibrated_config()
        set_marker_size(config, "CAN_B", config["cans"]["CAN_B"]["marker_size_m"] * 1000)
        self.assertIsNotNone(config["T_flange_camera"])
        self.assertTrue(config["cans"]["CAN_A"]["calibrated"])

    def test_rigid_pose_roundtrip_and_invalid_rotation(self):
        for pose in ([.1,.2,.3,.4,-.5,.6], [.1,0,0,.3,np.pi/2,.7], [0,0,0,-.6,-np.pi/2,.2]):
            expected = pose_to_transform(pose)
            np.testing.assert_allclose(pose_to_transform(transform_to_pose(expected)), expected, atol=1e-8)
        invalid = np.eye(4)
        invalid[0, 0] = -1
        with self.assertRaises(ValueError):
            transform(invalid)

    def test_qr_id_and_canonical_corners_under_rotations(self):
        detector = QRPoseDetector(load_config()["cans"])
        symbol = cv2.QRCodeEncoder_create().encode("CAN_A")
        image = cv2.resize(cv2.copyMakeBorder(symbol,6,6,6,6,cv2.BORDER_CONSTANT,value=255), None, fx=12, fy=12, interpolation=cv2.INTER_NEAREST)
        first = detector.detect(image)
        self.assertEqual(first[0]["payload"], "CAN_A")
        corners = np.array(first[0]["corners"])
        for turns in range(4):
            rotated = np.ascontiguousarray(np.rot90(image, turns))
            found = detector.detect(rotated)
            self.assertEqual(found[0]["payload"], "CAN_A")
            expected = corners.copy()
            for _ in range(turns):
                expected = np.column_stack([expected[:,1], image.shape[1]-1-expected[:,0]])
            np.testing.assert_allclose(found[0]["corners"], expected, atol=2)

    def test_projected_pose_and_depth_rejection(self):
        detector = QRPoseDetector(load_config()["cans"], {"min_edge_px":10})
        camera = np.array([[900,0,640],[0,900,360],[0,0,1]],float)
        expected = pose_to_transform([.01,-.015,.35,.12,-.2,.3])
        points = cv2.projectPoints(detector.object_points(.022), cv2.Rodrigues(expected[:3,:3])[0], expected[:3,3], camera, np.zeros(5))[0].reshape(4,2)
        result = detector.estimate_pose(points,.022,camera,np.zeros(5))
        self.assertTrue(result["pose_valid"],result)
        distance, angle = pose_difference(result["T_camera_marker"],expected)
        self.assertLess(distance,1e-6)
        self.assertLess(angle,.01)
        wrong_depth=np.full((720,1280),900,np.uint16)
        result=detector.estimate_pose(points,.022,camera,np.zeros(5),wrong_depth,.001)
        self.assertEqual(result["reason"],"qr_depth_mismatch")
        with self.assertRaisesRegex(ValueError,"qr_target_ambiguous"):
            detector.select([{"known":True,"payload":"CAN_A"},{"known":True,"payload":"CAN_A"}],"CAN_A")
        with self.assertRaisesRegex(ValueError,"qr_target_not_found"):
            detector.select([{"known":False,"payload":"UNKNOWN"}])

    def test_eye_in_hand_teach_and_two_profiles(self):
        config=calibrated_config()
        config["T_flange_camera"]=pose_to_transform([.03,-.01,.06,.1,.2,-.3]).tolist()
        config["T_flange_tcp"]=pose_to_transform([0,0,.12,0,0,.1]).tolist()
        tcp_pose=[.2,.1,.3,.2,-.1,.4]
        observed=pose_to_transform([.02,0,.25,.1,.2,.3])
        expected=pose_to_transform(tcp_pose) @ inverse(config["T_flange_tcp"]) @ np.array(config["T_flange_camera"]) @ observed
        np.testing.assert_allclose(camera_marker_in_base(config,tcp_pose,observed),expected)
        target=[.35,.05,.35,-.1,.2,.4]
        observation={"robot_pose":tcp_pose,"robot_pose_frame":"tcp","marker_size_m":config["cans"]["CAN_A"]["marker_size_m"],
                     "detection":{"payload":"CAN_A","pose_valid":True,"T_camera_marker":observed.tolist()}}
        taught=teach_marker_tcp(config,"CAN_A",observation,target)
        np.testing.assert_allclose(expected @ taught,pose_to_transform(target),atol=1e-10)
        centered = teach_center_tcp(config, "CAN_A", observation, target)
        center_offset = np.eye(4)
        center_offset[:3, 3] = [-.05, 0, 0]
        np.testing.assert_allclose(expected @ center_offset @ centered, pose_to_transform(target), atol=1e-10)
        config=calibrated_config()
        for payload in ("CAN_A","CAN_B"):
            detected={"payload":payload,"pose_valid":True,"T_camera_marker":pose_to_transform([.05,0,.2,0,0,0]).tolist()}
            plan=plan_grasp(config,detected,[0,0,.3,0,0,0])
            self.assertAlmostEqual(plan["grasp_pose"][0],.05 if payload=="CAN_A" else .07)
            self.assertAlmostEqual(plan["grasp_pose"][2],.4)
        config["motion"]["workspace_max_m"]=[.01,.01,.1]
        with self.assertRaisesRegex(ValueError,"workspace"):
            plan_grasp(config,detected,[0,0,.3,0,0,0])
        disabled = load_config()
        disabled["motion"]["enabled"] = False
        with self.assertRaises(ValueError):
            validate_motion_config(disabled)

    def test_sdk_tool_frame_identity_and_tcp_conversion(self):
        class FakeRobot:
            def __init__(self, pose):
                self.pose = pose
            def get_current_pose(self):
                return self.pose

        config = calibrated_config()
        config["T_flange_tcp"] = pose_to_transform([0, 0, .12, 0, 0, .1]).tolist()
        config["T_sdk_tcp"] = np.eye(4).tolist()
        sdk_pose = [.2, .1, .3, .2, -.1, .4]
        config["robot_pose_frame"] = "flange"
        np.testing.assert_allclose(read_robot_pose(FakeRobot(sdk_pose), config), sdk_pose, atol=1e-10)
        config["robot_pose_frame"] = "tcp"
        tcp_pose = read_robot_pose(FakeRobot(sdk_pose), config)
        expected = transform_to_pose(pose_to_transform(sdk_pose) @ np.array(config["T_flange_tcp"]))
        np.testing.assert_allclose(tcp_pose, expected, atol=1e-10)
        np.testing.assert_allclose(sdk_pose_from_tcp(config, tcp_pose), sdk_pose, atol=1e-10)
        np.testing.assert_allclose(tcp_pose_from_sdk(config, sdk_pose), tcp_pose, atol=1e-10)

    def test_handeye_synthetic_fixed_target(self):
        from scripts.qr_tool import handeye
        config=calibrated_config()
        true_handeye=pose_to_transform([.04,-.02,.07,.1,-.2,.3])
        target=pose_to_transform([.3,.05,.7,.2,.1,.3])
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary)
            config_path=root/'config.json'
            config_path.write_text(json.dumps(config),encoding='utf-8')
            paths=[]
            for index in range(9):
                pose=[.03*index,.01*(index%3),.3,.12*index,.17*(index%3),-.1*(index%4)]
                camera_marker=inverse(true_handeye) @ inverse(pose_to_transform(pose)) @ target
                observation={"robot_pose":pose,"robot_pose_frame":"tcp","marker_size_m":config["cans"]["CAN_A"]["marker_size_m"],
                             "detection":{"payload":"CAN_A","pose_valid":True,"T_camera_marker":camera_marker.tolist()}}
                path=root/f'observation{index}.json'
                path.write_text(json.dumps(observation),encoding='utf-8')
                paths.append(str(path))
            output=root/'solved.json'
            handeye(SimpleNamespace(config=config_path,observations=paths,output_config=output))
            solved=json.loads(output.read_text(encoding='utf-8'))
            np.testing.assert_allclose(solved['T_flange_camera'],true_handeye,atol=1e-8)
            self.assertFalse(solved['motion']['enabled'])
            self.assertFalse(solved['cans']['CAN_A']['calibrated'])


class FakeRobot:
    def __init__(self):
        self.pose=[0,0,.3,0,0,0]
        self.moves=[]
        self.stops=0
        self.block_move=False
        self.entered=threading.Event()
        self.release=threading.Event()

    def get_current_pose(self): return list(self.pose)
    def get_current_joint(self): return [0, 0, 0, 0, 0, 0]
    def predict_joint_angles(self, pose): return [0, 0, 0, 0, 0, 0]
    def movel(self,pose,**kwargs):
        self.moves.append(list(pose))
        if self.block_move:
            self.entered.set()
            self.release.wait(3)
        self.pose=list(pose)
        return True
    def stop_motion(self):
        self.stops+=1
        self.release.set()
        return True


class FakeGripper:
    def __init__(self): self.commands=[]; self.close_ok=True
    def open(self): self.commands.append('open'); return True
    def close(self): self.commands.append('close'); return self.close_ok


class FakeCamera:
    def get_color_calibration(self):
        return {"width":64,"height":48,"camera_matrix":[[60,0,32],[0,60,24],[0,0,1]],"distortion_coefficients":[0]*5}
    def get_frames(self): return np.zeros((48,64,3),np.uint8),np.full((48,64),200,np.uint16),None
    def get_depth_scale(self): return .001


class FakeDetector:
    def __init__(self,robot): self.robot=robot; self.calls=0; self.changed=False
    def detect(self,*args,**kwargs):
        self.calls+=1
        base_marker=pose_to_transform([.05,0,.5,0,0,0])
        if self.changed and self.calls>3: base_marker[0,3]+=.1
        return [{"payload":"CAN_A","known":True,"pose_valid":True,"depth_checked":True,
                 "T_camera_marker":(inverse(pose_to_transform(self.robot.pose)) @ base_marker).tolist()}]
    select=staticmethod(QRPoseDetector.select)


def fake_runtime():
    robot,gripper=FakeRobot(),FakeGripper()
    runtime=QRRecognitionRuntime(qr_config=calibrated_config(),robot=robot,gripper=gripper,camera=FakeCamera())
    runtime._detector=FakeDetector(robot)
    runtime._robot_connected=runtime._gripper_connected=runtime._camera_ready=True
    runtime.system_state='idle'
    return runtime,robot,gripper


class QRRuntimeTests(unittest.TestCase):
    def test_stop_fault_cannot_be_cleared_by_switching_modes(self):
        runtime, robot, gripper = fake_runtime()
        runtime.system_state = "fault"
        runtime._cancel.set()
        self.assertFalse(runtime.set_mode("manual")["accepted"])
        self.assertFalse(runtime.control("reset", {})["accepted"])
        runtime.operation_mode = "manual"
        self.assertFalse(runtime.manual_joint_move([0]*6)["accepted"])
        self.assertEqual(robot.moves, [])

    def test_joint_two_limit_rejects_before_motion(self):
        runtime, robot, gripper = fake_runtime()
        runtime.qr_config["motion"]["joint_2_max_deg"] = 95
        robot.get_current_joint = lambda: [0, 95, 0, 0, 0, 0]
        result = runtime.grasp({"task_id": "joint-limit"})
        self.assertFalse(result["success"])
        self.assertIn("joint_2_limit_exceeded", result["failure_reason"])
        self.assertEqual(robot.moves, [])

    def test_required_joint_prediction_rejects_unknown_cartesian_target(self):
        runtime, robot, gripper = fake_runtime()
        runtime.qr_config["motion"]["require_joint_2_prediction"] = True
        robot.predict_joint_angles = None
        result = runtime.grasp({"task_id": "joint-prediction"})
        self.assertFalse(result["success"])
        self.assertEqual(result["failure_reason"], "joint_2_prediction_unavailable")
        self.assertEqual(robot.moves, [])

    def test_complete_sequence_uses_reobservation(self):
        runtime,robot,gripper=fake_runtime()
        result=runtime.grasp({"task_id":"test","target_id":"CAN_A"})
        self.assertTrue(result['success'],result)
        self.assertEqual(gripper.commands,['open','close'])
        self.assertEqual(len(robot.moves),4)
        self.assertAlmostEqual(robot.moves[-1][2],.45)
        self.assertTrue(result['grasp_execution_result']['second_detection_used'])
        self.assertIsNone(result['grasp_result']['grasp_verified'])

    def test_uncalibrated_manual_and_emergency_never_move(self):
        for condition in ('uncalibrated','manual','emergency_stop','disabled'):
            runtime,robot,gripper=fake_runtime()
            if condition=='uncalibrated': runtime.qr_config['cans']['CAN_A']['calibrated']=False
            if condition=='manual': runtime.operation_mode='manual'
            if condition=='emergency_stop': runtime.system_state='emergency_stop'
            if condition=='disabled': runtime.qr_config['motion']['enabled']=False
            result=runtime.grasp({})
            self.assertFalse(result['success'],condition)
            self.assertEqual(robot.moves,[])
            self.assertEqual(gripper.commands,[])

    def test_changed_target_and_failed_close_prevent_lift(self):
        runtime,robot,gripper=fake_runtime()
        runtime._detector.changed=True
        result=runtime.grasp({})
        self.assertFalse(result['success'])
        self.assertEqual(result['failure_reason'],'qr_relocalization_mismatch')
        self.assertEqual(gripper.commands,['open'])
        self.assertEqual(len(robot.moves),1)
        runtime,robot,gripper=fake_runtime()
        gripper.close_ok=False
        result=runtime.grasp({})
        self.assertEqual(result['failure_reason'],'gripper_close_failed')
        self.assertEqual(len(robot.moves),3)

    def test_cancel_interrupts_blocking_move_without_later_grasp(self):
        runtime,robot,gripper=fake_runtime()
        robot.block_move=True
        results=[]
        thread=threading.Thread(target=lambda:results.append(runtime.grasp({'task_id':'cancel-test'})))
        thread.start()
        self.assertTrue(robot.entered.wait(2))
        response=runtime.task_control({'task_id':'cancel-test','command':'cancel'})
        self.assertTrue(response['accepted'])
        thread.join(3)
        self.assertFalse(thread.is_alive())
        self.assertFalse(results[0]['success'])
        self.assertGreater(robot.stops,0)
        self.assertEqual(gripper.commands,['open'])

    def test_watchdog_stops_a_blocking_move(self):
        runtime,robot,gripper=fake_runtime()
        robot.block_move=True
        result=runtime.grasp({'timeout_ms':150})
        self.assertEqual(result['failure_reason'],'task_timeout')
        self.assertGreater(robot.stops,0)
        self.assertEqual(gripper.commands,['open'])


if __name__=='__main__':
    unittest.main()
