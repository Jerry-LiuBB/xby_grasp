import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np


@dataclass
class PosePlan:
    grasp_pose: List[float]
    pre_grasp_pose: List[float]
    insert_pose: List[float]
    retreat_pose: List[float]
    confidence: float
    diagnostics: Dict[str, float]


class HoleGraspPlanner:
    """Compute robot poses from the two hole centers used by the custom gripper.

    Pose convention is [x, y, z, rx, ry, rz], where position is meters and
    orientation is Euler XYZ radians, matching the project robot adapter.
    """

    def __init__(
        self,
        approach_distance_m: float = 0.08,
        insert_distance_m: float = 0.015,
        retreat_distance_m: float = 0.12,
        min_hole_distance_m: float = 0.03,
        max_hole_distance_m: float = 0.35,
    ):
        self.approach_distance_m = approach_distance_m
        self.insert_distance_m = insert_distance_m
        self.retreat_distance_m = retreat_distance_m
        self.min_hole_distance_m = min_hole_distance_m
        self.max_hole_distance_m = max_hole_distance_m

    def plan_from_holes(
        self,
        left_hole_robot: Iterable[float],
        right_hole_robot: Iterable[float],
        approach_normal_robot: Iterable[float],
        confidence: float,
    ) -> Optional[PosePlan]:
        left = np.array(list(left_hole_robot), dtype=float)
        right = np.array(list(right_hole_robot), dtype=float)
        normal = self._unit(np.array(list(approach_normal_robot), dtype=float))
        if left.shape[0] != 3 or right.shape[0] != 3 or normal is None:
            return None

        hole_axis = self._unit(right - left)
        if hole_axis is None:
            return None

        hole_distance = float(np.linalg.norm(right - left))
        if not (self.min_hole_distance_m <= hole_distance <= self.max_hole_distance_m):
            return None

        center = (left + right) * 0.5
        y_axis = hole_axis
        z_axis = normal
        x_axis = self._unit(np.cross(y_axis, z_axis))
        if x_axis is None:
            return None
        z_axis = self._unit(np.cross(x_axis, y_axis))
        if z_axis is None:
            return None

        rotation = np.column_stack([x_axis, y_axis, z_axis])
        rx, ry, rz = self._matrix_to_euler_xyz(rotation)
        orientation = np.array([rx, ry, rz], dtype=float)

        pre_center = center - normal * self.approach_distance_m
        insert_center = center + normal * self.insert_distance_m
        retreat_center = center - normal * self.retreat_distance_m

        diagnostics = {
            "hole_distance_m": hole_distance,
            "approach_distance_m": self.approach_distance_m,
            "insert_distance_m": self.insert_distance_m,
            "retreat_distance_m": self.retreat_distance_m,
        }

        return PosePlan(
            grasp_pose=self._pose(center, orientation),
            pre_grasp_pose=self._pose(pre_center, orientation),
            insert_pose=self._pose(insert_center, orientation),
            retreat_pose=self._pose(retreat_center, orientation),
            confidence=float(confidence),
            diagnostics=diagnostics,
        )

    def retry_offsets(self, xy_step_m: float = 0.0015, z_step_m: float = 0.0015) -> List[Tuple[float, float, float]]:
        return [
            (0.0, 0.0, 0.0),
            (xy_step_m, 0.0, 0.0),
            (-xy_step_m, 0.0, 0.0),
            (0.0, xy_step_m, 0.0),
            (0.0, -xy_step_m, 0.0),
            (0.0, 0.0, z_step_m),
            (0.0, 0.0, -z_step_m),
            (xy_step_m, xy_step_m, 0.0),
            (-xy_step_m, -xy_step_m, 0.0),
        ]

    def _pose(self, position: np.ndarray, orientation: np.ndarray) -> List[float]:
        return [
            float(position[0]),
            float(position[1]),
            float(position[2]),
            float(orientation[0]),
            float(orientation[1]),
            float(orientation[2]),
        ]

    def _unit(self, vector: np.ndarray) -> Optional[np.ndarray]:
        norm = float(np.linalg.norm(vector))
        if norm < 1e-8:
            return None
        return vector / norm

    def _matrix_to_euler_xyz(self, rotation: np.ndarray) -> Tuple[float, float, float]:
        sy = math.sqrt(rotation[0, 0] * rotation[0, 0] + rotation[1, 0] * rotation[1, 0])
        singular = sy < 1e-6
        if not singular:
            rx = math.atan2(rotation[2, 1], rotation[2, 2])
            ry = math.atan2(-rotation[2, 0], sy)
            rz = math.atan2(rotation[1, 0], rotation[0, 0])
        else:
            rx = math.atan2(-rotation[1, 2], rotation[1, 1])
            ry = math.atan2(-rotation[2, 0], sy)
            rz = 0.0
        return rx, ry, rz

