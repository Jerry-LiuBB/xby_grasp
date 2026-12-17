"""Continuous joint jog from MQTT lever directions.

Jogging streams small joint deltas over the CANFD transparent-transmission
interface (``RealManRobot.movej_fd`` / ``rm_movej_canfd``) at a fixed period
(default 50 ms = 20 Hz).  The commanded position is accumulated locally and
each frame is sent without planning; the arm follows the stream, so stopping
the stream (lever back to ``hold``) stops the arm at the last commanded pose.
"""

import threading
import time
from typing import Any, Dict, List, Optional


class ManualJogController:
    def __init__(self, robot: Any, mode_config: Dict[str, Any]) -> None:
        self.robot = robot
        self.mode_config = mode_config
        self.joint_count = int(mode_config["manual_joint_count"])
        self.period_s = float(mode_config.get("manual_jog_period_s", 0.05))
        self.deg_per_s_per_percent = float(mode_config.get("manual_jog_deg_per_s_per_percent", 0.2))
        self.max_step = float(mode_config.get("manual_jog_max_step_deg", 0.60))
        self.last_error: Optional[str] = None
        self._directions: List[str] = ["hold"] * self.joint_count
        self._speed = int(mode_config.get("manual_default_speed", 10))
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.RLock()

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def update(self, directions: List[str], speed_percent: int) -> None:
        with self._lock:
            self._directions = list(directions)
            self._speed = int(speed_percent)
            self.last_error = None
            if all(direction == "hold" for direction in self._directions):
                self._stop_locked()
                return
            if self.running:
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="manual-jog-fd", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        with self._lock:
            self._stop_locked()

    def _stop_locked(self) -> None:
        self._stop.set()
        thread, self._thread = self._thread, None
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=1.0)

    def _run(self) -> None:
        try:
            current = self.robot.get_current_joint()
        except Exception:
            self.last_error = "motion_failed"
            return
        if not current:
            self.last_error = "motion_failed"
            return
        values = [float(value) for value in current[: self.joint_count]]
        if len(values) != self.joint_count:
            self.last_error = "motion_failed"
            return

        # Accumulate the commanded pose locally; joint readback lags the
        # stream and would introduce drift if polled every frame.
        commanded = values
        next_deadline = time.monotonic()
        while not self._stop.is_set():
            step = min(
                self.max_step,
                max(0.0, self.deg_per_s_per_percent * self._speed * self.period_s),
            )
            target = list(commanded)
            for index, direction in enumerate(self._directions):
                if direction == "increase":
                    target[index] += step
                elif direction == "decrease":
                    target[index] -= step
            if target != commanded:
                try:
                    ok = self.robot.movej_fd(target)
                except Exception:
                    if not self._stop.is_set():
                        self.last_error = "motion_failed"
                    return
                if not ok:
                    if not self._stop.is_set():
                        self.last_error = "motion_failed"
                    return
                commanded = target

            next_deadline += self.period_s
            delay = next_deadline - time.monotonic()
            if delay < -self.period_s:
                # Falling far behind: resync instead of bursting frames.
                next_deadline = time.monotonic()
            elif delay > 0:
                if self._stop.wait(delay):
                    return
