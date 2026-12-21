"""Continuous joint jog from MQTT lever directions.

Jogging streams small joint deltas over the CANFD transparent-transmission
interface (``RealManRobot.movej_fd`` / ``rm_movej_canfd``) at a fixed period
(default 50 ms = 20 Hz).  The commanded position is accumulated locally and
each frame is sent without planning; the arm follows the stream, so stopping
the stream (lever back to ``hold``) stops the arm at the last commanded pose.

Safety notes:
- ``hold`` only raises a stop flag instead of joining the worker thread, so the
  MQTT callback thread is never blocked by a slow ``movej_canfd`` call.
- A watchdog stops the stream when no new command arrives within
  ``manual_jog_timeout_s``; losing the lever message can no longer leave the
  arm jogging forever.
"""

import threading
import time
from typing import Any, Callable, Dict, List, Optional


class ManualJogController:
    def __init__(self, robot: Any, mode_config: Dict[str, Any],
                 on_stop: Optional[Callable[[str], None]] = None) -> None:
        self.robot = robot
        self.mode_config = mode_config
        self.joint_count = int(mode_config["manual_joint_count"])
        self.period_s = float(mode_config.get("manual_jog_period_s", 0.05))
        self.deg_per_s_per_percent = float(mode_config.get("manual_jog_deg_per_s_per_percent", 0.2))
        self.max_step = float(mode_config.get("manual_jog_max_step_deg", 0.60))
        self.timeout_s = max(0.2, float(mode_config.get("manual_jog_timeout_s", 1.5)))
        self.last_error: Optional[str] = None
        self.last_stop_reason: Optional[str] = None
        self._directions: List[str] = ["hold"] * self.joint_count
        self._speed = int(mode_config.get("manual_default_speed", 10))
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.RLock()
        self._last_update = time.monotonic()
        self._on_stop = on_stop

    @property
    def running(self) -> bool:
        thread = self._thread
        return thread is not None and thread.is_alive()

    def touch(self) -> None:
        """Refresh the watchdog without restarting the stream."""
        with self._lock:
            self._last_update = time.monotonic()

    def update(self, directions: List[str], speed_percent: int) -> None:
        with self._lock:
            self._directions = list(directions)
            self._speed = int(speed_percent)
            self.last_error = None
            self._last_update = time.monotonic()
            if all(direction == "hold" for direction in self._directions):
                # 只置停止标志：join 会把 MQTT 回调线程一起卡住。
                self.last_stop_reason = "hold"
                self._stop.set()
                return
            self.last_stop_reason = None
            if self.running:
                # 可能正处于 hold 退出过程中，清掉标志让同一线程继续跑。
                self._stop.clear()
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="manual-jog-fd", daemon=True)
            self._thread.start()

    def stop(self, wait_s: float = 0.5) -> None:
        with self._lock:
            self._stop.set()
            self.last_stop_reason = "stopped"
            thread = self._thread
        if thread is not None and thread.is_alive() and thread is not threading.current_thread():
            thread.join(timeout=max(0.0, wait_s))

    def _run(self) -> None:
        reason = "stopped"
        try:
            try:
                current = self.robot.get_current_joint()
            except Exception:
                self.last_error = "motion_failed"
                reason = "motion_failed"
                return
            if not current:
                self.last_error = "motion_failed"
                reason = "motion_failed"
                return
            values = [float(value) for value in current[: self.joint_count]]
            if len(values) != self.joint_count:
                self.last_error = "motion_failed"
                reason = "motion_failed"
                return

            # Accumulate the commanded pose locally; joint readback lags the
            # stream and would introduce drift if polled every frame.
            commanded = values
            next_deadline = time.monotonic()
            while not self._stop.is_set():
                with self._lock:
                    if time.monotonic() - self._last_update > self.timeout_s:
                        self.last_error = "jog_timeout"
                        reason = "jog_timeout"
                        break
                    directions = list(self._directions)
                    speed = self._speed
                step = min(
                    self.max_step,
                    max(0.0, self.deg_per_s_per_percent * speed * self.period_s),
                )
                target = list(commanded)
                for index, direction in enumerate(directions):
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
                            reason = "motion_failed"
                        break
                    if not ok:
                        if not self._stop.is_set():
                            self.last_error = "motion_failed"
                            reason = "motion_failed"
                        break
                    commanded = target

                next_deadline += self.period_s
                delay = next_deadline - time.monotonic()
                if delay < -self.period_s:
                    # Falling far behind: resync instead of bursting frames.
                    next_deadline = time.monotonic()
                elif delay > 0:
                    if self._stop.wait(delay):
                        break
        finally:
            with self._lock:
                if self._thread is threading.current_thread():
                    self._thread = None
                self._stop.set()
                if reason in ("jog_timeout", "motion_failed"):
                    self.last_stop_reason = reason
                elif self.last_stop_reason is None:
                    self.last_stop_reason = reason
            if reason in ("jog_timeout", "motion_failed") and self._on_stop is not None:
                try:
                    self._on_stop(reason)
                except Exception:
                    pass
