from __future__ import annotations

import threading
import time
from typing import Any

from lerobot.robots.robot import Robot

from .config_nao_robot import NaoRobotConfig
from .nao_qi import NaoQiClient


class NaoRobot(Robot):
    config_class = NaoRobotConfig
    name = "nao_qi"

    def __init__(self, config: NaoRobotConfig):
        super().__init__(config)
        self.config = config
        self._client = NaoQiClient(config)
        self._is_connected = False
        self._latest_obs: dict[str, Any] = {}
        self._obs_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._poll_thread: threading.Thread | None = None

    @property
    def active_joint_keys(self) -> list[str]:
        return [f"{joint}.pos" for joint in self._client.arm_joints]

    @property
    def observation_features(self) -> dict:
        features = {joint_key: float for joint_key in self.active_joint_keys}
        if self.config.enable_camera:
            features[self.config.camera_observation_key] = (
                self.config.camera_height,
                self.config.camera_width,
                3,
            )
        return features

    @property
    def action_features(self) -> dict:
        return {joint_key: float for joint_key in self.active_joint_keys}

    @property
    def is_connected(self) -> bool:
        return self._is_connected

    @property
    def is_calibrated(self) -> bool:
        return self._is_connected

    def calibrate(self) -> None:
        if not self.is_connected:
            raise ConnectionError(f"{self} is not connected.")
        self._client.apply_startup_state()

    def configure(self) -> None:
        arm = self.config.arm.lower()
        if arm not in {"left", "right", "both"}:
            raise ValueError(
                f"Unsupported arm '{self.config.arm}'. Expected 'left', 'right' or 'both'."
            )
        if self.config.speed_fraction <= 0.0 or self.config.speed_fraction > 1.0:
            raise ValueError("speed_fraction must be in the interval (0, 1].")

    def _poll_loop(self) -> None:
        joint_interval = 1.0 / max(self.config.joint_poll_hz, 1e-3)
        camera_interval = 1.0 / max(self.config.camera_poll_hz, 1e-3)
        next_joint_read = 0.0
        next_camera_read = 0.0

        while not self._stop_event.is_set():
            now = time.monotonic()

            if now >= next_joint_read:
                joint_positions = self._client.get_joint_positions()
                with self._obs_lock:
                    self._latest_obs.update(joint_positions)
                next_joint_read = now + joint_interval

            if self.config.enable_camera and now >= next_camera_read:
                camera = self._client.get_camera_image()
                if camera is not None:
                    with self._obs_lock:
                        self._latest_obs[self.config.camera_observation_key] = camera.image
                next_camera_read = now + camera_interval

            time.sleep(0.002)

    def connect(self, calibrate: bool = True) -> None:
        self.configure()
        self._client.connect()
        self._client.subscribe_camera()
        if calibrate and self.config.run_startup_sequence:
            self._client.apply_startup_state()

        self._stop_event.clear()
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

        required_keys = list(self.active_joint_keys)
        if self.config.enable_camera:
            required_keys.append(self.config.camera_observation_key)

        deadline = time.monotonic() + self.config.connect_timeout_s
        while time.monotonic() < deadline:
            with self._obs_lock:
                ready = all(key in self._latest_obs for key in required_keys)
            if ready:
                self._is_connected = True
                return
            time.sleep(0.05)

        self.disconnect()
        raise TimeoutError(
            f"Timed out waiting for NAO observations: {', '.join(required_keys)}"
        )

    def disconnect(self) -> None:
        self._stop_event.set()
        if self._poll_thread is not None and self._poll_thread.is_alive():
            self._poll_thread.join(timeout=2.0)
        self._poll_thread = None
        self._is_connected = False
        self._client.disconnect()

    def get_observation(self) -> dict[str, Any]:
        if not self.is_connected:
            raise ConnectionError(f"{self} is not connected.")
        with self._obs_lock:
            return self._latest_obs.copy()

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        if not self.is_connected:
            raise ConnectionError(f"{self} is not connected.")

        unknown_keys = [key for key in action if key not in self.action_features]
        if unknown_keys:
            raise KeyError(
                f"Unsupported NAO action keys for arm '{self.config.arm}': {unknown_keys}"
            )

        self._client.send_joint_positions(action)
        return action
