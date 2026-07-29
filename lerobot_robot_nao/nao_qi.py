from __future__ import annotations

from dataclasses import dataclass
import threading
from typing import Any

import cv2
import numpy as np


LEFT_ARM_JOINTS = [
    "LShoulderPitch",
    "LShoulderRoll",
    "LElbowYaw",
    "LElbowRoll",
    "LWristYaw",
    "LHand",
]

RIGHT_ARM_JOINTS = [
    "RShoulderPitch",
    "RShoulderRoll",
    "RElbowYaw",
    "RElbowRoll",
    "RWristYaw",
    "RHand",
]

ARM_JOINTS = {
    "left": LEFT_ARM_JOINTS,
    "right": RIGHT_ARM_JOINTS,
}

ARM_CHAINS = {
    "left": "LArm",
    "right": "RArm",
}


@dataclass
class CameraImage:
    image: np.ndarray
    width: int
    height: int


class NaoQiClient:
    def __init__(self, config: Any):
        self.config = config
        self.session = None
        self.motion_service = None
        self.video_service = None
        self.autonomous_life_service = None
        self.posture_service = None
        self._video_client = None
        self._lock = threading.Lock()

    @property
    def arm_joints(self) -> list[str]:
        arm = self.config.arm.lower()
        if arm == "both":
            return LEFT_ARM_JOINTS + RIGHT_ARM_JOINTS
        if arm not in ARM_JOINTS:
            raise ValueError(
                f"Unsupported arm '{self.config.arm}'. Expected 'left', 'right' or 'both'."
            )
        return ARM_JOINTS[arm]

    @property
    def arm_chains(self) -> list[str]:
        arm = self.config.arm.lower()
        if arm == "both":
            return [ARM_CHAINS["left"], ARM_CHAINS["right"]]
        if arm not in ARM_CHAINS:
            raise ValueError(
                f"Unsupported arm '{self.config.arm}'. Expected 'left', 'right' or 'both'."
            )
        return [ARM_CHAINS[arm]]

    def connect(self) -> None:
        try:
            import qi
        except ImportError as exc:
            raise ImportError(
                "The qi module is required to control NAO. Install the NAOqi/qi Python bindings in this environment."
            ) from exc

        self.session = qi.Session()
        self.session.connect(f"tcp://{self.config.robot_ip}:{self.config.robot_port}")

        self.motion_service = self.session.service("ALMotion")

        try:
            self.autonomous_life_service = self.session.service("ALAutonomousLife")
        except RuntimeError:
            self.autonomous_life_service = None

        try:
            self.posture_service = self.session.service("ALRobotPosture")
        except RuntimeError:
            self.posture_service = None

        if self.config.enable_camera:
            self.video_service = self.session.service("ALVideoDevice")

    def apply_startup_state(self) -> None:
        if self.config.disable_autonomous_life and self.autonomous_life_service is not None:
            try:
                self.autonomous_life_service.setAutonomousAbilityEnabled("All", False)
            except RuntimeError:
                pass
            try:
                self.autonomous_life_service.setState("disabled")
            except RuntimeError:
                pass

        if self.config.use_startup_posture and self.posture_service is not None:
            try:
                self.motion_service.wakeUp()
            except RuntimeError:
                pass
            self.posture_service.goToPosture(
                self.config.startup_posture,
                self.config.startup_posture_speed,
            )

        if self.config.stiffen_on_connect:
            for chain in self.arm_chains:
                self.motion_service.setStiffnesses(chain, 1.0)

    def subscribe_camera(self) -> None:
        if not self.config.enable_camera or self.video_service is None or self._video_client is not None:
            return
        self._video_client = self.video_service.subscribeCamera(
            self.config.app_name,
            self.config.camera_id,
            self.config.camera_resolution,
            self.config.camera_color_space,
            self.config.camera_fps,
        )

    def unsubscribe_camera(self) -> None:
        if self._video_client is None or self.video_service is None:
            return
        try:
            self.video_service.unsubscribe(self._video_client)
        finally:
            self._video_client = None

    def get_joint_positions(self) -> dict[str, float]:
        with self._lock:
            values = self.motion_service.getAngles(self.arm_joints, True)
        return {f"{joint}.pos": float(value) for joint, value in zip(self.arm_joints, values)}

    def send_joint_positions(self, positions: dict[str, float]) -> None:
        names = []
        values = []
        for joint in self.arm_joints:
            key = f"{joint}.pos"
            if key in positions:
                names.append(joint)
                values.append(float(positions[key]))
        if not names:
            return
        with self._lock:
            self.motion_service.setAngles(names, values, float(self.config.speed_fraction))

    def get_camera_image(self) -> CameraImage | None:
        if self._video_client is None or self.video_service is None:
            return None
        with self._lock:
            nao_image = self.video_service.getImageRemote(self._video_client)
        if nao_image is None:
            return None
        width = int(nao_image[0])
        height = int(nao_image[1])
        buffer = nao_image[6]
        image = np.frombuffer(buffer, dtype=np.uint8).reshape((height, width, 3))
        image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        return CameraImage(image=image, width=width, height=height)

    def disconnect(self) -> None:
        self.unsubscribe_camera()
        if self.config.rest_on_disconnect and self.motion_service is not None:
            for chain in self.arm_chains:
                try:
                    self.motion_service.setStiffnesses(chain, 0.0)
                except RuntimeError:
                    pass
