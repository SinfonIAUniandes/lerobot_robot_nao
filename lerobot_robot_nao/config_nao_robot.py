from dataclasses import dataclass

from lerobot.robots import RobotConfig


@RobotConfig.register_subclass("nao_qi")
@dataclass
class NaoRobotConfig(RobotConfig):
    robot_ip: str = "127.0.0.1"
    robot_port: int = 9559
    app_name: str = "lerobot_nao"

    arm: str = "right"

    disable_autonomous_life: bool = True
    stiffen_on_connect: bool = True
    rest_on_disconnect: bool = False
    run_startup_sequence: bool = True
    use_startup_posture: bool = True
    startup_posture: str = "StandInit"
    startup_posture_speed: float = 0.2

    speed_fraction: float = 0.15
    joint_poll_hz: float = 20.0
    camera_poll_hz: float = 10.0
    connect_timeout_s: float = 10.0

    enable_camera: bool = False
    camera_id: int = 0
    camera_resolution: int = 2
    camera_color_space: int = 13
    camera_fps: int = 10
    camera_width: int = 640
    camera_height: int = 480
    camera_observation_key: str = "nao_head_rgb"
