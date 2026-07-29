# NAO Robot Plugin for LeRobot

This package provides a LeRobot robot plugin for controlling one or both NAO arms through qi/NAOqi.

It mirrors the structure of the Pepper plugin, but exposes NAO-specific arm joints and is intended to pair with the NAO IK teleoperator.

## Usage

```bash
lerobot-teleoperate \
  --robot.type=nao_qi \
  --robot.robot_ip=127.0.0.1 \
  --robot.arm=right \
  --robot.enable_camera=false \
  --teleop.type=nao_ik \
  --teleop.arm=right \
  --teleop.urdf_path=/root/lerobot/external/nao/nao_robot/nao_description/urdf/naoV50_generated_urdf/nao.urdf \
  --teleop.target_link_name=r_gripper
```

`--robot.arm` accepts `left`, `right`, or `both`. With `both`, the plugin
exposes the left and right arm joints together and stiffens both arm chains; set
`--teleop.arm=both` to drive them at once (see the NAO IK teleoperator README).

## Installing The NAO URDF And Meshes

The robot plugin expects the same official NAO model layout as the NAO IK
teleoperator:

```bash
cd /root/lerobot
mkdir -p external/nao
cd external/nao
git clone https://github.com/ros-naoqi/nao_robot.git
wget -O naomeshes-0.6.7-linux-x64-installer.run \
  https://github.com/ros-naoqi/nao_meshes_installer/raw/master/naomeshes-0.6.7-linux-x64-installer.run
chmod +x naomeshes-0.6.7-linux-x64-installer.run
./naomeshes-0.6.7-linux-x64-installer.run --mode text --prefix /root/lerobot/external/nao/nao_meshes
```

Then use the URDF at:

`/root/lerobot/external/nao/nao_robot/nao_description/urdf/naoV50_generated_urdf/nao.urdf`

## Notes

- The exact joint names must match your NAO model and runtime.
- NAOqi Python bindings are required and are not installed from PyPI.
- The exposed action keys include the selected arm joints and the corresponding hand joint (`RHand.pos` or `LHand.pos`); with `--robot.arm=both`, both arms' joints are exposed.
