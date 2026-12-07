# m20_hardware

DEEP Robotics M20 velocity and state-command adapter for ORION. It connects the existing
navigation/manual/estop mux to the vendor `m20_sdk_deploy` ROS 2 interface; it does not
depend on the M20 SDK binaries when building this workspace.

```text
/cmd_vel_nav (TwistStamped) ─┐
/cmd_vel (Twist) ────────────┴─> m20_cmd_vel_mux -> /m20/cmd_vel
                                                    -> m20_bridge -> /rl_deploy/cmd_vel
/m20/command_state (String) ──────────────────────> /rl_deploy/command_state
```

The bridge starts disabled. `/m20/enable` gates velocity output, applies conservative
per-axis limits, stops on stale commands, and locks out output while `/estop` is true.
The enable service checks that the SDK is visible on both configured ROS topics. State
commands are restricted to `stand`, `rl_control`, `lie_down`, and `damping`.
ORION `/estop` sends zero velocity and blocks the bridge; it does not issue the M20
`damping` state or replace the robot's physical emergency-stop control.

## M20 SDK setup

Build and run the vendor SDK on the M20 or a supported ROS 2 host. In the SDK's
`M20_sdk_deploy/main.cpp`, select `RemoteCommandType::kRos2` (`2`) and rebuild
`m20_sdk_deploy`. The SDK `rl_deploy` process must use the same ROS domain and a compatible
Fast DDS setup as ORION. The official M20 ROS 2/DDS guide lists Jazzy compatibility for
robot software V1.1.7 and newer; earlier versions list Foxy/Humble.

After the SDK is running in ROS 2 mode, send the posture transitions explicitly:

```bash
ros2 topic pub --once /m20/command_state std_msgs/msg/String '{data: stand}'
# Wait until the stand motion is complete.
ros2 topic pub --once /m20/command_state std_msgs/msg/String '{data: rl_control}'
ros2 service call /m20/enable std_srvs/srv/SetBool '{data: true}'
```

Disarm velocity output before changing posture or handing control back:

```bash
ros2 service call /m20/enable std_srvs/srv/SetBool '{data: false}'
ros2 topic pub --once /m20/command_state std_msgs/msg/String '{data: lie_down}'
```

Run this adapter and its arbitration node with:

```bash
ros2 launch m20_hardware m20_control.launch.py
```

The SDK's documented policy-control limits are 0.7 m/s forward, 0.5 m/s sideways, and
0.7 rad/s yaw. ORION defaults to lower commissioning limits in
`config/m20_bridge.yaml`; adjust them only after validating the robot in a clear area.

## Navigation sensor scope

The ORION `bringup astrall_navigation.launch.py` pipeline used for `just m20` still expects
the configured external Livox MID-360 and its calibration profile. M20-native
`/LIDAR/POINTS`, `/IMU`, and `/ODOM` are not wired into ORION's Point-LIO and map-frame
pipeline yet: the vendor docs expose those topics, but their point-time fields and sensor
frame calibration must be verified against the target robot before they can replace the
MID-360 input. See the [M20 ROS 2/DDS interface guide](https://developer.deeprobotics.cn/docs/m20/guide/communication/ros2-dds/).
