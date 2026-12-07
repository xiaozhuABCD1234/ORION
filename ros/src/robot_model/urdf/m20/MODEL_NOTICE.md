# M20 model source

The URDF and STL mesh geometry in this directory are from [DeepRoboticsLab/deep_robotics_model](https://github.com/DeepRoboticsLab/deep_robotics_model), M20/urdf, commit d1a3900, under the BSD 3-Clause license in LICENSE.

ORION integration changes: mesh URIs resolve through the robot_model ROS package, the MuJoCo-only metadata block is omitted, and a fixed base_footprint link is added 0.60 m below the official base_link frame to match the M20 standing-height profile.
