# 通用局部轨迹：几何 + 每点速度，供任何底盘的控制包适配。
std_msgs/Header header
geometry_msgs/Pose2D[] poses
float64[] linear_velocity
float64[] angular_velocity
