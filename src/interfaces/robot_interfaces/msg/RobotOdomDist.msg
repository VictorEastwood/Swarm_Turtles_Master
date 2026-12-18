# RobotOdomDist.msg
uint8 id
# Sender's UWB system_time in milliseconds, copied without conversion.
uint32 system_time
# Local host Linux system time at publication (self) or reception (remote).
builtin_interfaces/Time local_time
# nav_msgs/Odometry odom
nav_msgs/Odometry odom
RobotDistance[] distances
