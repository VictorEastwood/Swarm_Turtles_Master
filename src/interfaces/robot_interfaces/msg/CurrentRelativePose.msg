uint8 WAITING=0
uint8 VALID=1
uint8 STALE=2

uint8 id
uint8 status
# Shared UWB timestamp in milliseconds. Meaningful when status is VALID.
uint32 system_time
# Remote body pose expressed in the array owner's body frame at system_time.
geometry_msgs/Pose pose
