# One local NodeFrame2 per packet. system_time is the shared UWB clock in ms (uint32 wraps).
uint16 domain_id
uint8 id
uint32 system_time
RobotDistance[] distances

# MicoVIO odom -> base_link. Header stamp is system_time, not Unix time.
# Ages in ms at capture, -1 for absent/expired data.
bool has_odom
int32 odom_age_ms
nav_msgs/Odometry odom

# A recent GGA can be present even with fix_type=0. Only rtk_fixed qualifies as truth.
# Unknown floating point measurements are NaN. UTC is metadata, never the fusion clock.
bool has_rtk
int32 rtk_age_ms
bool rtk_fixed
uint8 fix_type
uint8 satellites_used
uint64 time_utc_usec
float64 latitude_deg
float64 longitude_deg
float64 altitude_msl_m
float64 altitude_ellipsoid_m
float32 heading
float32 eph
float32 epv
