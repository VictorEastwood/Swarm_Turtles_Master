# A single ordered stream for one recorder and its localization consumers.
uint8 BEGIN=0
uint8 OBSERVATION=1
uint8 END=2
uint8 kind
string run_uuid
uint8 receiver_id
# The recorder's run-wide sequence. Only OBSERVATION carries a measurement.
int64 receive_seq
int64 receive_steady_ns
RobotOdomDist observation
