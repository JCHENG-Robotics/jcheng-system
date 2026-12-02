std_msgs/Header header
string plan_id
uint64 executor_epoch
uint8 state
uint8 STATE_IDLE=0
uint8 STATE_EXECUTING=1
uint8 STATE_HOLD=2
uint8 STATE_FAULT=3
uint32 applied_segment
uint32 applied_knot
bool underrun
bool completed
uint64 hold_applied_epoch
uint8 fault_code
float64[7] measured_q
float64[7] measured_v
uint64 measured_stamp_ns
uint8 measured_quality
uint8 measured_valid_mask
# Executor steady-clock reading at report time. measured_stamp_ns and now_ns
# are in the same domain, so the consumer can prove sample freshness without
# assuming a cross-process clock mapping.
uint64 now_ns
