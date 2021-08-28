# NOTE: this is aligned with status definition in motion_primitives.h
uint8 STATUS_EXECUTING=0
uint8 STATUS_SUCCESS=1
uint8 STATUS_FAIL=2

std_msgs/Header header

float64 uptime  # controller uptime
uint8 type  # check MotionPrimitive.msg
uint8 status
string description