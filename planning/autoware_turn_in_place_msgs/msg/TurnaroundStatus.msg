# stuck_recovery_supervisor -> turn-in-place supervisor: how the turnaround with `id` went.

uint8 IDLE = 0      # no turnaround running
uint8 ACTIVE = 1    # planning or driving it
uint8 DONE = 2      # the robot stands at the goal pose (within tolerance)
uint8 FAILED = 3    # gave up; `reason` says why

std_msgs/Header header
uint32 id
uint8 state
string reason
