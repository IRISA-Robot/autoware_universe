# Turn-in-place supervisor (turn_mode k_turn) -> stuck_recovery_supervisor.
# Asks recovery to turn the robot around with forward and backward legs (A*), ending at `goal`
# (a pose facing the way the route runs).  Published every cycle; active=false cancels.

std_msgs/Header header
bool active
uint32 id                    # a new id is a new request
geometry_msgs/Pose goal      # map frame
