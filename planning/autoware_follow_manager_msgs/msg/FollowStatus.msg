# Status of the follow manager, also its heartbeat for the watchdog (10 Hz).
uint8 IDLE=0       # not enabled
uint8 HOLD=1       # standing
uint8 ROUTING=2    # waiting for the mission planner
uint8 MOVE=3       # driving in `direction`
uint8 STOPPING=4   # coming to a stop before a change of route

builtin_interfaces/Time stamp
int32 pid
bool enabled
uint8 state
int8 direction            # +1 forward, -1 reverse
string reason             # why the robot is held, empty when nothing is wrong
float32 velocity_limit    # [m/s], NaN: no limit from the follow manager
float32 link_s            # aligned link along the inspection lanelet [m], NaN: unknown
float32 drone_s           # drone along the inspection lanelet [m], NaN: unknown
float32 drone_speed       # along the lanelet, forward positive [m/s]
int64 lanelet_id         # inspection lanelet in use, 0: none (chosen when enabled: the one the robot stands on)
