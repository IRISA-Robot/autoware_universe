# What the drone reports over UDP. State codes: STATE_DRONE in udp_link/include/messages.hpp.
builtin_interfaces/Time stamp
bool connected           # state received within the last second
uint16 state             # 0: unknown (not connected)
string state_name
uint16[] errors          # keys of ERROR_DRONE, empty: none
float32 position_age     # [s] since the drone sent the last usable position, NaN: never
float32 round_trip       # [s] NaN: not measured
