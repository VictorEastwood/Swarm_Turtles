uint8 MODE_MIT=1
uint8 MODE_POSITION_VELOCITY=2
uint8 MODE_VELOCITY=3

uint8 LIMIT_SOURCE_HARDCODED=1

builtin_interfaces/Time stamp
string name
string can_interface
string motor_type
uint16 can_id
uint16 master_id
uint8 control_mode

# SI units: rad, rad/s and Nm.
float64 position
float64 velocity
float64 torque
uint8 mos_temperature
uint8 rotor_temperature
uint8 status_code
bool enabled
bool online

float64 pmax
float64 vmax
float64 tmax
uint8 limit_source
