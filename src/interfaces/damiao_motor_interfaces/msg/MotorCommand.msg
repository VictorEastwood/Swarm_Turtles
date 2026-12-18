# Control modes used by the DAMIAO CAN protocol.
uint8 MODE_MIT=1
uint8 MODE_POSITION_VELOCITY=2
uint8 MODE_VELOCITY=3

uint16 can_id
uint8 control_mode

# SI units: rad, rad/s and Nm.
float64 position
float64 velocity
float64 torque
float64 kp
float64 kd
