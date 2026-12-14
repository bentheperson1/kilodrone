std_msgs/Header header

# Position
float64 latitude_deg
float64 longitude_deg
float64 absolute_altitude_m
float64 relative_altitude_m

# Attitude (rotation)
float32 roll_deg
float32 pitch_deg
float32 yaw_deg

# Health

bool is_gyrometer_calibration_ok
bool is_accelerometer_calibration_ok
bool is_magnetometer_calibration_ok
bool is_local_position_ok
bool is_global_position_ok
bool is_home_position_ok
bool is_armable