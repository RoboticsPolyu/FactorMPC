std_msgs/Header header
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 acceleration
geometry_msgs/Vector3 jerk
float64 yaw
float64 yaw_dot
float64[3] kx
float64[3] kv
# Optional body FLU to world ENU attitude. False for yaw-only commands.
bool has_orientation
geometry_msgs/Quaternion orientation
# Optional MPC reference input in body FLU coordinates.
bool has_control
float64 thrust_per_mass  # m/s^2
geometry_msgs/Vector3 body_rates  # rad/s
