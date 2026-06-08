std_msgs/Header header

# Robot identifier
uint8 robot_id

# Role
uint8 ROLE_UNASSIGNED=0
uint8 ROLE_STRIKER=1
uint8 ROLE_DEFENDER=2
uint8 ROLE_GOALKEEPER=3
uint8 ROLE_SUPPORTER=4
uint8 role

# Pose on field (meters, radians)
float32 field_x
float32 field_y
float32 field_theta

# Current action
string action

# Battery level 0-100
uint8 battery_level

# Is robot fallen?
bool is_fallen
