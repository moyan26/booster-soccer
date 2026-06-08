std_msgs/Header header

# Robot type
uint8 TEAMMATE=0
uint8 OPPONENT=1
uint8 UNKNOWN=2
uint8 robot_type

# 2D bounding box (normalized)
float32 center_x
float32 center_y
float32 width
float32 height

# 3D position estimate
float32 x
float32 y
float32 z

float32 confidence
