std_msgs/Header header

# Goal post type
uint8 LEFT_POST=0
uint8 RIGHT_POST=1
uint8 CROSSBAR=2
uint8 type

# 2D bounding box (normalized)
float32 center_x
float32 center_y
float32 width
float32 height

# 3D position in camera frame
float32 x
float32 y
float32 z

float32 confidence
