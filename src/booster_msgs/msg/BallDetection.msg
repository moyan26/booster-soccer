# Ball detection result in image frame
std_msgs/Header header

# 2D bounding box in image (normalized 0-1)
float32 center_x
float32 center_y
float32 width
float32 height

# 3D position in camera frame (meters)
float32 x
float32 y
float32 z

# Confidence score 0-1
float32 confidence

# Ball state
uint8 BALL_STATIC=0
uint8 BALL_MOVING=1
uint8 BALL_ROLLING=2
uint8 state
