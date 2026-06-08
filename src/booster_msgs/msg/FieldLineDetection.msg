std_msgs/Header header

# Line type
uint8 FIELD_LINE=0
uint8 CENTER_LINE=1
uint8 PENALTY_AREA=2
uint8 GOAL_AREA=3
uint8 CORNER_ARC=4
uint8 type

# Line points in image (normalized 0-1)
float32[] points_x
float32[] points_y

float32 confidence
