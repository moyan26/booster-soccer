std_msgs/Header header

# Command type
uint8 CMD_IDLE=0
uint8 CMD_GO_TO=1
uint8 CMD_KICK=2
uint8 CMD_DRIBBLE=3
uint8 CMD_DEFEND=4
uint8 CMD_GET_UP=5
uint8 CMD_PASS=6
uint8 command

# Target position on field (for GO_TO, PASS)
float32 target_x
float32 target_y
float32 target_theta

# Kick parameters
float32 kick_power
float32 kick_direction

# Priority
uint8 priority

# Sender robot id
uint8 sender_id
