std_msgs/Header header

# Game states (RoboCup standard)
uint8 STATE_INITIAL=0
uint8 STATE_READY=1
uint8 STATE_SET=2
uint8 STATE_PLAYING=3
uint8 STATE_FINISHED=4
uint8 game_state

# Secondary state
uint8 SECONDARY_NORMAL=0
uint8 SECONDARY_PENALTYSHOOT=1
uint8 SECONDARY_OVERTIME=2
uint8 SECONDARY_TIMEOUT=3
uint8 secondary_state

# Which team has kickoff
uint8 KICKOFF_BLUE=0
uint8 KICKOFF_RED=1
uint8 kickoff_team

# Our team color
bool is_blue

# Time remaining in half (seconds)
int32 time_remaining

# Current half
uint8 FIRST_HALF=0
uint8 SECOND_HALF=1
uint8 half

# Score
uint8 our_score
uint8 opponent_score
