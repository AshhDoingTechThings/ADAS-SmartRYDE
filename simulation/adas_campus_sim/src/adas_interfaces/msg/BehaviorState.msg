# Pedestrian-aware behaviour decision (published by adas_behavior_planner).
std_msgs/Header header
string state                     # see docs/PEDESTRIAN_AVOIDANCE.md (FOLLOW_GLOBAL_ROUTE ... GOAL_REACHED)
string previous_state
float32 time_in_state            # [s]
string decision                  # CONTINUE | CONTINUE_REDUCED | STOP_AND_WAIT | BYPASS_LEFT | BYPASS_RIGHT | PROTECTIVE_STOP
string bypass_side               # NONE | LEFT | RIGHT
float32 speed_cap                # behaviour speed cap sent to the supervisor [m/s]
uint32 primary_obstacle_id       # 0 = none
string primary_obstacle_class
float32 primary_obstacle_distance
bool obstacle_in_route
string explanation               # e.g. "Pedestrian detected in route -> Cart stopped -> Right bypass rejected: ..."
string[] reasons                 # machine-readable reasons for the current state
string left_bypass_status        # NOT_EVALUATED | VALID | REJECTED: <reason>
string right_bypass_status
ChecklistItem[] checklist        # last evaluated 10-point bypass checklist
string rejoin_status             # NOT_APPLICABLE | PENDING | IN_PROGRESS | COMPLETE
string supervisor_state
float32 distance_to_goal
uint32 bypasses_started
uint32 bypasses_completed
uint32 bypasses_aborted
uint32 bypasses_rejected
