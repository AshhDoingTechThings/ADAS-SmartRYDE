# Result of one local-planning cycle (published by adas_behavior_planner).
std_msgs/Header header
CandidateTrajectory[] candidates
int32 selected_index             # -1 when no candidate is selected
string selected_name
bool nav2_plan_validated         # Nav2's active plan passed the same hard constraints
string[] nav2_plan_violations
