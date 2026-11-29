# Global route state (published by adas_campus_navigation/route_manager).
std_msgs/Header header           # frame map

bool has_route
uint32 destination_id            # increments when the navigation destination changes
uint32 route_version             # increments on every new global plan (replan) for the same destination
geometry_msgs/Pose destination
nav_msgs/Path original_route     # first plan computed for this destination (frozen during avoidance)
nav_msgs/Path active_route       # latest Nav2 global plan
uint32 replan_count
float32 last_replan_interval     # seconds between the last two plans
float32 route_length             # length of the original route [m]
float32 distance_remaining       # along the active route from the vehicle [m]
float32 progress                 # 0..1 along the original route
float32 deviation_from_original  # lateral distance vehicle -> original route [m]
float32 active_route_max_deviation  # max lateral distance active route -> original route [m]
bool destination_preserved       # active route still ends at the original destination
string navigation_status         # IDLE | ACTIVE | SUCCEEDED | ABORTED | CANCELED
string geometry_status           # drivable-geometry status used for planning (see drivable_geometry.yaml)
