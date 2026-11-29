# Output of the obstacle tracker. header.frame_id = map, header.stamp = scan time.
std_msgs/Header header
TrackedObstacle[] obstacles

# ---- health of the inputs used (the planner refuses manoeuvres when any is false)
bool lidar_ok                    # scan received within its timeout
bool camera_ok                   # at least one camera detection source received within its timeout
bool localization_ok             # map -> base transform available and fresh
bool calibration_valid           # camera ground homography accepted for association
string calibration_status        # e.g. "SIMULATION ONLY (accepted for the simulated camera)" / reason
string[] camera_sources          # active camera detection sources
float32 scan_age                 # [s]
float32 camera_age               # [s] (newest camera source)
