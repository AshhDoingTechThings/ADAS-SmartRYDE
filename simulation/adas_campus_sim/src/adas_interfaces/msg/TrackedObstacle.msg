# One tracked obstacle (published by adas_perception_bridge/obstacle_tracker).
# All positions/velocities are in the frame given by TrackedObstacleArray.header.frame_id (map).

uint32 id                        # unique for the lifetime of the tracker node

# ---- semantics (conservative: unknown is never treated as "safe")
string semantic_class            # PERSON | VEHICLE | STATIC_OBSTACLE | UNKNOWN
string class_source              # LIDAR_ONLY | CAMERA_YOLO | CAMERA_SIM_SEMANTIC | FUSED
float32 class_confidence         # 0..1 (0 when UNKNOWN)
bool person_possible             # true unless the object is confidently classified as non-person
bool camera_confirmed            # a camera detection was associated through a VALID calibration
bool sensor_conflict             # sources disagree (e.g. static class but measured motion)
string conflict_reason

# ---- geometry and kinematics
geometry_msgs/Point position     # centroid (z = 0)
geometry_msgs/Vector3 velocity   # constant-velocity Kalman estimate
float32 speed                    # |velocity| [m/s]
float32 radius                   # radius of the circle enclosing the observed points [m]
geometry_msgs/Point32[] hull     # convex hull of the last associated LiDAR points (map frame)
float32 distance                 # front bumper -> nearest observed point [m]
float32 bearing                  # from the vehicle x axis [rad]
float32 position_std             # 1-sigma position uncertainty [m]
float32 velocity_std             # 1-sigma velocity uncertainty [m/s]
string motion                    # STATIONARY | MOVING_TOWARDS | MOVING_AWAY | CROSSING | ERRATIC | UNKNOWN
float32 stationary_time          # continuous time classified STATIONARY [s]

# ---- confidence and timing
float32 detection_confidence     # fraction of recent scans in which the track was observed
float32 tracking_confidence      # combines hit ratio, age and covariance (0..1)
uint32 observations
float32 age                      # seconds since the track was created
builtin_interfaces/Time last_observed

# ---- prediction (constant velocity + growing uncertainty disc)
float32 prediction_dt            # spacing of the samples below [s]
geometry_msgs/Point[] predicted_positions
float32[] predicted_radii        # occupancy radius at each sample (body + uncertainty) [m]
