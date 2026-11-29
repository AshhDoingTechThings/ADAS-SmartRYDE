# One local candidate evaluated by the local trajectory planner.
string name                      # KEEP_ROUTE | SLOW_FOLLOW | STOP_AND_WAIT | BYPASS_LEFT | BYPASS_RIGHT
geometry_msgs/Point[] path       # centreline samples (map frame)
float32 speed                    # speed the candidate would be driven at [m/s]
float32 lateral_offset           # signed peak offset from the route (+ left) [m]
bool valid                       # passed ALL hard constraints
string[] rejection_reasons       # every failed hard constraint (empty when valid)
float32 cost                     # weighted cost; only meaningful when valid
string[] cost_terms
float32[] cost_values
float32 min_person_clearance     # swept footprint -> nearest person occupancy [m]
float32 min_obstacle_clearance   # swept footprint -> nearest other obstacle [m]
float32 max_curvature            # [1/m]
