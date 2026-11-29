# Behaviour -> safety supervisor. A restriction can only LOWER the speed the supervisor allows;
# it can never raise it, steer the vehicle or clear a supervisor stop.
std_msgs/Header header
float32 max_speed                # [m/s]; 0 = hold stopped
bool hold                        # true when max_speed == 0 is intended (yield / wait / cancel)
string state                     # behaviour state that produced the restriction
string reason
