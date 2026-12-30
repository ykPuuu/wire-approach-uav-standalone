# One supported wire in the detector region of interest.
geometry_msgs/Point foot   # wire point nearest the robot top, world frame
float64 yaw                # wire direction, modulo pi
float64 gap               # foot height above the robot top
float64 lateral           # horizontal offset of the wire to the left of the robot top
int32 inliers
