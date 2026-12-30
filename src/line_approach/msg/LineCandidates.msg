# All wires the detector sees, one message per cloud. Pick one with the approach/select_line service.
std_msgs/Header header     # cloud time, world frame
LineCandidate[] candidates
