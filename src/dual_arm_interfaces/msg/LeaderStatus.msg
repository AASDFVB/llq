# Same sampling stamp as /leader/joint_states; arrival time is NOT feedback age.
std_msgs/Header header
string[] joint_names
bool[] valid
float64[] feedback_age
uint8[] error_code
float64[] temperature
bool fault
string mode
