# One arm. Joint vectors follow joint_names; an empty vector is unavailable.
std_msgs/Header header
string[7] joint_names
int8 robot_state

float64[] joint_actual_position
float64[] joint_actual_velocity
float64[] joint_actual_acceleration
float64[] joint_actual_torque
float64[] joint_actual_current
float64[] joint_temperature
float64[] joint_target_position
float64[] joint_target_velocity
float64[] joint_target_acceleration
int32[] servo_error_ids

# When available, each TCP vector contains six Cartesian components plus one
# arm-configuration component. For R73-P/R73-S, the seventh pose value is the
# J3 angle. This is RC feedback; TCP commands still take six values.
float64[] tcp_actual_pose
float64[] tcp_actual_velocity
float64[] tcp_actual_acceleration
float64[] tcp_target_pose
float64[] tcp_target_velocity
float64[] tcp_target_acceleration

bool collision
# RC-reported joint number, present only while a collision is reported.
int32[<=1] collision_joint
