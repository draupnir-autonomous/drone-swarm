# Traiettoria polinomiale a tratti del pianificatore EPIC (pacchetto esploratore): dal
# pianificatore al suo server di traiettoria, che la campiona in PositionCommand.
# Dal traj_utils/PolyTraj di EPIC (ROS1), con builtin_interfaces/Time al posto di time.
int16 drone_id
int32 traj_id
builtin_interfaces/Time start_time

uint8 order
float32[] coef_x
float32[] coef_y
float32[] coef_z
float32[] duration
