-- mapping.lua without the IMU: for a car whose IMU is not at the origin of base_link (Cartographer
-- needs it there with use_imu_data = true). Scan matching and wheel odometry only. Opt-in:
-- mapping.launch.py imu:=false. Not yet compared with the IMU map in the sim.
include "mapping.lua"

TRAJECTORY_BUILDER_2D.use_imu_data = false

return options
