# lio/native

A copy of the lidar-inertial odometry estimator from the AgiBot module
(`src/agibot_x2/lio/native` at commit `ec7890f`), which is a port of
[DLIO](https://github.com/vectr-ucla/direct_lidar_inertial_odometry) to plain C++ and Eigen.
The files here are unchanged, so a newer copy can be dropped in over them. `lio.hpp` lists what
the port changed from DLIO.

DLIO is MIT licensed (`LICENSE-DLIO`). `LICENSE-THIRD-PARTY` covers the code it carries.
