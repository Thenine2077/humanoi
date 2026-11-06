# Third-party code in this repo

These packages were cloned from upstream and kept directly in this repo (vendored) so they build out of the box and keep our patches.
The original upstream git history is backed up at `C:\Users\User\Documents\humanoi_upstream_git_backup\` on the PC.

| Folder | Upstream | Commit | License | Changes |
|---|---|---|---|---|
| `ros2_ws/src/ldlidar_ros2` | https://github.com/ldrobotSensorTeam/ldlidar_ros2 | `0f6101c93db0b4448cbe7a654826adcdee50622f` | MIT | — |
| `ros2_ws/src/ldlidar_ros2/sdk` (formerly a submodule) | ldlidar SDK v3.3.1 | `6148cd3c33ae39adbd7e12faf82567fa8f8e7b0d` | MIT | `src/log_module.cpp`: added `#include <pthread.h>` (fails to build on Jazzy/newer GCC without it) |
| `ros2_ws/src/rf2o_laser_odometry` | https://github.com/MAPIRlab/rf2o_laser_odometry (branch ros2) | `b38c68e46387b98845ecbfeb6660292f967a00d3` | GPL v3 | — |
