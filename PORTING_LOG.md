# M-detector ROS2 Porting Log

## Step 0 - Baseline assessment
- Goal: assess whether upstream ROS1 M-detector can build on this ROS2 Jazzy machine.
- Findings:
  - Upstream package is ROS1 catkin-based.
  - `CMakeLists.txt` hardcodes ROS1 dependencies (`roscpp`, `tf`, `livox_ros_driver`, `catkin`).
  - `CMakeLists.txt` also hardcodes an absolute TBB path under `/home/huajie/package/oneTBB-2019_U8`, which does not exist on this machine.
  - This machine has ROS2 Jazzy packages installed, but no ROS1 `catkin_make` environment.
- Verification performed:
  - Confirmed repository cloned successfully.
  - Read `README.md` and `CMakeLists.txt`.
  - Checked system packages and ROS environment.
- Result:
  - Upstream code cannot build here without porting.

## Step 1 - Create ROS2 port branch and logging
- Created git branch: `ros2-port-jazzy`
- Added this `PORTING_LOG.md` to record each verified change.
- Porting strategy:
  1. Make build system ROS2-compatible first.
  2. Introduce a minimal compilable target if full port is too large in one step.
  3. Port functionality incrementally with verification after each step.
  4. Commit each verified step with explicit commit message.
