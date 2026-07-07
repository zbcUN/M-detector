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

## Step 2 - Bootstrap ROS2 build system
- Goal: make the repository buildable as a ROS2 Jazzy package on this machine, even before the full algorithm port is finished.
- Changes made:
  - Replaced upstream ROS1 `catkin` `CMakeLists.txt` with a ROS2 `ament_cmake` version.
  - Replaced upstream ROS1 `package.xml` with ROS2 package metadata.
  - Added a minimal ROS2 entrypoint: `src/dynfilter_with_odom_ros2.cpp`.
- Why this step:
  - The original ROS1 package cannot even configure on this machine.
  - A minimal ROS2 node provides a verifiable foothold before porting the large ROS1 algorithm code.
- Verification to perform:
  - Run `colcon build` in a ROS2 workspace with this package.
  - Confirm binary `dynfilter_ros2` is generated.
- Current limitation after this step:
  - This is a bootstrap executable only.
  - The full `DynObjFilter` / `DynObjCluster` ROS1 algorithm has not yet been ported.

## Step 3 - Fix CMake Python variable family mismatch
- Goal: resolve the CMake mismatch where `find_package(PythonLibs)` was paired with `${Python3_INCLUDE_DIRS}` / `${Python3_LIBRARIES}`.
- Changes made:
  - In `CMakeLists.txt`, replaced:
    - `find_package(PythonLibs REQUIRED)`
  - With:
    - `find_package(Python3 REQUIRED COMPONENTS Development)`
- Verification command:
  - `source /opt/ros/jazzy/setup.bash && colcon build --packages-select m_detector --event-handlers console_direct+`
- Verification result:
  - Configure progressed through ROS2 + PCL discovery.
  - Failed at Python3 development detection:
    - `Could NOT find Python3 (missing: Development Development.Module Development.Embed)`
- Conclusion:
  - Variable-family mismatch was corrected, but Python dependency remained a blocker for the minimal ROS2 bootstrap target.

## Step 4 - Remove unnecessary Python dev linkage from minimal ROS2 executable
- Goal: unblock minimal bootstrap build by removing Python development requirements not used by `src/dynfilter_with_odom_ros2.cpp`.
- Changes made in `CMakeLists.txt`:
  - Removed `find_package(Python3 REQUIRED COMPONENTS Development)`.
  - Removed `${Python3_INCLUDE_DIRS}` from include directories.
  - Removed `${Python3_LIBRARIES}` from target link libraries.
- Verification command:
  - `source /opt/ros/jazzy/setup.bash && colcon build --packages-select m_detector --event-handlers console_direct+`
- Verification result:
  - CMake advanced further but failed in ament package parsing due interpreter selection:
    - `execute_process(/home/liuda/.local/bin/python3.11 ... package_xml_2_cmake.py ...)`
    - `ModuleNotFoundError: No module named 'catkin_pkg'`
- Conclusion:
  - Python include/lib mismatch no longer blocked configure.
  - Next smallest blocker was Python interpreter selection for ament tooling.

## Step 5 - Pin ament Python interpreter to system Python3 and achieve first successful ROS2 build
- Goal: ensure ament uses a Python interpreter on this machine that has `catkin_pkg`.
- Changes made in `CMakeLists.txt`:
  - Added before ROS2 `find_package(...)` calls:
    - `if(UNIX AND EXISTS "/usr/bin/python3" AND NOT DEFINED Python3_EXECUTABLE)`
    - `set(Python3_EXECUTABLE "/usr/bin/python3" CACHE FILEPATH "Python3 interpreter used by ament/cmake helpers")`
    - `endif()`
- Intermediate verification (hypothesis check):
  - `source /opt/ros/jazzy/setup.bash && colcon build --packages-select m_detector --event-handlers console_direct+ --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`
  - Result: successful configure/build/install, proving interpreter selection was the blocker.
- Final verification (persistent repo change only):
  - `source /opt/ros/jazzy/setup.bash && colcon build --packages-select m_detector --event-handlers console_direct+ --cmake-clean-cache`
  - Key proof lines:
    - `-- Found Python3: /usr/bin/python3 (found version "3.12.3") found components: Interpreter`
    - `[100%] Built target dynfilter_ros2`
    - `Finished <<< m_detector`
    - `Summary: 1 package finished`
- Result:
  - Minimal ROS2 executable now builds on this machine from repository state.

## Step 6 - Bring the first real main-chain algorithm sources into the ROS2 build
- Goal: move beyond the bootstrap stub and verify that the ROS2 target can compile the real main-chain algorithm sources.
- Scope chosen:
  - Keep the ROS2 entrypoint in `src/dynfilter_with_odom_ros2.cpp`.
  - Add the original core algorithm sources to the target build:
    - `src/DynObjFilter.cpp`
    - `src/DynObjCluster.cpp`
  - Port only the ROS API surface necessary for compilation in these files/headers.
- Changes made:
  - Updated the ROS2 entrypoint so it now instantiates and calls `DynObjFilter`, instead of only republishing input point clouds.
  - Patched ROS1 API usage in the core headers/sources so they compile against ROS2 publisher/node types.
  - Left algorithm logic intact as much as possible; this step focused on compile-ability of the main chain, not behavior parity yet.
- Verification command:
  - `source /opt/ros/jazzy/setup.bash && cd /home/liuda/ros2_ws && colcon build --packages-select m_detector --event-handlers console_direct+ --cmake-clean-cache`
- Verification result:
  - Build succeeded with the real algorithm objects included.
  - Key proof lines:
    - `[ 50%] Building CXX object CMakeFiles/dynfilter_ros2.dir/src/DynObjCluster.cpp.o`
    - `[ 75%] Building CXX object CMakeFiles/dynfilter_ros2.dir/src/DynObjFilter.cpp.o`
    - `[100%] Linking CXX executable dynfilter_ros2`
    - `[100%] Built target dynfilter_ros2`
    - `Finished <<< m_detector`
- Remaining issues after this step:
  - Build has warnings that should be cleaned later.
  - Runtime behavior is not yet fully validated with live ROS2 topics.
  - Other executables (`display_prediction`, `cal_recall`, Livox custom message path) remain unported.

## Step 7 - Verify runtime success of the main chain with synthetic ROS2 inputs (Scheme A)
- Goal: prove that the ROS2 port does not only compile, but can also run the main processing chain and publish outputs.
- Code added/changed:
  - Added `test_data_pub.py` as a synthetic ROS2 publisher for:
    - `/cloud_registered_body` (`sensor_msgs/msg/PointCloud2`)
    - `/aft_mapped_to_init` (`nav_msgs/msg/Odometry`)
  - Changed the script shebang to `/usr/bin/python3`.
- Why these changes were needed:
  - A runtime test needed a controllable data source because no bag file was available.
  - The shebang was changed because ROS2 Jazzy's `rclpy` on this machine is installed for system Python 3.12, while the default `python3` in Hermes resolves to a 3.11 environment and could not import `rclpy` correctly.
- Method:
  - Reused the ROS2 entrypoint `dynfilter_ros2`.
  - Used the synthetic ROS2 publisher to feed the point cloud and odometry topics above.
  - Observed both runtime logs and actual ROS2 graph visibility.
- Investigation outcome:
  - `dynfilter_ros2` processed data continuously and printed repeated dynamic-object results.
  - At first, topics appeared invisible because the verification shell was not in the same ROS domain as the spawned test processes.
  - Root cause confirmed by checking the real child-process environment: the ROS2 test processes were running with `ROS_DOMAIN_ID=3`.
- Final verification in matching domain:
  - With `export ROS_DOMAIN_ID=3`, the following became visible:
    - Nodes:
      - `/dynfilter_odom_ros2`
      - `/m_detector_test_data_pub`
    - Topics:
      - `/cloud_registered_body`
      - `/aft_mapped_to_init`
      - `/m_detector/frame_out`
      - `/m_detector/point_out`
      - `/m_detector/std_points`
  - `ros2 topic info /m_detector/point_out` reported:
    - `Type: sensor_msgs/msg/PointCloud2`
    - `Publisher count: 1`
  - `ros2 topic echo /m_detector/point_out --once` successfully returned a real `sensor_msgs/msg/PointCloud2` message.
- Conclusion:
  - Scheme A runtime verification is successful.
  - The main ROS2 ported processing chain can start, consume synthetic inputs, run the algorithm loop, and publish output topics.
  - The earlier invisibility issue was a ROS domain mismatch during observation, not a failure of the ported node itself.

