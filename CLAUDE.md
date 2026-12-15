# CLAUDE.md

## What this is

JHU ASCO **aerial_autonomy** ("AA"): a ROS 1 (catkin) C++ framework of task-level, fault-tolerant
Boost.MSM state machines, controllers, controller connectors, estimators and trackers for UAVs and aerial
manipulators. It is the software framework released with Dimmig, Goodridge, Baraban, Zhu, Bhowmick,
Kobilarov, "A Small Form Factor Aerial Research Vehicle for Pick-and-Place Tasks with Onboard Real-Time
Object Detection and Visual Odometry" (IROS 2023, DOI 10.1109/IROS55552.2023.10342295, arXiv 2308.01398;
footnote 2 of the paper links this repo). The repo is at master `ae066af` (2021-12-07); the paper's
pick-and-place pipeline uses the AA state machine, an acceleration-based RPYT controller tracking a 9th-degree
polynomial reference (`RPYTBasedReferenceController` + `PolynomialReferenceTrajectory`) and visual servoing
to tracked objects.

## Layout

- `include/aerial_autonomy/`, `src/` - `state_machines/` (uav, visual_servoing, pick_place, sensor_place, mpc,
  uav_arm_sysid, joystick), `actions_guards/`, `logic_states/`, `controllers/`, `controller_connectors/`,
  `robot_systems/` (UAVSystem, UAVVisionSystem, UAVArmSystem, ArmSystem), `system_handlers/`,
  `system_handler_nodes/` (`uav_system_node`, `uav_vision_system_node`, `uav_arm_system_node`, ...),
  `trackers/` (alvar, ROI, simulated), `estimators/`, `sensors/`, `types/` (reference trajectories), `log/`.
- `events/` - event lists turned into headers by `cmake/add_event_function.cmake`.
- `proto/` - protobuf configs; `param/*.pbtxt` - robot/state-machine configs (simulator and Matrice/HIL).
- `launch/` - `simulator.launch` (uav_system_node with quad_simulator_parser), `pick_place_simulator.launch`,
  `visual_servoing_simulator.launch`, Matrice hardware launches.
- `tests/` - ~90 gtest/rostest targets declared in `CMakeLists.txt`; arm-related tests only with
  `USE_ARM_PLUGINS=ON`.
- `scripts/` - rqt GUI plugin (`rqt_aerial_autonomy_gui`), doc/coverage scripts, MATLAB hand-eye calibration.
- `neural_network_model_data/` - small weight files for an AIRM residual-dynamics model (MPC, unused here).

## Build (upstream)

Ubuntu 18.04 + ROS Melodic. External deps: protobuf 3.0, glog, armadillo, OpenCV 3 with the contrib tracking
module, googletest 1.8.0, GCOP (`jhu-asco/gcop`, built with `USE_CASADI=ON`, which needs CasADi at commit
54bde1c and Eigen >= 3.3.7), and in the catkin workspace `quadcopter_parsers` (parsernode,
quad_simulator_parser), `gcop_ros_packages/gcop_comm`, optionally `arm_plugins` (+ the JHU GitLab packages
`controllers` and `dynamixelsdk`). Then `catkin build [-DUSE_ARM_PLUGINS=OFF]`;
`catkin build aerial_autonomy --catkin-make-args run_tests`. Note the global flags `-Werror --coverage
-march=corei7 -ffast-math`.

## Run (upstream)

```bash
roslaunch aerial_autonomy simulator.launch                       # state machine + simulated quadrotor
roslaunch aerial_autonomy simulator_rqt_aerial_autonomy.launch   # rqt GUI to send events
```
Topics (remapped by the launch): `/rqt_gui/event_trigger` (std_msgs/String event names such as `Takeoff`,
`Land`, `Abort`), `/rqt_gui/pose_command_combined` (PoseStamped -> `PositionYaw` event),
`/rqt_gui/velocity_yaw_command`, `/rqt_gui/system_status` (HTML status with robot data and current state).

## Docker (replication)

- `Dockerfile` (stage `deps` from `ros:melodic-ros-base-bionic`): refreshes the expired ROS apt key; builds
  googletest 1.8.0 (bionic package sources), Eigen 3.3.7, CasADi 54bde1c (C++ only), GCOP cba7f12 (libraries
  only, `USE_CASADI=ON`); the final stage builds a catkin workspace `/ws` with parsernode + quad_simulator_parser
  (quadcopter_parsers 51466a6), gcop_comm (gcop_ros_packages 7aa4eaa) and this repo (`/opt/aa`, symlinked)
  with `-DUSE_ARM_PLUGINS=OFF`, and compiles the test targets. `MAKE_JOBS` build arg (default 3). Runs as
  non-root user `aa`. Build-time workarounds (no upstream file edited):
  - `docker/opencv_shim/` (`-DOpenCV_DIR`): Ubuntu's OpenCV 3.2 has no contrib `tracking` module, which
    CMakeLists.txt requires although nothing uses it (only `opencv2/video/tracking.hpp`, cv::KalmanFilter);
    the shim reports it found and links opencv_video/imgproc/core.
  - `CMAKE_CXX_FLAGS="-Wno-error=sign-compare -include boost/utility/enable_if.hpp -include cmath"`: gtest
    1.8.0 headers trigger sign-compare under `-Werror`; Boost 1.65 `msm/front/functor_row.hpp` lacks its
    enable_if include; two reference-trajectory headers use std::fabs without `<cmath>` (test targets only).
- `docker/run_demo.sh` (default CMD): `docker/run_tests.sh` (`catkin build aerial_autonomy --catkin-make-args
  run_tests` + `docker/summarize_tests.py` over the JUnit XML), then two simulated flights driven by
  `docker/flight_demo.py` on the rqt GUI topics, parsing the HTML system status:
  1. `goal`: upstream `simulator.launch`; Takeoff, PositionYaw goal `AA_GOAL` (default 1,2,3), Land; checks
     the state sequence and a goal error < 0.2 m.
  2. `vs`: `docker/launch/visual_servoing_rpytref_simulator.launch` = upstream visual_servoing_simulator.launch
     with `docker/param/visual_servoing_rpytref_state_machine_config.pbtxt` (connector_type `RPYTRef`:
     polynomial reference + RPYT reference controller, the paper's controller); a simulated object is
     published on `/simulated_ros_tracker/target_tracker_point` (`AA_TARGET`, default 2,1,1.5), TrackROI
     servos to relative pose goal 0 (0, -0.595, 0.255, yaw 90 deg), then Land; checks error < 0.2 m.
  `--no-tests` skips the test suite. Ends with `[demo] RESULT: PASS|FAIL`; outputs (logs, glog) in
  `AA_OUTPUT_DIR` (default `mktemp -d`).

```bash
docker build --progress=plain -t osrr/jhu-asco__aerial_autonomy:demo .
docker run --rm -e ROS_DOMAIN_ID=6 osrr/jhu-asco__aerial_autonomy:demo
docker run --rm osrr/jhu-asco__aerial_autonomy:demo /opt/aa/docker/run_demo.sh --no-tests
```

Not replicated: arm-based pick-and-place/sensor-place state machines (need `arm_plugins`, whose
`controllers`/`dynamixelsdk` deps are login-gated), and the paper's hardware experiments (Snapdragon-class
vehicle, VO, onboard detector, GREP gripper).
