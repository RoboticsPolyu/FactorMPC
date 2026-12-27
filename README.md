# FactorMPC for a twin-propeller boat

[中文操作手册](操作手册.md) · [MPC parameters](config/boat_mpc.yaml) · [SITL runner](test/boat_sitl.py)

FactorMPC tracks a circle using **PX4 v1.16 SITL and the official Gazebo Classic boat** (`gazebo-classic_boat`, airframe 1070). The default mission is one counterclockwise lap of radius 12 m at 1.5 m/s.

## Run on a configured host

Use a simulation-only host. Disconnect hardware and telemetry bridges and stop other PX4 instances. The runner sends simulated manual inputs, requests OFFBOARD and arms the simulated boat.

```bash
cd ~/factormpc_cpp_ws
source install/setup.bash
~/ipn_sitl/env/bin/python src/FactorMPC/test/boat_sitl.py --view
```

The Gazebo Classic camera follows the boat. Omit `--view` for a headless run. To change the mission, pass `--radius` in metres, `--speed` in m/s and `--laps` as a positive integer. Speed must be in (0, 2] m/s and speed divided by radius must be below the configured yaw-rate limit.

## First-time setup

The commands assume a checkout at `~/factormpc_cpp_ws/src/FactorMPC` and the default isolated colcon install layout. The ROS 2 package is `factor_mpc_ctrl`.

| Component | Prerequisite |
|---|---|
| Controller | ROS 2 Jazzy, colcon, C++17, MAVROS message headers and GTSAM development files |
| PX4 | v1.16.0 built under `~/ipn_sitl/px4/build/px4_sitl_default`, including the generated MAVLink headers |
| Python | `~/ipn_sitl/env/bin/python` with NumPy, Jinja2, pymavlink and pyulog |
| Simulator | Gazebo Classic 11 in `~/ipn_sitl/gz11`, plus Make, pkg-config and curl |

If the Gazebo environment is missing, these are the package versions used on the ARM64 test host.

```bash
micromamba create -p ~/ipn_sitl/gz11 -c conda-forge \
  'gazebo=11.15.1=qt5origname*' libprotobuf=7.35.1 libboost-devel=1.90 tinyxml eigen=5.0.1
```

Build the controller, run the boat tests and compile the simulator plugins.

```bash
cd ~/factormpc_cpp_ws
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 colcon build --packages-select factor_mpc_ctrl \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ctest --test-dir build/factor_mpc_ctrl -R '^boat_' --output-on-failure
bash src/FactorMPC/test/build_classic_boat.sh
```

The [plugin build script](test/build_classic_boat.sh) downloads the Gazebo Classic sources pinned by PX4 v1.16, verifies the archive and adapts the Boost.Asio API in build copies. The runner uses the official `boat.world` and `boat.sdf.jinja` from that archive.

## Control and configuration

Gazebo models the hull, water forces, propellers and sensors. PX4 runs EKF2, closes the velocity and steering loops and allocates the two motor commands. The Python runner manages the processes, MAVLink connection and logs.

The [C++ controller](app/boat_mpc.cpp) solves a 15-step horizon at 0.1 s per step. The [SE(2) factor](include/boat_mpc.hpp) computes longitudinal acceleration and yaw rate. The adapter estimates course from heading and nominal sideslip, then converts MPC commands into velocity setpoints for PX4.

Edit [config/boat_mpc.yaml](config/boat_mpc.yaml) and restart the runner, or pass `--config /path/to/boat.yaml`. The runner reads the source YAML at startup. Pose weights apply to local x, y and yaw. All weights multiply residuals before squaring. Both command limits must be positive.

To check a single solve without launching Gazebo, supply time, x, y, course and speed on stdin. The two outputs are acceleration in m/s² and yaw rate in rad/s.

```bash
cd ~/factormpc_cpp_ws
source install/setup.bash
echo '0 12 0 1.57 0' | ros2 run factor_mpc_ctrl boat_mpc 12 1.5 0.1 \
  --ros-args --params-file src/FactorMPC/config/boat_mpc.yaml \
  -p limits.acceleration_x_mps2:=1.0
```

## Verify a run

The runner prints a new `log/gazebo-classic-boat-*` directory. Open `circle.html` for replay and `circle.csv` for samples. Inspect `gazebo.log`, `px4.log`, `boat_mpc.log` and `log/*/*.ulg` for simulator, firmware and controller diagnostics.

A successful run enters OFFBOARD, disarms and prints `PASS`. The runner checks both motor channels for activity. It requires XY RMSE below 0.30 m, final XY error below 0.15 m and absolute lap-count error below 0.05 turns. Position errors compare EKF2 estimates with the time-matched reference over the full tracking interval, including acceleration from rest.
