[SITL 与实机操作手册](操作手册.md)

# FactorMPC for ROS 2 Jazzy

The ROS 2 package `factor_mpc_ctrl` runs a C++ quadrotor controller with
factor graph MPC or differential flatness control (DFBC). It uses external
fused odometry, RC mode switches and online thrust estimation. The ROS 1
fusion nodes, JPCM and obstacle factors are excluded from this build.

## Build and test

Install ROS 2 Jazzy, colcon, MAVROS messages and GTSAM development files.
These commands assume a checkout at `~/factormpc_cpp_ws/src/FactorMPC`.
The ROS package name stays `factor_mpc_ctrl` even if the directory changes.

```bash
cd ~/factormpc_cpp_ws
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j3 colcon build --packages-select factor_mpc_ctrl --cmake-args -DCMAKE_BUILD_TYPE=Release -DGTSAM_DIR=/usr/lib/cmake/GTSAM
source install/setup.bash
ROS_DOMAIN_ID=169 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 src/FactorMPC/test/ros2_smoke.py
```

If the checkout moved or was renamed, add `--cmake-clean-cache` before
`--cmake-args` on the first rebuild to refresh the cached source path.

The smoke test remaps all vehicle endpoints to a private mock. It exercises
hover, vertical and yaw commands, thrust and rate limits and input timeouts.
It does not simulate vehicle dynamics. Validate in SITL before hardware use.

## PX4 software-in-the-loop test

Gazebo Harmonic runs the physics and sensors for a Holybro S500 approximation.
The launcher uses PX4 v1.16.0 with its Holybro S500 airframe defaults and
Gazebo motor outputs. The model assumes a 500 mm diagonal, 0.908 kg total
mass and 10-inch props. Inertia and propulsion are estimates. The sensor
and motor plugins come from PX4's Gazebo model submodule.

Use an isolated host with the existing ~/ipn_offboard SITL
helpers, MAVROS, and ~/ipn_sitl/env with PX4 build dependencies and pymavlink.
Disconnect hardware before running synthetic RC. Run one simulation at a time.
Build once with the Jazzy Gazebo vendor packages available to CMake.

```bash
cd ~/ipn_sitl/px4
source /opt/ros/jazzy/setup.bash
source ../env/bin/activate
cmake -S . -B build/factor_gz -G Ninja -DCONFIG=px4_sitl_default
cmake --build build/factor_gz -j4 --target px4
deactivate
cd ~/factormpc_cpp_ws
bash src/FactorMPC/test/sitl.sh
```

The last command runs an automatic flight test on localhost, ROS domain 181.
The desktop launcher uses OGRE and Qt X11 on systems with DISPLAY set.
This avoids an OGRE 2 startup freeze on Parallels. The camera requests
follow mode for the S500. The window closes when the test ends.
The ground grid has 1 m cells with heavier lines every 5 m. A blue line
shows the 3D CSV reference, excluding takeoff, braking and landing.
It starts at the nominal origin and shifts to the measured hover XY before
playback. The preview uses up to 201 samples. Control uses the full CSV.

![S500 following the blue reference above the 1 m Gazebo grid](gazebo.png)
Set `HEADLESS=1` to skip the GUI. Set `PX4_BUILD` to an absolute path
to use another Gazebo-enabled PX4 build. Each run stores the generated
`s500/model.sdf`, PX4 parameters and logs in its own output directory.

### Fly a CSV trajectory

From the workspace, run the following after building the controller.

```bash
cd ~/factormpc_cpp_ws
bash src/FactorMPC/test/run_csv.sh Tracking_half_moon 1.0
```

Choose any filename stem in [outdoor/with_history](outdoor/with_history).
Only the original playback speed (1.0) is supported.
After alignment and a 3 s hover, the six moving-start trajectories
accelerate from rest for 4 s before the original CSV begins. The circle
already starts at rest. Outdoor flights retain their existing maneuver.
The runner starts PX4,
takes off, enters OFFBOARD, follows the trajectory and returns to POSCTL
before landing.

Check for a zero exit code, `landed and disarmed` in `flight.log` and
`complete` in `reference_error.csv` in the printed `log/sitl-*` directory.
The summary measures 3D position error against the reference every 10 ms
from zero to the last CSV timestamp. It reports RMS, 95th percentile and maximum in cm.
Coverage alone does not establish tracking accuracy. To recompute the
summary, replace `RUN_ID` with the suffix printed by the runner.

```bash
python3 src/FactorMPC/test/reference_error.py log/sitl-RUN_ID
```

See `csv_track.csv` for samples and `factor_mpc.yaml` in the run directory for the exact controller configuration. All trajectories use the same configuration.

### Generate and check the six hover approaches

From the FactorMPC repository, with NumPy, SciPy and PyYAML installed, run

```bash
python3 test/generate_transition.py
python3 test/test_transition.py
```

The generator writes 100 Hz CSVs to `outdoor/with_transition/`. To change
the duration, add `--duration 5 --output-dir /tmp/approaches` and fly a
generated file with `bash test/run_csv.sh /tmp/approaches/Tracking_half_moon.csv`.
The standard `run_csv.sh` command generates a fresh 4 s approach in the run
folder and checks it against the installed controller limits before launch.

The default approach starts at −5.9 s with zero velocity, acceleration and
jerk. It matches the first source state at −1.9 s and retains the original
history and 0–6 s command samples. Total playback is 11.9 s. The approach
moves forward from hover, translating the rest of the path in XY. Check
the resulting footprint for clearance. There is no obstacle collision check.
Some paths decelerate at the join, so speed can peak just before it.

The generator computes attitude only for the approach using acceleration,
gravity and ZYX yaw. It preserves the source CSV rows, including quaternions.
The publisher interpolates `qx,qy,qz,qw` along the shortest arc and sets
`PositionCommand.has_orientation` and `orientation` (body FLU to world ENU).
MPC transforms this attitude into its local heading frame. Yaw-only
commands retain the thrust-based fallback. At 1× speed the publisher also
sets `has_control`, `thrust_per_mass` (m/s²) and `body_rates` (FLU rad/s)
from the CSV. MPC uses these values for the control prior and cold start.
Between samples the four components are interpolated on the same clock as
the position. Commands without these inputs use adjacent reference states
to derive the prior. The optimizer still enforces the configured limits.
Drag still affects MPC
translation and thrust prediction. Rebuild and restart all publishers
and subscribers after changing the PositionCommand message definition.
The launch check covers tilt, specific force, and body rates through the
first source interval. The subsequent original commands can exceed these
limits. Simulated tracking errors and motor saturation require separate review.

### Fly a 30-second circle

Run `bash src/FactorMPC/test/run_csv.sh Tracking_circle` from the workspace.
For level trajectories, SITL requests a 2.5 m takeoff before aligning to 1 m.
The reference starts at hover and makes one counterclockwise lap around a
centre 5 m west of the start. Peak reference speed is 2.29 m/s. Height is 1 m above the sampled ground and
yaw stays at zero. All 3,001 samples from 0 through 30 s are included.
Velocity, acceleration and jerk are zero at both ends. To regenerate it,
run `python3 src/FactorMPC/test/generate_circle.py --radius 5`.

### Plot a CSV flight

From the workspace, run `python3 src/FactorMPC/test/plot_flight.py --show`
with NumPy and Matplotlib installed. Pass a run directory such as
`log/sitl-RUN_ID` to select an older flight. Omit `--show` for headless use.
The script saves trajectory, position, velocity and orientation PNGs in
the run's `plots/` directory.

Plots cover CSV playback including negative history time. Position uses
the aligned reference and MAVROS odometry from `csv_track.csv`. Velocity
and attitude compare the saved run CSV with the controller's state estimates
in `mpc.csv` or `dfbc.csv`. Velocity and orientation plots shift measured samples left by 200 ms. Position and trajectory plots use the original timestamps. CSV runs save plots automatically. Older DFBC runs without controller telemetry produce only trajectory and position plots. For generated approaches, orientation comes
from the saved CSV quaternion. Angles are unwrapped in degrees.

### Run the 25 cm step test

```bash
cd ~/factormpc_cpp_ws
bash src/FactorMPC/test/sitl.sh
```

The SITL controller reads `/mavros/local_position/odom` directly with `control.body_frame_velocity: true`. SITL copies `config/factor_mpc.yaml` from the source tree at startup. The transition generator and controller share this snapshot. Check the velocity frame and thrust calibration before running. PX4 handles takeoff and landing.
A synthetic RC switch selects OFFBOARD and a 25 cm eastward position step.
The test checks the final 40 command samples against a 10 cm 3D RMS limit,
then checks displacement after command loss against a 20 cm limit.
The 1 m abort radius is measured from the prestream start. Raw MAVROS local
odometry, controller outputs and mode transitions are under `log/sitl-*/`.
These checks use estimated position, not simulator ground truth.

### Horizon tracking error

Set `control.velocity_correction_tau_s` in YAML to a positive time constant to filter the difference between position increments per second and reported world velocity. Zero disables the filter.
The filter relies on monotonic odometry measurement timestamps and resets on
gaps or jumps. Verify it separately before enabling with another estimator.

The test sets `FACTOR_MPC_TRACE` to a fresh CSV path. For each solve,
step 0 is input odometry. The remaining steps propagate the bounded control sequence
from that odometry and compare the result to the stage references in ENU.
Logging is synchronous and disabled outside the test unless explicitly set.
Use the following commands from the workspace for complete step trials.

```bash
python3 src/FactorMPC/test/horizon_errors.py log/sitl-RUN_ID
python3 src/FactorMPC/test/plot_horizon.py log/sitl-RUN_ID
```

Replace the example path with one or more run directories. The scripts
use the first four seconds of the 25 cm command, including the transient.
Each prediction contributes its squared Euclidean position error. The
plots compare predictions with the reference, not future measurements.
The separate measured RMSE uses raw MAVROS positions throughout the command.
The original final-40-sample 10 cm check remains in the flight runner.

## Launch

```bash
source ~/factormpc_cpp_ws/install/setup.bash
ros2 launch factor_mpc_ctrl factor_mpc.launch.py odom:=/vicon/odom
```

Use `config:=/absolute/path/to/factor_mpc.yaml` to override the installed
startup parameters. The node prestreams MAVROS attitude targets even in manual
mode once FCU, odometry, IMU and required RC inputs arrive. Run only one
setpoint publisher. RC channel 9 selects hover, channel 6 enables commands
and channel 8 retains the original reboot switch. Auto-arm defaults to false.

- Supply ENU position and world-from-FLU attitude. Velocity defaults to world
  coordinates. Set `control.body_frame_velocity` for body-frame twist.
- Publish `factor_mpc_ctrl/msg/PositionCommand` on `/position_cmd` after
  entering hover. Use SI units and radians. The solver projects position,
  velocity, acceleration and yaw rate across the horizon at the control period.
- `/takeoff_land` uses `factor_mpc_ctrl/msg/TakeoffLand` (1 takeoff, 2 land).
  `/debugPx4ctrl` uses `factor_mpc_ctrl/msg/Px4ctrlDebug`.
- The solver adapts IPN_MPC's `apps/terminal_thrust_gyro_setpoint_mpc.cpp`
  using its `factor_mpc` implementation for distro GTSAM. It uses terminal
  thrust/gyro factors, LQR terminal information, warm starts and bounded
  coordinate descent in place of the simulator's gtsam_unstable QP solver.
  The first control is specific force and three FLU body rates. Check the
  thrust calibration, actuator bounds and estimator response for your vehicle.

## Acknowledgments

This project builds on ZJU-FAST-Lab’s Fast-Drone-250, GTSAM and ROS.

## Citation

If you use this work in your research, please consider citing:

```bibtex
@ARTICLE{11082016,
  author={Yang, Peiwen and Wen, Weisong and Bai, Shiyu and Hsu, Li-Ta},
  journal={IEEE Transactions on Vehicular Technology},
  title={Tightly Joined Positioning and Control Model for Unmanned Aerial Vehicles Based on Factor Graph Optimization},
  year={2025},
  volume={},
  number={},
  pages={1-15},
  keywords={Uncertainty;Autonomous aerial vehicles;Vehicle dynamics;Aerodynamics;Global navigation satellite system;Trajectory;Cost function;Motion control;Covariance matrices;Pipelines;Positioning;Model predictive control (MPC);Dynamic model;Factor graph optimization (FGO);Joint optimization;Positioning uncertainty, Unmanned aerial vehicles (UAV)},
  doi={10.1109/TVT.2025.3589556}}
```
