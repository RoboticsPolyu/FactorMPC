[SITL 与实机操作手册](操作手册.md) · [六条 CSV 的交互回放](replay.html)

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

Use an isolated simulation host with the existing `~/ipn_offboard` launcher,
state predictor and `~/ipn_sitl` PX4 SIH installation. The scripts use localhost
on ROS domain 181 and send synthetic RC inputs. Disconnect real flight
controllers and run only one simulation at a time.

### Fly a CSV trajectory

From the workspace, run the following after building the controller.

```bash
cd ~/factormpc_cpp_ws
bash src/FactorMPC/test/run_csv.sh Tracking_half_moon 1.0
```

Choose any filename stem in [outdoor/with_history](outdoor/with_history).
Only the original playback speed (1.0) is supported. The runner starts PX4,
takes off, enters OFFBOARD, follows the trajectory and returns to POSCTL
before landing. It restores the simulator's `MIS_TAKEOFF_ALT` during cleanup.

Check for a zero exit code, `landed and disarmed` in `flight.log` and
`complete` in `reference_error.csv` in the printed `log/sitl-*` directory.
The summary measures 3D position error against the reference at 601 points
from 0 to 6 seconds. It reports RMS, 95th percentile and maximum in cm.
Coverage alone does not establish tracking accuracy. To recompute the
summary, replace `RUN_ID` with the suffix printed by the runner.

```bash
python3 src/FactorMPC/test/reference_error.py log/sitl-RUN_ID
```

See `csv_track.csv` for the samples and `profile.json` for run overrides.
`Tracking_eight_figure` automatically loads [its tuned profile](test/eight_profile.json).

### Run the 25 cm step test

```bash
cd ~/factormpc_cpp_ws
bash src/FactorMPC/test/sitl.sh
```

The step test overrides
hover and maximum thrust fractions to 0.4905 and 1.0, enables body-frame
velocity and sets linear drag to 1.0/s. PX4 handles takeoff and landing.
A synthetic RC switch selects OFFBOARD and a 25 cm eastward position step.
The test checks the final 40 command samples against a 10 cm 3D RMS limit,
then checks displacement after command loss against a 20 cm limit.
The 1 m abort radius is measured from the prestream start. Raw MAVROS local
odometry, controller outputs and mode transitions are under `log/sitl-*/`.
These checks use estimated position, not simulator ground truth.

### Horizon tracking error

The step test sets `control.velocity_correction_tau_s` to 0.25 s. This adds
a low-pass estimate of the difference between position increments per second
and reported world velocity. The normal launch default is zero (disabled).
Use `SITL_TAU=0 bash src/FactorMPC/test/sitl.sh` to compare without it.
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
