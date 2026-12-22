---
venue: ICRA
year: 2026
repo: RoboticsPolyu__FactorMPC
url: https://github.com/RoboticsPolyu/FactorMPC
commit: 9521ddf
paper: "Integrated Planning and Control on Manifolds: Factor Graph Representation and Toolkit"
languages: C++, Python
ros: "none for the replication (upstream package: ROS 1 Noetic, not built)"
upstream_docker: none
replication_files: "Dockerfile, docker/sim/ (CMakeLists.txt, run_demo.py, check_jacobians.cpp, velocity_jacobian.patch, overlay/, authors_gamma1p3_distance.csv)"
base_image: ubuntu:20.04
gpu_required: "no"
data: "none needed (closed-loop simulation); authors' own distance curve taken from IPN_MPC py/distance_to_obstacle.svg"
demo: "Authors' simulator IPN_MPC (commit b6a21ae, Sept 2025) without its window, linked to this repository's factors: static cylinder (Fig. 5) and cylinder moving at 2.4 m/s (Fig. 6), boundary distances compared with the paper"
run_command: "docker build -t factormpc:demo . && docker run --rm factormpc:demo"
result: partial
result_detail: "Demo prints FAIL (1 of 6 checks passed). Fig. 6 gamma 1.3: 3 mm RMS from the authors' own 7 s curve; gamma 0.3: smallest distance 0.009 m vs 0.012 in the paper, median difference 3 mm over 21 s; but gamma 0: -0.016 vs -0.121 m and gamma 1.3: 0.007 vs 0.109 m, so no growth with gamma in the overall minimum. Fig. 5 not reproduced: collisions with the reference at y = 0; at the shipped y = 0.10 m, 8.2/10.6 cm for alpha 1.2 (paper 5.0/6.6) and -2.4/0.6 cm for alpha 0.3 (paper 9.5/11.1), the opposite order"
fixes: "simulator taken from an older IPN_MPC commit that is no longer on any branch; GTSAM 4.0.3 built from source without TBB and -march=native; Pangolin window replaced by an empty class that also ends the program; small headers link the simulator to this repository's factors; IPN_MPC's own factors kept in a shared library (two factors defined twice)"
image_size: 2.19 GB
build_minutes: 6
date: "2026-12-22"
---

## Summary

FactorMPC writes the model predictive control of a quadrotor as a GTSAM factor graph with control barrier function (CBF) factors for obstacle avoidance. This repository holds the factors and a ROS node for a real quadrotor; its simulator is in the authors' second repository, IPN_MPC. The simulated experiments of Fig. 5 and Fig. 6 were run in closed loop with this repository's factors. No ROS node was started and nothing could command a vehicle.

The result is **partial**. The code does what the authors ran for Fig. 6: with gamma 1.3 it follows the authors' own stored curve within 3 mm RMS, and with gamma 0.3 it follows the curve printed in the paper with a median difference of 3 mm over 21 s. The printed curves for gamma 0 and gamma 1.3 differ from the code by about -0.1 m and +0.1 m near the obstacle, and Fig. 5 was not reproduced. The criterion written before the first run failed on five of its six checks and was not changed.

## Repository

- `GTSAMIntegration/`: the factors (CBF, dynamics, control limits, smoothness, joint positioning and control).
- `src/`, `app/`, `launch/`, `config/`: ROS 1 controller for a real quadrotor (mavros, VICON). It needs `quadrotor_msgs` and `uav_utils`, which are not in the repository (the README says `cp -r src/util/`, but there is no such folder). Not built, not run.
- The simulator: [IPN_MPC](https://github.com/RoboticsPolyu/IPN_MPC). Its master is now a restructured version for GTSAM 4.3. The version of the paper's time is commit `b6a21ae7` (16 September 2025; preprint 5 October 2025). It is not on a branch at present, but GitHub serves it by hash. That repository has no licence file, so the Dockerfile downloads it and none of its code is included here. It is the right version because:
  - the obstacle runs on a 1.10 x 0.50 m ellipse with the speed parameter 2.40 m/s (`src/dynamics/Quadrotor_SO3.cpp`, `getObsbyEllipsev`), as in Fig. 6 (the speed along the ellipse is 1.0 to 2.2 m/s in our logs); the static cylinder is at (2, 0) m, as in Fig. 5;
  - `py/plot_CBF_Traj.py` names the authors' logs: `CLY_ALPHA_0P3`, `CLY_ALPHA_1P4` (static cylinder), `CLG_ALPHA_1P4_BETA_0P0`, `..._BETA_0P3`, `CLY_ALPHA_1P4_BETA_1P3` (moving cylinder);
  - `py/distance_to_obstacle.svg` is the authors' own distance curve over the first 7 s; the script in the same commit is set to the gamma 1.3 log.
- The dynamics, limit, smoothness and cylinder CBF factors of the two repositories gave identical trajectories (all nine runs, compared column by column).

## Steps

1. Read the paper (arXiv 2510.04278), both repositories and their issues. Numbers in Fig. 5c and 6b were read from the page image at 600 dpi (the paper has no tables).
2. Wrote the criterion before the first run:

   Settings: shipped configuration (`POINT_OBS_SIGMA` 1, `SAFE_D` 0.05, horizon 30, 0.01 s step), `CBF_ALPHA` = alpha and `CBF_BETA` = gamma taken literally as in the authors' file names, 2100 steps. Fig. 6: `CBF_ALPHA` 1.4, reference at y = 0.10 m (shipped). Fig. 5: `CBF_BETA` 0, reference at y = 0 (as it looks in Fig. 5a; shipped value 0.10).
   - C1 (Fig. 5c) more distance with alpha 0.3 than with 1.2 on both passes of the first cycle
   - C2 (Fig. 5c) the four minima within 3 cm of the paper
   - C3 (Fig. 6b) smallest distance over 21 s grows with gamma
   - C4 (Fig. 6b) gamma 1.3 stays above the 5 cm margin, gamma 0 goes below 0
   - C5 (Fig. 6b) each smallest distance within 0.10 m of the paper
   - C6 gamma 1.3 within 0.10 m RMS of the authors' own curve over 7 s
3. Build. GTSAM 4.0.3 (the version in the README) compiled with `-j3`. Two build errors, both fixed in `docker/sim/`:
   - `namespace alias 'UAVFactor' not allowed here`: the header that links the simulator to this repository's factors now uses a using-directive;
   - `multiple definition of UAVFactor::VeCBFPdFactor1::evaluateError`: IPN_MPC defines two factors in both the header and the source file; a shared library, as upstream, accepts that.
4. Run 1: FAIL (only C6 passed). Run 2: trajectories identical to run 1. Run 3 (default user, no volume): same printed distances. The simulator uses fixed random seeds, so a repeat checks determinism, not spread.
5. After the FAIL, to understand it (none of this changes the verdict): 30 runs of Fig. 5 and 18 of Fig. 6 with other `POINT_OBS_SIGMA` (1, 0.05, 0.01), alpha and reference offsets, and 10 other noise seeds per setting. The demo now also prints Fig. 5 at the shipped offset as `[extra]`, outside the verdict.
6. Compared analytic and numerical derivatives of the factors (`check_jacobians`), and tested a correction (`docker/sim/velocity_jacobian.patch`, not applied).

All runs used 3 CPU cores of a shared computer and no GPU.

## Result

Run 3 (derivative lines shown below):

```
[fig5]   alpha 0.3: -12.56 / -10.18   paper  9.46 / 11.13   whole run -12.56
[fig5]   alpha 1.2:  -7.85 /   0.48   paper  4.95 /  6.62   whole run -19.70
[fig6]   gamma 0.0:  -0.016 at 16.06 s   paper  -0.121   below 5 cm for 0.37 s
[fig6]   gamma 0.3:   0.009 at 19.04 s   paper   0.012   below 5 cm for 0.34 s
[fig6]   gamma 1.3:   0.007 at 19.21 s   paper   0.109   below 5 cm for 0.11 s
[fig6]   gamma 1.3, first 7 s: RMS difference from the authors' own curve 0.003 m
[check] C1 NO, C2 NO, C3 NO, C4 NO, C5 NO, C6 yes      (abridged)
[demo] RESULT: FAIL
```

### Fig. 6: moving cylinder

Smallest boundary distance [m] at the six closest approaches of Fig. 6b:

| gamma | | 1 | 2 | 3 | 4 | 5 | 6 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | ours | 0.121 | 0.405 | 0.024 | 0.298 | -0.016 | 0.016 |
| 0 | paper | 0.024 | 0.327 | -0.073 | 0.212 | -0.121 | -0.085 |
| 0.3 | ours | 0.110 | 0.404 | 0.038 | 0.294 | 0.014 | 0.009 |
| 0.3 | paper | 0.109 | 0.406 | 0.085 | 0.297 | 0.018 | 0.012 |
| 1.3 | ours | 0.214 | 0.523 | 0.295 | 0.450 | 0.128 | 0.007 |
| 1.3 | paper | 0.315 | 0.612 | 0.394 | 0.539 | 0.291 | 0.109 |

- gamma 0.3 agrees with the printed curve. (Approach 3 is partly hidden in the figure.)
- gamma 1.3 agrees with the authors' own stored curve (0.214 and 0.523 m at approaches 1 and 2 in the SVG), but the curve printed in the paper is about 0.1 m higher there.
- The printed curves are about 0.1 m below ours for gamma 0 and about 0.1 m above ours for gamma 1.3 near the obstacle. We do not know the reason.
- Within our own runs, gamma 1.3 keeps more distance than gamma 0 at five of the six approaches and spends less time inside the 5 cm margin (0.11 s against 0.37 s). It does not stay outside the margin: at the last approach it comes to 0.007 m (0.008 to 0.020 m with 10 other seeds).
- gamma 0.3 and gamma 0 are almost the same, in our runs.

### Fig. 5: static cylinder

Smallest distance [cm] on the way out and on the way back of the first cycle. Only the first two rows count for the verdict.

| Reference | `CBF_ALPHA` | alpha 0.3 | alpha 1.2 |
| --- | --- | --- | --- |
| y = 0 (verdict) | alpha | -12.6 / -10.2 | -7.9 / 0.5 |
| y = 0.10 m (shipped) | alpha | -2.4 / 0.6 | 8.2 / 10.6 |
| y = 0.10 m (shipped) | 1 / alpha | 18.3 / 23.1 | 2.2 / 6.8 |
| paper, Fig. 5c | | 9.5 / 11.1 | 5.0 / 6.6 |

- With the reference exactly through the cylinder's axis the controller collides in all 15 settings tried on the way out. With alpha 0.3 it later loses control and flies away. Our choice of y = 0 was probably not the authors' setting; it stays as written before the first run.
- At the shipped offset the size of the distances is that of the paper, but taken literally the order is reversed: a larger `CBF_ALPHA` keeps **more** distance. The code asks for `h + alpha dh/dt >= 0` (`CBF_factor.cpp:102`, `:240`), the paper for `dh/dt + alpha h >= 0` (Eq. 6 and 18), so the code's alpha acts as the inverse of the paper's. With 1 / alpha the order is the paper's, but alpha 0.3 is then twice as far as in Fig. 5c.
- Ten other noise seeds: alpha 1.2 (literal) 4.1 to 8.7 cm out and 9.3 to 10.6 cm back; the other settings vary by less than 3 cm.
- The authors' file name for the larger value is `ALPHA_1P4`, the paper says 1.2.

### Solve time (Fig. 7)

Fig. 6 runs: mean 3.1 to 4.7 ms, maximum 16.0 to 20.4 ms over runs 1 to 3, against "under 20 milliseconds" in the text and peaks of about 15 ms in Fig. 7 (one run, gamma 0.3, was just over 20 ms). A fourth run, made later on a busier computer, had means of 3.5 to 5.0 ms and maxima of 23 to 27 ms, with the same distances. **Indicative only**: the computer was shared with other jobs. In Fig. 5 with alpha 0.3, where control is lost, the maximum was 21 to 25 ms.

### Derivatives of the factors

Worst relative error against central differences, over the active samples of 2000 random states:

| Factor | pose | velocity | input |
| --- | --- | --- | --- |
| `CBFPdFactor`, `CBFPdFactorCylinder` | < 1e-7 | < 1e-8 | - |
| `VeCBFPdFactor1`, `VeCBFPdFactorCylinder1`, static obstacle | < 1e-7 | < 1e-8 | < 1e-4 |
| `VeCBFPdFactor1`, moving obstacle | **4.5** | **0.52** | < 1e-4 |
| `VeCBFPdFactorCylinder1`, moving obstacle | **15.7** | **0.41** | < 1e-4 |
| `DynamicsFactorTGyro` | < 1e-9 | < 1e-9 | 0.005 |

- The velocity-extended factors have wrong pose and velocity derivatives when the obstacle moves. The residual multiplies dh/dp by the vehicle's velocity (`CBF_factor.cpp:100`, `:238`), while the second-derivative terms use the velocity relative to the obstacle (`CBF_factor.h:218`, `:302`). They are equal only for a static obstacle. The residual agrees with Eq. 22, which multiplies dh/dp by the vehicle's velocity.
- `DynamicsFactorTGyro` leaves out the thrust's effect on the position residual, 0.5 dt² (`factors.cpp:148-149`), a relative error of 0.005.

### Extra: the derivatives corrected (not part of the verdict)

`docker/sim/velocity_jacobian.patch` differentiates the residual as it is written. With it, the worst relative error for a moving obstacle falls below 1e-8 (pose) and 1e-9 (velocity); for a static obstacle nothing changes. Smallest distance [m] over 21 s of Fig. 6, range over six noise seeds (the default one and 2 to 6):

| gamma | as released | with the patch |
| --- | --- | --- |
| 0 | -0.018 to -0.008 | -0.032 to -0.030 |
| 0.3 | 0.005 to 0.009 | -0.028 to -0.023 |
| 1.3 | 0.007 to 0.020 | 0.051 to 0.076 |

- With the patch, gamma 1.3 stays outside the 5 cm margin in all six runs. For gamma 0 and 0.3 the smallest distance becomes 1 to 4 cm smaller.
- The patch moves the gamma 1.3 run slightly away from the authors' stored curve (0.013 to 0.017 m RMS over 7 s, against 0.003 to 0.007 m), as expected if that curve was made with the released derivatives.
- The other way to make residual and derivatives agree is to multiply dh/dp by the relative velocity in the residual, which accounts for the obstacle's motion in dh/dt. The derivatives then pass too. The smallest distances were -0.067 to -0.064 m (gamma 0), -0.038 to -0.035 m (gamma 0.3) and 0.002 to 0.012 m (gamma 1.3), and the RMS difference from the stored curve about 0.09 m. This is a change of the method, so it is not offered as a patch.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/RoboticsPolyu__FactorMPC.git
cd RoboticsPolyu__FactorMPC
docker build -t factormpc:demo .
docker run --rm factormpc:demo          # about 2 minutes; exit code 1 because the verdict is FAIL

# keep the logs and the figure
mkdir -p out
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/out:/out" -e OUT_DIR=/out factormpc:demo

# the simulator's own copy of the factors
docker run --rm factormpc:demo python3 /opt/FactorMPC/docker/sim/run_demo.py --factors ipn

# only the derivative test; then the same with the corrected derivatives
docker run --rm factormpc:demo /opt/sim_build/check_jacobians
git apply docker/sim/velocity_jacobian.patch && docker build -t factormpc:patched .
docker run --rm factormpc:patched /opt/sim_build/check_jacobians
```

The patch file is on the branch of the pull request, not on `osrr-replication`. If the build cannot resolve host names, add `--network=host`.

## Limitations / notes

- Not run: EGO-Planner comparison (Fig. 5; its setup is not in the repositories), multi-obstacle scene (Fig. 8, no numbers in the paper), all real flights (Fig. 10 and 11, hardware).
- The vehicle model is the authors' (point mass with drag, thrust and body rates applied directly), not a stand-in.
- The simulator creates its thrust and gyro noise generator anew in every step, so that noise is a constant offset, not random.
- The paper gives neither the CBF weight (`POINT_OBS_SIGMA`) nor alpha for Fig. 6; the shipped weight and the alpha in the authors' file names were used. The weight was 0.01 until August 2025 and 1 in the September commit.
- The Pangolin window was replaced by an empty class. Two environment variables were added to the simulator (`REF_Y_OFFSET`, `MEAS_SEED`); without them it behaves as upstream.
- Paper values come from reading figures; reading error is about 0.01 m in Fig. 6b and 0.3 cm in Fig. 5c.

## Reviewer note (2026-12-22)

- The values of Figs. 5 and 6 agree with the logs of runs 1 and 2. The criterion was written before the first run. In the source, `VeCBFPdFactor1` builds its second-derivative terms from the relative velocity `v_diff` (`CBF_factor.h:218`), as described.
- `partial`, with one of six checks passed. The agreement with the authors' own stored curve (3 mm) shows that the released code and settings are close to theirs; it does not confirm the printed Fig. 6b for gamma 0 and 1.3, nor Fig. 5, for which the reference path and the CBF weight are not given in the paper.
- IPN_MPC has no licence file: its code is downloaded at build time and not included here. The commit used is not on a branch at present.
