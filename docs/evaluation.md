# Evaluation

The record of what was evaluated, including options that were removed because they lost (see
[Removed options](#removed-options)). The README summarizes the current default. Commands use
[`kitti_evaluation`](../amcl_3d_core/tools/kitti_evaluation.cpp) and
[`kitti_benchmark.py`](../amcl_3d_core/tools/kitti_benchmark.py) for KITTI and
[`autoware_evaluation`](../amcl_3d_core/tools/autoware_evaluation.cpp) for an Autoware rosbag;
options of removed features no longer exist in the tools (they are in the history, last at commit
`16e6588`, or `c419cb6` for the GICP refinement).

## Removed options

Options that a measured alternative beats, or that the default configuration makes ineffective,
were removed to keep the parameters few. Each existed until commit `16e6588` (PR #30), the GICP
refinement until `c419cb6` (PR #32), and can be restored from there.

| removed | parameter | replaced by | evidence |
|---|---|---|---|
| annealed particle filter (`AnnealedUpdate`) | `scan_annealing_layers` | tempered SMC (`scan_tempered_smc`) | 6 KITTI sequences x 3 seeds, 500 particles: RMSE 0.081 m nominal / 0.146 m after kidnapping, NEES 0.44 (overconfident), 6 likelihood evaluations, 5.7 / 1.8 ms (CPU / CUDA); tempered SMC with random walk moves and a conditional ESS of 0.15: 0.075 / 0.104 m, NEES 3.38, 5.3 evaluations, 4.8 / 1.8 ms. On an analytic Gaussian posterior annealing keeps 74-82 % of the variance; tempered SMC is within 15 % ([Tempered SMC](#tempered-smc), [Gradient-based moves](#gradient-based-moves-and-the-default)) |
| MALA and preconditioned MALA moves | `scan_tempered_smc.kernel: mala, preconditioned_mala` | `random_walk`, `gauss_newton` | MALA does not mix in 6 DoF (0.224 m, acceptance 0.14); preconditioned MALA (0.072 m nominal, 0.124 m kidnapped, 8.3 ms) lies between the random walk (cheaper, recovers better) and Gauss-Newton (more accurate) ([Gradient-based moves](#gradient-based-moves-and-the-default)) |
| GICP likelihood (`GicpLikelihood`) | `point_cloud_likelihood.type: gicp` | `ndt` (same voxel map) | KITTI 07, 3 seeds: 0.114-0.118 m at 4.0 ms against NDT 0.111-0.114 m at 2.7 ms; with zero scan covariances it is NDT exactly, and no scan covariance variant improved on NDT ([Scan likelihoods](#scan-likelihoods)) |
| NDT scan matching (`NdtScanMatcher`, PCL) | `scan_matching.type: ndt`, `scan_matching.ndt.*` | GICP refinement | KITTI 07 with the cm-level configuration: 0.041-0.042 m against GICP 0.038-0.040 m; from offset ground truth poses PCL's NDT stayed ~0.25 m off, GICP within 2 cm ([Centimeter-level accuracy](#centimeter-level-accuracy)) |
| scan matching feedback | `scan_matching.feedback`, `feedback_stddev` | - | fused the scan a second time as a pose observation, which makes the filter overconfident by construction; tempered SMC keeps the particles where the scan fits without it |
| GICP refinement of the published pose (`ScanMatcher`, `GicpScanMatcher`) | `scan_matching.*`, `tools/config/kitti_accurate.yaml` | the particle estimate with the motion noise matched to the odometry | Autoware rosbag (real odometry, Autoware's 1500-point scans): the GICP pose jumps by 0.10-0.12 m from one scan to the next, so it replaced a smooth estimate by a noisy one: 0.067 -> 0.150 m RMSE, scan-to-scan jitter 0.019 -> 0.112 m (motion noise / 10, 20 effective points, seed 1; with the previous defaults 0.133 -> 0.156 m). It needs dense scans: on KITTI's (~7500 points) it gave 0.038-0.040 m ([Autoware rosbag](#autoware-rosbag-real-odometry), [Centimeter-level accuracy](#centimeter-level-accuracy)) |
| NDT candidates of the 7 face-neighboring voxels | `point_cloud_likelihood.ndt.search_neighbors` | the distributions whose ellipsoid and grown voxel meet the point's cell | missed distributions across edges and corners: 1 m voxels, sigma 0.2, Odaiba 0.074 -> 0.070 m outside the tunnel; it also allows the adaptive map and its smaller sigma ([Adaptive Gaussian map](#adaptive-gaussian-map)) |
| reweighting late measurements (retroactive particle filter) | `scan_delayed_fusion: reweight`, `DelayedFusion` | replay | needs particles that are copies of their ancestors, so every state updated with MCMC moves fell back to replay: with tempered SMC (the default) it never applied. On KITTI (importance updates) reweighted late scans were no more accurate than dropped ones: 0.138 / 0.138 / 0.135 m against 0.133 m dropped and 0.126-0.133 m replayed ([Delayed measurements](#delayed-measurements)) |

Kept although rarely needed: the k-d tree map (the exact reference of the distance field in the
tests), the NDT likelihood (10x less map memory), KLD sampling (global localization), the mean
estimate, augmented MCL and expansion resetting (not compared against each other yet).

## Autoware rosbag (real odometry)

A 6 min urban drive (Tokyo waterfront, up to 11 m/s) of a large vehicle running Autoware, evaluated
with [`autoware_evaluation`](../amcl_3d_core/tools/autoware_evaluation.cpp) on a dataset extracted
by [`extract_autoware_dataset.py`](../amcl_3d_core/tools/extract_autoware_dataset.py). The tool's
defaults follow the vehicle preset; the sections up to "Scan fit: the inlier ratio" were measured
with the clipping distance of 1.0 m that the preset had then (`max_distance=1.0` reproduces them),
and those up to "Adaptive Gaussian map" with the likelihood field (`likelihood=field`):

- scans: `/localization/util/downsample/pointcloud`, the input of Autoware's NDT (cropped,
  voxelized and randomly downsampled to 1500 points, ground included), all 3605 at 10 Hz. A bag
  without it (not one of Autoware's component interfaces) is evaluated on the concatenated clouds
  instead (`scans=dense`, the dense scans of the [mapping](mapping.md)).
- odometry: Autoware's `gyro_odometer` twist (wheel speed and a bias-corrected gyro) unless noted
- map: Autoware's divided point cloud map (tiles within 120 m of the route, 4.5 M points; an older
  version than the one the vehicle drove with)
- ground truth: `/localization/kinematic_state` (Autoware's EKF fusing its NDT and the odometry),
  interpolated at the scan stamps. Since it fuses NDT, NDT looks better against it than it is; all
  methods share stretches of 0.1-0.3 deg yaw and ~5 cm height offset where the reference and the
  map disagree.
- jitter: the RMS of the change of the error from one scan to the next, the noise of the published
  pose on top of its slowly varying bias
- initial guess 0.5 m / 1.7 deg off, 500 particles, tempered SMC with random walk moves,
  `cess_ratio` 0.15; 5 seeds (means, RMSE range in parentheses); timing on 4 threads of an
  Ryzen 9 5900X with 6 runs in parallel (a single run with the vehicle preset: 3.0 ms)

| configuration | RMSE [m] | p95 [m] | max [m] | jitter lon / lat [m] | yaw jitter [deg] | update [ms] |
|---|---|---|---|---|---|---|
| C++ motion noise, 100 effective points (the former node defaults) | 0.135 (0.133-0.136) | 0.251 | 0.590 | 0.117 / 0.099 | 0.129 | 15.9 |
| C++ motion noise, 10 effective points (`amcl_3d.param.yaml`) | 0.104 (0.103-0.106) | 0.200 | 0.417 | 0.073 / 0.064 | 0.090 | 8.8 |
| motion noise / 10, 100 effective points | 0.083 (0.078-0.085) | 0.155 | 0.372 | 0.034 / 0.031 | 0.092 | 10.9 |
| **motion noise / 10, 10 effective points (with `vehicle.param.yaml`)** | **0.065 (0.061-0.067)** | **0.119** | 0.216 | **0.013 / 0.012** | 0.038 | 5.7 |
| the same, 250 particles | 0.068 (0.067-0.071) | 0.127 | 0.233 | 0.014 / 0.012 | 0.039 | 4.0 |
| the same, odometry: wheel speed + IMU angular velocity | 0.068 (0.065-0.073) | 0.127 | 0.239 | 0.013 / 0.012 | 0.038 | 6.6 |
| the same, odometry: wheel speed + the vehicle's heading rate | 0.071 (0.066-0.073) | 0.130 | 0.262 | 0.013 / 0.012 | 0.040 | 8.0 |
| the same, initial guess 5 m / 11 deg off (initial stddev 3 m / 17 deg) | 0.065 (0.061-0.070) | 0.123 | 0.233 | 0.013 / 0.012 | 0.038 | 8.1 |
| C++ motion noise, 100 effective points, initial guess 5 m / 11 deg off | 0.135 (0.134-0.135) | 0.253 | 0.708 | 0.118 / 0.099 | 0.129 | 13.7 |
| Autoware's NDT | 0.058 | 0.111 | 0.207 | 0.034 / 0.026 | 0.033 | |

("motion noise / 10": twist model, linear 0.01 |v| + 0.01 m/s, angular 0.01 |w| + 0.005 rad/s per
sqrt(s), now `config/vehicle.param.yaml`; the C++ defaults and the generic `amcl_3d.param.yaml`
are ten times larger, angular bias 0.02, for odometry with a few % of error.)

- **Why the estimate jittered**: the C++ default noise is sized for KITTI's simulated odometry (2 %
  scale error, 0.1 m/s noise): at 10 m/s it spreads the particles by ~0.35 m per axis per scan,
  while this odometry is good to a few mm per scan (speed within 0.5 % of Autoware's speed scale
  estimate). The prior then carries no information, and each scan places the estimate where its
  200 randomly sampled points happen to fit best: the estimate jumped by ~0.1 m from scan to scan
  (more particles did not help: 2000 gave 0.135 m). With the noise matched to the odometry and a
  scan counting as 10 points, the estimate averages the scans over the odometry. Using all ~1500
  points also smooths it (0.064 m, jitter 0.016 m with noise / 10 and 100 points) but costs 34 ms.
- **Tighter is not better**: noise / 20 was worse than / 10 (0.086 against 0.067 m at 20 effective
  points, seed 1), the vehicle model's former defaults / 10 lagged behind lateral errors (0.3 m
  excursions), and an angular bias term of 0.002 rad/s made the estimate
  diverge (~100 m) with the vehicle's heading rate, which is biased by up to 0.009 rad/s here; 0.005
  absorbs it. The angular bias term trades yaw jitter for that robustness (0.002: 0.021 deg,
  0.005: 0.038 deg, 0.01: 0.059 deg) at the same position error.
- **Initialization**: a wrong but confident initial guess (5 m off with a 0.7 m stddev) recovered
  in 7 s with the C++ motion noise, whose diffusion searched the surroundings, and not within a
  minute with the matched noise. With an initial stddev covering the error, the matched noise
  converges on the first scan (last rows). Expansion resetting: see below.
- **Motion models**: the vehicle model with its noise matched likewise (speed 0.005 |v| + 0.01,
  yaw rate 0.005 |w| + 0.005, lateral and vertical 0.01 |v|, attitude 0.002 |v|) jitters least
  (0.008 / 0.011 m) but is less accurate: 0.072 m with the gyro_odometer twist, 0.084-0.087 m with
  the IMU or the heading rate.
- **Odometry errors** (added to the twist; noise / 10, 20 effective points, seed 1): a speed scale
  error of 0.4 % (this vehicle's) or a yaw rate bias up to 0.005 rad/s cost nothing; 2 % cost
  0.02 m and 5 % 0.13 m (longitudinal lag), a bias of 0.01 rad/s 0.02 m. Estimating them as states
  would pay off only with larger errors.
- Not helpful here: 1000-2000 particles, Gauss-Newton moves, `cess_ratio` 0.5.
- `autoware_evaluation` reports errors in all six axes; roll and pitch are in the next section.

### Checking the reference

The reference is Autoware's EKF, which fuses NDT and the odometry: where NDT is degenerate or
wrong, so is the reference, and `autoware_evaluation` reports that as the filter's error.
[`reference_check.py`](../amcl_3d_core/tools/reference_check.py) checks it every 5 s against
three independent sources, and flags where one disagrees:

- the scans, at the reference pose shifted forward, and shifted to the left and rolled together
  (the scans of a road trade the two off);
- the wheel odometry, against the distance the reference moved;
- the accelerometer's gravity (roll and pitch), while driving straight at a steady speed.

With `--trajectory`, the estimate's offsets are printed next to them: where they agree with the
sources, the reported error is the reference's. It takes ~6 s per check (scipy).

| drive | checks flagged | where |
|---|---|---|
| 2026-11-17 (streets) | 4 of 72 | 2 by the roll of the scans alone (~1 deg, estimate and reference agree) |
| Odaiba (prd_jt 2578 map) | 39 of 251 | the reference's jump at the start (0-15 s); 70-100 s (left -0.1 to -0.35 m); 215-255 s (gravity roll +0.5 to +1.4 deg); the tunnel (370-500 s, forward -1 to -3 m, the catch-up at the exit) |

On Odaiba the estimate agrees with the sources where the reference does not: left -0.28 m at
70 s, roll +1.3 deg at 220 s, forward -3 m at the tunnel exit. The scans constrain roll weakly
(+-2 deg changes their score by 1-3 %), so a flag from their roll alone is weak evidence.

### Roll and pitch

The ground truth (an EKF) lags the roll and pitch vibrations of the body on its suspension, so
[`attitude_reference.py`](../amcl_3d_core/tools/attitude_reference.py) builds a reference from the
slow part (periods above 3 s) of the ground truth and the fast part of the integrated IMU roll and
pitch rates. The body's fast motion (periods below 2 s) is 0.141 deg in roll and 0.069 deg in
pitch. Errors against the reference, bias removed, and their fast part (means of 3 seeds, which
differ by at most 0.005 deg):

| estimate | roll [deg] | roll, fast [deg] | pitch [deg] | pitch, fast [deg] | yaw jitter [deg] | RMSE [m] |
|---|---|---|---|---|---|---|
| Autoware's EKF (`kinematic_state`) | 0.127 | 0.108 | 0.063 | 0.051 | | |
| Autoware's NDT | 0.105 | 0.054 | 0.070 | 0.030 | 0.033 | |
| defaults (angular noise 0.01 \|w\| + 0.005) | 0.115 | 0.052 | 0.082 | 0.036 | 0.038 | 0.063 |
| angular noise bias 0.002 | 0.103 | 0.033 | 0.076 | 0.024 | 0.021 | 0.063 |
| angular noise bias 0.001 | 0.109 | 0.025 | 0.074 | 0.019 | 0.014 | 0.065 |

- The filter follows the vibrations through the gyro's roll and pitch rates in the prediction
  (the twist model integrates all three); the EKF misses most of them (fast error close to the
  motion itself). The less angular noise, the less each scan pulls roll and pitch away from the
  gyro, down to the gyro drift: with a bias of 0.0005 rad/s the roll drifted by 0.16 deg.
- The defaults keep 0.005 so that a vehicle's heading rate (the node's default input, without an
  IMU) does not diverge; with a 3-axis gyro 0.002 is better on every attitude measure, and the
  bias estimate below keeps it robust to a gyro bias.
- The vehicle model ignores the roll and pitch rates (0.115 deg fast roll error). Feeding it the
  gyro's rates (tried) followed the vibrations no better than the twist model and lost position
  accuracy (0.065-0.097 m), so it stays planar.
- The accelerometer is no help here: its longitudinal reading departs from the wheel speed's
  derivative by 0.13 m/s^2 RMS (0.15 s smoothing), a 0.8 deg gravity direction error, beyond the
  scans' 0.1 deg.

### Expansion resetting

`expansion_reset` spreads the particles when the per-point likelihood of the best particle falls
below `likelihood_threshold`. That likelihood depends on the scene more than on a failure: while
localized it spans 0.0015-0.2 (0.1 % / 1 % / 5 % / 50 % quantiles 0.0022 / 0.004 / 0.0074 /
0.044), so the former threshold 0.05 fired on 2289 of 3605 scans (0.162 m). A jump of the
estimate (`kidnap=<s> kidnap_offset=<m>`: re-initialized that far to the left, tightly) drops it to
0.0005-0.001, but a wrong initial guess stuck 2.6 m off (5 m off, 0.7 m stddev) gave
0.009-0.02, above many correct scans (truth: 0.09-0.18 at the same time). No absolute threshold
separates both. With 0.001 (now the default, still disabled):

| jump | without resetting: RMSE, recovery (< 0.3 m) | 0.001: RMSE, recovery, resets |
|---|---|---|
| none | 0.064 m | 0.064 m, 0 resets |
| 1.5 m at 100 / 250 s | 0.088 / 0.092 m, 1.6 s | the same, 0 resets |
| 3 m at 100 / 250 s | 0.197 / 0.284 m, 3.7 / 5.7 s | 0.201 / 0.197 m, 5.1 / 4.5 s, 1 reset |
| 6 m at 100 / 250 s | 0.555 / 0.652 m, 8.1 / 10.0 s | 0.309 / 0.332 m, 4.6 / 4.5 s, 9-11 resets |
| 6 m at 200 s | 1.790 m, 42.9 s | 0.623 m, 31.0 s, 13 resets |

The margin to correct scans is only 1.5x here, and other routes may see more unmapped points, so
it stays off by default; a failure detector that compares against what the scene allows (e.g. the
likelihood of the scan at the odometry-predicted pose over time) would be needed to go further.

### Angular velocity bias

`angular_velocity_bias` estimates the bias of the twist's angular velocity from the rotations the
scans apply (see `LocalizerParams::AngularVelocityBias`), by default about the yaw axis only. A
gyro bias added to the 3-axis IMU rates (`odometry=wheel_imu yaw_rate_bias=<b>`), angular noise
bias 0.002, seed 1:

| added yaw rate bias [rad/s] | RMSE without the estimate [m] | yaw only (default) [m] | all axes [m] | estimated yaw rate bias at the end [rad/s] |
|---|---|---|---|---|
| 0.005 | 0.072 | 0.068 | 0.070 | 0.0051 |
| 0.01 | 0.123 | 0.068 | 0.069 | 0.0101 |
| 0.02 | diverges (387) | 0.151 | 0.332 | 0.0200 |

(all axes with angular noise bias 0.005: 0.078 vs 0.068 m at 0.02 rad/s.) Without an added bias it
changes little (5 seeds: 0.061-0.066 m with all axes, 0.063-0.068 m yaw only, the same attitude
errors).

- **Roll and pitch are not estimated** (`max_bias: [0.0, 0.0, 0.02]`): about the body x axis the
  scans keep applying a correction that the estimate takes for a -0.0015 rad/s roll rate bias,
  but dead reckoning with it drifts faster than without it. Without scans for 60 s from 30 s
  (`gap=30 gap_duration=60`, 5 seeds), the attitude drifted by up to 6-10 deg instead of 3-5 deg,
  and 2 of the 5 runs never recovered when the scans came back:

  | estimate | RMSE [m] | horizontal error after 60 s without scans [m] |
  |---|---|---|
  | off | 0.172-0.181 | 1.13-1.25 |
  | yaw only (default) | 0.173-0.189 | 1.14-1.25 |
  | all axes | 0.289-0.305, diverged twice (67, 97) | 2.09-2.34 |

- **Time constant**: 20 s. With 60 or 200 s the estimate wanders less (the roll rate bias settles
  at -0.0007 instead of -0.0015 rad/s, as if it were not constant) but converges too slowly: with
  0.01 rad/s added and angular noise bias 0.001, 0.35 m at 60 s, divergence at 200 s. At 20 s
  and angular noise bias 0.001, the roll error against the reference grows from 0.109 to 0.141 deg
  (its fast part stays at 0.024 deg); at 0.002 from 0.102 to 0.107 deg.
- **Not a fix for a vehicle's heading rate**: its error against the gyro is not a bias but changes
  by ~0.01 rad/s within a minute (+0.003 at 120 s, -0.009 at 240-270 s, a 5 % scale error on
  top), so `odometry=wheel` still diverges at 0.002 (18 m instead of 109 m) and needs 0.005.

### Without odometry

`velocity_source` takes the twist of the prediction from the estimates instead (`linear` and / or
`angular: estimate`): the motion of the estimate over the last `window` seconds
(`VelocityEstimator`), a constant velocity model. `odometry=wheel_imu linear=estimate` is an IMU
alone, `linear=estimate angular=estimate` no motion sensor at all (seed 1; seeds 2 and 3 within
0.003 m):

| twist | motion noise | RMSE [m] | p95 [m] | max [m] | update [ms] |
|---|---|---|---|---|---|
| odometry (wheel speed and gyro) | vehicle preset | 0.065 | 0.121 | 0.196 | 3.1 |
| odometry (wheel speed and gyro) | default | 0.104 | 0.196 | 0.389 | 8.2 |
| IMU, linear velocity from the estimates | vehicle preset, linear bias 0.1 | 0.096 | 0.171 | 0.328 | 6.2 |
| IMU, linear velocity from the estimates | default | 0.113 | 0.206 | 0.385 | 8.4 |
| all from the estimates | default | 0.115 | 0.210 | 0.429 | 8.4 |
| all from the estimates | vehicle preset | diverged | | | |

- The default motion noise (sized for odometry with a few % of error) covers the constant velocity
  model: without any motion sensor the error is that of the default noise with the real odometry.
  The vehicle preset trusts the twist far too much for it: the filter diverged (also with a linear
  noise bias of 0.05).
- `window`: 0.1 s (one scan) takes the estimate's jitter for velocity (0.24 m without motion
  sensor, noise bias 0.1), 0.3 s is best (0.18 m), 0.5 s no better.
- The angular velocity bias estimate makes no difference (0.115 with it, 0.117 m without).
- Without scans, nothing corrects the velocity: 5 s without scans ended 9.7 m off (recovered when
  the scans came back).

### Output at the odometry rate

`publish_on_twist` publishes, at each twist, the estimate of the newest scan extrapolated with the
twists since (`Localizer::extrapolate`): the twist rate (100-200 Hz here) instead of the scan rate
(10 Hz). The evaluation reports it as "at twists", against the ground truth at the twist stamps
(defaults, seed 1):

| odometry | at scans RMSE [m] | at twists RMSE [m] | at twists max [m] |
|---|---|---|---|
| gyro_odometer (~100 Hz) | 0.065 | 0.065 | 0.201 |
| wheel_imu (IMU, ~200 Hz) | 0.066 | 0.067 | 0.200 |

Within 0.1 s the odometry barely drifts, so the extrapolation costs no accuracy. Between two scans
the outputs follow the odometry; each scan's correction shows as one step, the same as at the scans
(jitter 3-4 mm from one twist to the next, 12-13 mm from one scan to the next).

### Covariance consistency

The covariance output (of the particles, `PoseWithCovariance`) against the actual error, as the
normalized estimation error squared per degree of freedom (1: consistent, above: overconfident),
with the horizontal error inside the 95 % ellipse (95 % if consistent); from the evaluation's
`output` CSV, after 10 s, seed 1:

| configuration | horizontal NEES / dof (median) | inside 95 % | height | yaw |
|---|---|---|---|---|
| vehicle preset | 1.36 (0.60) | 89 % | 3.5 | 2.7 |
| vehicle preset, 200 particles | 1.84 (0.77) | 85 % | 3.3 | 2.8 |
| default motion noise | 0.33 (0.22) | 100 % | 0.58 | 1.35 |
| default, no odometry | 0.46 (0.28) | 99 % | 0.58 | 1.39 |

- With the vehicle preset the horizontal covariance is about right, slightly short in the tails.
  Height and yaw look 1.7-1.9 times overconfident in std dev, but the reference (Autoware's NDT
  and EKF) has errors of that size there itself (NDT jitter 11 mm, 0.03 deg); the numbers are an
  upper bound.
- The default motion noise makes the covariance conservative (std dev about 1.7 times the error):
  its spread is the motion noise's, not the error's.
- Without scans the spread grows with the prediction: 5 s at 10 m/s went from 0.1 to 0.4 m std
  dev (vehicle preset) for an error of 0.1-0.2 m.
- So downstream filters can take it as is with the vehicle preset; with the default noise it
  weighs the localization low. A lost filter, however, can be confident (0.3 m std dev, 5-60 m
  off after the GNSS heading failures below): the covariance is no failure detector (see
  `diagnostics`).

### External visual-inertial odometry

The bag also has 11 cameras (2880x1860, 10 Hz, mostly 120 deg) and the 200 Hz IMU. OpenVINS
(v2.7, GPL-3, as a separate process: only its twist enters, as odometry) was run offline on them
with the TF extrinsics and the drivers' (nominal) intrinsics, online calibration of the
intrinsics off:

| cameras | VIO forward speed error, mean [m/s] | amcl_3d RMSE [m] | 5 s without scans, end error at ~1 m/s / at 10 m/s [m] |
|---|---|---|---|
| (wheel odometry) | | 0.104 | 0.10 / 0.55 |
| (none: from the estimates) | | 0.115 | 0.84 / 1.86 |
| front 88 deg, mono | 2.39 | 0.194 | 0.31 / 7.47 |
| front 88 deg + 62 deg, stereo | 1.16 | 0.150 | 0.18 / 3.21 |
| front 120 deg, mono (equidistant) | 2.09 | 0.209 | 0.69 / 10.6 |
| front + left and right front 120 deg | 1.13-1.42 | 0.133-0.137 | 0.04-0.17 / 6.8-8.7 |

(default motion noise in amcl_3d)

- Up to ~3 m/s the VIO speed is within 0.1 m/s, and with the side cameras it bridged 5 s
  without scans better than the wheels (0.04 m). At ~10 m/s every configuration overestimated the
  speed by 10-30 %, which the scans must correct: worse than no motion sensor at all.
- Checked and not the cause: the two front cameras' focal length ratio (1.76 matched, 1.755 from
  the camera info), their synchronization, the IMU's lever arm (the data is rotated to base_link
  but measured 5.2 m ahead of it: ignoring that made OpenVINS diverge) and a 2.3 deg mounting
  pitch. Left: rolling shutter, which OpenVINS does not model, and 10 Hz at 10 m/s.
- For this car the wheel odometry is far better. VIO is for platforms without it, slow, with
  calibrated global shutter cameras at 20 Hz or more.
### Map changes and objects not in the map

Simulated on the same run (vehicle preset, seed 1): `map_drop=<fraction>` removes from the map the
structures (points more than 0.5 m above the cell's lowest) of that fraction of the 10 m cells, as
if they had been built after the map; `scan_clutter=<n>` adds n car-sized boxes of points (4.5 x
1.8 x 1.5 m, 5-30 m around) to every scan, as unmapped objects (without the occlusion they would
cause):

| change | RMSE [m] | p95 [m] | max [m] | per-point likelihood, median (1 %) |
|---|---|---|---|---|
| none | 0.065 | 0.121 | 0.196 | 0.044 (0.0039) |
| 10 % of the cells | 0.064 | 0.117 | 0.222 | 0.027 (0.0026) |
| 30 % | 0.071 | 0.120 | 0.205 | 0.0094 (0.0009) |
| 50 % | 0.075 | 0.135 | 0.232 | 0.0028 (0.0004) |
| 70 % | 0.094 | 0.166 | 0.371 | 0.0007 (0.0001) |
| 5 boxes per scan | 0.074 | 0.147 | 0.265 | 0.018 (0.0021) |
| 10 boxes | 0.087 | 0.154 | 0.266 | 0.013 (0.0017) |
| 20 boxes | 0.121 | 0.225 | 0.362 | 0.011 (0.0013) |
| 30 % + 10 boxes | 0.108 | 0.220 | 0.301 | 0.0050 (0.0006) |
| 50 % + 20 boxes | 0.146 | 0.291 | 0.624 | 0.0032 (0.0003) |

- The clipped likelihood field ignores points without a map counterpart: with 70 % of the
  structures gone the error grows by 3 cm. The ground and what remains keep the pose.
- Unmapped objects cost more: their points have map points nearby (the ground, other
  structures), so they pull. 20 cars around doubles the error, without losing the vehicle.
- The likelihood drops with the changes while the pose is still right, so a failure detector on
  it must sit well below: the former `diagnostics.min_scan_likelihood` 1e-4 (5 scans in a row)
  never fired here (at most 3 in a row at 70 %), but flagged 98-99 % of the scans of the lost GNSS
  heading runs below; 0.001 fired at 50 %. It also moves with the clipping distance (its floor is
  exp(-max_distance^2 / (2 sigma^2))): with 0.7 m the same scans score ten times higher. The
  diagnostics now use the inlier ratio (next section).

### Scan fit: the inlier ratio

`Localizer::lastScanInlierRatio()`: the fraction of the filtered points of the newest scan within
2.5 standard deviations of the map at the estimate (0.5 m with the likelihood field's sigma of
0.2 m; for NDT the Mahalanobis distance). Unlike the likelihood it does not depend on how far the
other points are, nor on the clipping distance.

Right against wrong poses on the Odaiba drive (scans every 2 s; the wrong ones are the estimates
of the failed initializations below, 1-25 m or one level off; `fit_eval`, a scratch tool):

| statistic | right poses: 1 % / 5 % / median | wrong: median | AUC right vs wrong |
|---|---|---|---|
| inlier ratio, 0.5 m | 0.03 / 0.44 / 0.73 | 0.15 | 0.975 |
| inlier ratio, 0.3 m | 0.01 / 0.33 / 0.60 | 0.08 | 0.974 |
| inlier ratio, 1.0 m | 0.06 / 0.53 / 0.81 | 0.26 | 0.974 |
| per-point likelihood (best particle) | 0.0000 / 0.0011 / 0.035 | 0.0000 | 0.975 |

The low 1 % of the right poses are the first 17 s, before the reference's EKF was initialized;
after them no right pose scored below 0.3. Synthetic offsets from the right poses (AUC of the
0.5 m ratio): 0.3 m lateral 0.70, 1 m 0.89, 2 m 0.95, 5 m 0.98, 2 deg of yaw 0.95, 10 deg 0.99,
1 m up 0.97, 7 m down 0.99.

Under map changes and objects (11-17 drive, scans within 0.5 m of the reference):

| change | inlier ratio: 0.1 % / 1 % / 5 % / median | scans below 0.2 |
|---|---|---|
| none | 0.50 / 0.52 / 0.56 / 0.71 | 0 |
| 30 % of the cells + 10 boxes | 0.29 / 0.32 / 0.36 / 0.48 | 0 |
| 50 % + 20 boxes | 0.22 / 0.26 / 0.30 / 0.40 | 1 (not in a row) |
| 70 % of the cells | 0.22 / 0.24 / 0.26 / 0.38 | 0 |
| Odaiba, none | 0.34 / 0.45 / 0.59 / 0.85 | 0 |

`diagnostics.min_inlier_ratio` 0.2 (5 scans in a row) therefore reports the failures above and
none of these. Inside a 3 m kidnapping the ratio fell from 0.76 to 0.38: below what the scene
allowed before, above any absolute threshold that the map changes allow. That is why the
relocalization below only suspects a failure on the ratio and decides on a search.

### Clipping distance and robust mixtures

`point_cloud_likelihood.likelihood_field.max_distance`, the vehicle preset, 11-17 drive, seeds 1-3
(the initial guess 5 m / 11 deg off with a 3 m / 17 deg spread for "far start"; 10 car-sized boxes
in every scan and 30 % of the cells' structures removed for "changes"):

| max_distance | RMSE [m] | height [m] | far start [m] | changes [m] | changes, height [m] |
|---|---|---|---|---|---|
| 0.5 m | 0.059-0.061 | 0.017 | 0.067-**0.55** | 0.080-0.117 | 0.14 |
| 0.6 m | 0.055-0.060 | 0.021 | 0.058-**0.29** | 0.079-0.119 | 0.19 |
| **0.7 m** (vehicle preset) | **0.053-0.059** | 0.030 | **0.059-0.063** | **0.078-0.094** | 0.22 |
| 0.8 m | 0.056-0.059 | 0.038 | 0.057-0.175 | 0.080-0.092 | 0.28 |
| 1.0 m (generic default) | 0.063-0.066 | 0.052 | 0.060-0.069 | 0.108-0.112 | 0.43 |

At Odaiba outside the tunnel 0.7 m gave 0.064 m (p95 0.127 m, height 0.048 m) against 0.077 m
(0.167, 0.087) with 1.0 m. Points of objects not in the map still have map points within a meter
(the ground, walls): a tighter clip stops their pull sooner. Below 0.7 m some starts from far did
not converge. The generic default stays 1.0 m, which KITTI was tuned with; a jump of 3 m and 0.1
rad was not recovered by the filter alone with any of them (the relocalization below does).

Smooth versions of the clipping did not help (seed 1): the hit + unknown mixture of Akai's
class-conditional model, log(exp(-d^2 / 2 sigma^2) + exp(-c^2 / 2 sigma^2)), of which clipping is the
maximum, gave 0.065 m like clipping at the same c = 1 m (0.085 against 0.087 m with 10 boxes, 0.109
against 0.121 with 20), and a clipping distance growing with the point's range (0.5 m near, 1 m
from 30 m on: unmapped objects are mostly near) 0.063 m (0.074, 0.096): both worse than 0.7 m
throughout.

### Tunnels: scans that leave a direction unconstrained

A second rosbag of the same vehicle (Odaiba, 21 min, 12437 scans) crosses a 1.6 km road tunnel
(352-494 s). `scanConstraints()` sums the point-to-plane information of the surfaces in
each scan (normals from 10 neighbors, no map); `weakestPositionDirection()` gives the least
constrained direction of the position and its eigenvalue over the largest one (the ratio):

| drive | scans | ratio: 1 % / 5 % / median | scans below 0.01 |
|---|---|---|---|
| 2026-11-17 (streets) | 3604 | 0.028 / 0.043 / 0.103 | 0 |
| Odaiba, outside the tunnel | 10770 | | 45, in 1-4 s stretches (elevated roads between walls) |
| Odaiba, in the tunnel | 1420 | median 0.0033 | 95 % |

In the tunnel the least constrained direction is the vehicle's x axis: walls, ceiling and road
all have normals across it. `diagnostics.min_scan_constraint_ratio` (0.01) reports it as "scan
degenerate", with the direction. The ratio costs ~2 ms for these 1500-point scans, so the node
computes it per diagnostics status, not per scan.

In the tunnel the reference cannot be used for the forward error. Autoware's EKF follows the wheel
odometry there (its NDT has the same degenerate scans), and the odometry reads 0.25 % long: the
reference ends 3.2 m ahead at the exit and comes back in 480-500 s, moving 3.3 m less than the
odometry. Instead, the reference for the forward position in the tunnel is the wheel odometry
between the reference at 345 s and at 510 s (both outside the tunnel), scaled to the distance
between them (0.9975). With a map that covers the tunnel (prd_jt 2578, version 2026-12-07), the
whole drive from 30 s, seed 1:

| 345-510 s (the tunnel) | forward error: RMSE / max | forward std dev |
|---|---|---|
| amcl_3d | 0.13 / 0.36 m | 0.16 (5-95 %: 0.08-0.23) m |
| Autoware's EKF (the reference elsewhere) | 1.8 / 3.5 m | |

The scans alone agree: placed at the reference pose shifted along the heading (10 scans
averaged), they fit the map best 2.9-3.2 m behind it at 485-495 s, on this map and on x2_dev 2432.
Against the reference, the forward RMSE of the whole drive is 0.66 m, which is mostly the tunnel.
An earlier version of this section reported that the forward error grows to 2.5 m inside the
tunnel with a 0.1 m std dev. That run started at 478 s, and the 2.5 m was the reference coming
back, not the filter.

#### Informative point selection (not adopted)

Choosing the 200 sampled points so that their point-to-plane information is as large as possible
(greedy D-optimal design on the normals of the filtered scan, as Jiao et al., ICRA 2021, among 32
random candidates per step) instead of at random was meant to keep the few points that constrain
the position along a tunnel. It did not (vehicle preset, seed 1):

| informative fraction of the points | 11-17 RMSE | height | Odaiba outside the tunnel | height | forward error at 480 s | update |
|---|---|---|---|---|---|---|
| 0 (random) | 0.058 m | 0.031 m | 0.064 m | 0.048 m | -3.49 m | 3.3-3.6 ms |
| 0.25 | 0.058 m | 0.048 m | | | | 6.9 ms |
| 0.5 | 0.061 m | 0.064 m | 0.068 m | 0.091 m | -3.53 m | 5.6-7.7 ms |
| 1 | 0.069 m | 0.086 m | | | | 8.0 ms |

The points of the largest information are far ones and edges, often of objects not in the map,
and they take the place of the ground points that held the height. In the tunnel the filter
already follows the odometry along the axis (above); what the scans can add there, the random
sample keeps as well.

### Absolute pose input (GNSS)

The vehicle's GNSS (`/sensing/gnss/pose_with_covariance`, 5 Hz, extracted as `gnss_*.csv`) fused
like a pose input of the node (`gnss=x,y gnss_covariance_scale=<k> gnss_reset=<n>`). Its receiver
had no RTK correction (SBAS or standalone): against the reference the horizontal error is 1.4-2 m
(median), up to 9 m, and varies slowly (correlation 0.5 after 10 s); the reported covariance is
1.7-6 m std dev. Its height is 36 m off the map (another vertical datum), and its orientation
carries a placeholder variance of 1 rad^2, so only x and y are used. Seed 1:

| scenario | scans only | GNSS, covariance x1 | GNSS, covariance x4 |
|---|---|---|---|
| normal: RMSE [m] | 0.065 | 0.061 | 0.064 |
| no scans for 60 s from 30 s (`gap=30 gap_duration=60`): RMSE [m] | 0.185 | 0.233 | 0.245 |
| no scans after 5 s (6 min, odometry and GNSS only): RMSE [m] | 34.5 (height 43) | 1.52 (height 16) | 1.76 (height 34) |
| 30 m jump at 100 / 200 / 250 s (`kidnap_offset=30`), reset after 5 fixes: recovery [s] | never | - / 25.5 / - | 4.2 / 42.2 / 2.4 |
| 6 m jump at 200 s, the same: recovery [s] | 43.3 | | 44.2 (no reset) |

- With scans the GNSS changes little: it is 20-100x less precise. Without them for a minute the
  odometry drifts ~1 m, less than the GNSS error, which then pulls the estimate around. Over
  minutes without scans it bounds the horizontal error; the height and attitude, which it does not
  observe, still drift.
- Sensor resetting (`pose_inputs.<name>.reset`, Mahalanobis distance 5) never fired in normal operation.
  It replaces a cloud that converged far from the fixes, which weighting cannot move (every
  particle gets the same small likelihood). It only sees what is beyond 5 reported std dev: at
  200 s the receiver reported a large covariance, so a 30 m failure took 25-42 s to trigger it,
  and a 6 m one never did. After the reset the scans refine the cloud drawn from the fix.

#### Dual antenna heading

The yaw of the same messages comes from the receiver's two antennas. Against the reference it is
good while standing (median 0.31 deg, none beyond 5 deg) and usually while driving (median 0.8
deg), but beyond 3 m/s 11 % of the headings are off by 5-90 deg, and the message reports a
placeholder variance (1 rad^2) for all of them. It is fused as a second pose input of the yaw only
(`gnss_heading=<std dev> gnss_heading_outlier=<distance>`; the node's `stddev_override` and
`outlier_distance`). Seed 1 unless noted:

| scenario | none | heading, Gaussian (0.02 rad) | heading, outlier floor at 3 (0.02 rad) | heading, floor (0.05 rad) |
|---|---|---|---|---|
| normal: RMSE [m] | 0.065 | 7.53 | 0.064 | |
| no scans for 60 s from 30 s, heading only: RMSE / error at the end [m], seeds 1-3 | 0.185 / 1.22, 0.186 / 1.24, 0.181 / 1.25 | | 0.173 / 0.52 | 0.215 / 0.76, 0.163 / 0.77, 0.211 / 0.72 |
| the same with the GNSS position (x1): RMSE [m], seeds 1-3 (position only: 0.233, 0.236, 0.240) | | | 3.34, 0.212, 5.02 | 0.209, 0.203, 0.337 |
| no scans after 5 s (6 min) with the GNSS position: RMSE [m] (position only: 1.52) | | 47.4 | 4.33 | 3.34 (0.1 rad: 1.84) |
| 10 deg yaw jump at 200 s: recovery [s] | 5.2 | 4.4 (RMSE 3.1 m) | 6.4 | |

- The outlier floor is what makes the heading usable: as a Gaussian, one outlier collapses the
  weights on the particles that happen to point its way.
- With scans the heading changes nothing (they determine the yaw to 0.2 deg), and they recover a
  10 deg yaw error by themselves within seconds.
- Without scans for a minute it cuts the error at the end of the gap from 1.2 m to 0.5-0.8 m,
  though not the RMSE over the run consistently. At its typical error (0.02 rad), however, the
  run with the GNSS position broke after the scans came back in 5 of 8 seeds (position only: 0 of
  8, no GNSS: 0 of 8): at the end of the gap the cloud was 5-10 m below with 0.7-1.6 m spread
  (position only: 3-5 m below with 2.1-2.5 m), out of reach of the scans. This is not the
  resampling depleting the spread (the ESS stayed near 75 % and the heading added 23 resamples in
  the minute): the heading's error is a bias that drifts slowly (median +0.5 to +0.8 deg over each
  30 s of the gap, -0.4 deg elsewhere), and five times a second it counts as new information.
  The filter becomes sure of a yaw that is off, and through the particles' chance correlations
  the pull reaches the pitch and the height, which nothing else observes then. With the reference
  yaw as the heading at the same 0.02 rad, 0 of 8 broke; with 2000 particles, 1 of 4; at 0.05
  rad, which covers the bias, 0 of 8. The std dev should therefore cover the bias, not the noise.
  Over 6 min without scans the height drift (unobserved) dominates and the heading does not help.

### Raw LiDAR scans and motion compensation

The scans above are Autoware's, deskewed and merged by its preprocessing. To evaluate amcl_3d on
what a LiDAR driver outputs, the Hesai packets of the bag's 8 LiDARs (4 Pandar128E4X, 4
PandarQT128, `/sensing/lidar/*/pandar_packets`) were decoded with nebula's `HesaiDriver` with the
vehicle's driver settings (cut angle, field of view, return mode, range) and per-unit calibration,
transformed into base_link with the bag's static transforms, and stored per sweep with each
point's time after the sweep start (`raw_lidar/<lidar>/<sweep start ns>.bin`: float32 x, y, z,
time [s]; 16000 random points per sweep). `scans=raw` merges, per Autoware scan stamp, the sweep
of each LiDAR that starts nearest to it (as Autoware concatenates them), drops the vehicle body
(`scan_filter.exclude_box`: its vehicle_info box with a 0.2 m margin, applied to the points as
fired, before deskewing) and fuses it with the point times (`deskew=1`) or as
if all points were seen at the stamp (`deskew=0`); ~110 000 points per scan before the voxel
grid. The points span -0.05 to +0.13 s around the stamp. Seeds 1-3:

| scans | RMSE [m] | longitudinal [m] | yaw [deg] | update [ms] (mean) |
|---|---|---|---|---|
| Autoware's (deskewed, 1500 points) | 0.065 / 0.063 / 0.066 | 0.047 | 0.181 | 3.1 |
| raw, not deskewed | 0.303 / 0.300 / 0.297 | 0.298 | 0.346 | 6.7 |
| raw, deskewed | 0.074 / 0.075 / 0.072 | 0.055 | 0.184 | 8.6 |

- Without motion compensation a scan is smeared along the direction of travel (up to 1.3 m at
  10 m/s over the 0.13 s span) and the estimate is off longitudinally by 0.3 m.
- Deskewing with the odometry removes it (4x less error) for ~2 ms per scan of 110 000 points.
  The remaining gap to Autoware's scans (0.074 vs 0.065 m) is not explained yet: its other
  preprocessing (outlier filters, downsampling) and the random 16 000 points kept per sweep here
  are candidates.

### Global localization: branch and bound search

`global_search_evaluation <dataset_dir> <map_dir> [key=value ...]`: every 20 s of the drive, one
scan (Autoware's NDT input) is searched with `BranchAndBoundSearch` in the map tiles within 150 m of
a guess, the reference moved by a horizontal Gaussian of 1 m per axis as a GNSS fix would be. The
region is 10 m around the guess, every yaw. A candidate is right within 2 m and 0.05 rad, which
the particle filter then refines. 1 m voxels, 6 levels, 16 threads. The rows change one setting
each from the one above:

| Odaiba | scans | best right | one of 5 right | no candidate | timeouts | time (median / max) |
|---|---|---|---|---|---|---|
| best first, min_score 0.5, yaw step auto (~0.007 rad), 2000 points, ±5 m | 42 | 64 % | 71 % | 26 % | 26 | 5.0 / 5.1 s |
| depth first | 42 | 83 % | 90 % | 7 % | 0 | 1.5 / 4.3 s |
| min_score 0.3 \* | 63 | 67 % | 76 % | 8 % | 16 | 2.8 / 11.7 s |
| yaw step 0.015 rad \* | 63 | 83 % | 92 % | 2 % | 4 | 1.4 / 7.4 s |
| ... roll and pitch not leveled \* | 63 | 76 % | 79 % | 6 % | 10 | 2.0 / 9.2 s |
| **±2 m, 1000 points** (the default) | 63 | **87 %** | **97 %** | 2 % | 0 | **0.33 / 0.93 s** |
| 11-17 drive, the default | 18 | 100 % | 100 % | 0 % | 0 | 0.50 / 0.89 s |

Every 30 s (42 scans) or 20 s (63). \* three runs at once with 8 threads each: slower, so more
timeouts than alone.

- Best first (the most promising node first, until 5 leaves) timed out on a quarter of the scans
  without any candidate: the bounds of the coarse levels are loose, so it reaches the leaves late.
  Depth first, the most promising child first (as Cartographer), finds good leaves early, which
  raise the bar that prunes the rest, and a timeout still returns what it found.
- The scores of the right poses were 0.4-0.9 (median 0.76): vehicles, vegetation and open areas
  lower them, so `min_score` 0.5 missed two scans that 0.3 finds.
- A coarser yaw step and fewer points speed it up more than they cost: the leaves are 1 m anyway.
- Roll and pitch matter: a scan leveled wrongly by a degree puts far points into other voxels.
  The rows above level it with the reference's attitude; the node has only the IMU. Its gravity
  (`GravityAttitude`, over the 3 s before the scan) was 1.7 degrees off the reference's attitude
  (median, 3.0 at the 95th percentile), as much as taking the scan as level (1.75): the map's
  vertical seems tilted against gravity by about that much, which no sensor on the vehicle can
  tell. Removing the vehicle's own acceleration (the change of the wheel speed and angular
  velocity x velocity) cut the 95th percentile from 4.9 to 3.0 degrees (braking, turns), not the
  median. Far points suffer most (1.7 degrees: 3 m at 100 m), so the search drops them
  (`max_range`), and the particles start with 0.03 rad of roll and pitch for the filter to fix:

  | Odaiba, every 20 s, ±3 m | best right | one of 5 right | time (median) |
  |---|---|---|---|
  | IMU, all points | 60 % | 65 % | 0.62 s |
  | IMU, within 40 m | 75 % | 87 % | 0.14 s |
  | IMU, within 60 m | 83 % | 91 % | 0.34 s |
  | **IMU, within 80 m** (the default) | **86 %** | **92 %** | 0.41 s |
  | level, within 60 m | 86 % | 87 % | 0.26 s |
  | reference attitude, within 40 m | 79 % | 92 % | 0.13 s |
  | 11-17 drive, IMU within 60 m (attitude 2.4 degrees off) | 100 % | 100 % | 0.77 s |
- The misses: the first scan of the drive (the reference's attitude is off before the EKF
  converged) and a scan in the tunnel, where the walls repeat along it: the best candidate was
  13 m off along the tunnel. There the correct one was among the 5 in 3 of 4 scans.
- Over 50 m around a guess 10 m off (32 scans), 66 % of the best candidates were right: the search
  timed out (9 s) in dense streets. Pruning a node as soon as its remaining points cannot reach
  the bar (`score()` stops early) raised it from 56 %.

#### In Autoware: initialization through pose_initializer

The Odaiba rosbag replayed through Autoware's map loader, pose_initializer (GNSS, the height
fitted to the map) and autoware_amcl_3d, initialized with `/localization/initialize` at 9 places,
6 of them at a standstill as on a real vehicle. The error of `/localization/kinematic_state`
against the recorded one right after the initialization, horizontal / vertical (and the horizontal
RMSE from 10 s on). One replay at a time on an idle machine: replays that overlapped another one
or ran beside CPU-heavy evaluations gave wrong numbers and are not used.

| place | old: particles from the GNSS guess | **search, relocalization (now)** |
|---|---|---|
| 5 s, stopped | 0.36 / 0.02 m (0.16) | **0.13 / 0.03 m** (0.15) |
| 135 s, stopped | 0.46 / 0.10 m (0.12) | **0.10 / 0.02 m** (0.07) |
| 760 s, stopped | 0.50 / 0.22 m (0.15) | **0.23 / 0.00 m** (0.02) |
| 900 s, GNSS 20 m off | 19 / 0.23 m (17) | 19 / 0.25 m, **relocalized: 0.02 m at 10 s** (0.02) |
| 920 s, stopped, GNSS 20 m off | 24 / 4.1 m (67, lost) | 4.6 / 0.12 m, **relocalized at ~20 s** (0.98) |
| 1030 s, stopped, two levels | 3.3 / **6.8 m** (3.3) | **0.07 / 0.02 m** (0.05) |
| 1100 s, stopped, two levels | 5.3 / **7.1 m** (lost) | **0.16 / 0.12 m** (0.04) |
| 280 s, 11 m/s | 0.52 / 0.99 m (0.07) | **0.03 / 0.09 m** (0.07) |
| 600 s, 3-11 m/s | 0.04 / 0.02 m (0.03) | 0.11 / 0.06 m (0.03) |

- Two levels: at 1030-1100 s the vehicle stood on a deck 7 m above the road under it.
  pose_initializer fitted the GNSS height to the lower surface, and a search ±3 m around it never
  saw the deck. ±10 m (`align.search.half_height`) costs 0.52 instead of 0.41 s (median) at the
  same success rate offline (Odaiba every 20 s, `half_height=10`), and with the guess 7 m too low
  (`guess_z=-7`) it found 86 % / 95 % as with the right height, against 2 % with ±3 m.
- GNSS 20 m off (its own std dev said 5-6 m; pose_initializer replaces the covariance): beyond the
  search region. The alignment then converges where the scan fits partly (30-36 % of the points
  near the map); the relocalization finds the right pose within the next 10-20 s. An alignment
  with fewer than `diagnostics.min_inlier_ratio` (0.2) of the points near the map fails instead,
  so that pose_initializer is asked again.
- While driving, the vehicle moves on while the map loads (1.5-3 s): the search region grows by
  the distance driven. The guess stays a prior of its own (5000 particles besides the 2000 around
  the candidates), so wrong candidates cannot take every particle away from it.
- An earlier version of this section blamed changes of the map for 920 and 1100 s and reported
  1030 s as 1.1 m off; that measured only the horizontal error, while the estimate was on the
  wrong level, and Autoware's NDT matched the map there throughout (NVTL 2.7-2.9).

#### In Autoware: the whole drive

The whole Odaiba rosbag (21 min) replayed the same way, initialized once at the start; horizontal
error of `kinematic_state` outside the tunnel (where the reference drifts):

| | RMSE | p95 | max | height RMSE | 680-1200 s RMSE (max) | output gaps > 40 ms |
|---|---|---|---|---|---|---|
| PR #57 (c0e2cb2), run 1 / 2 | 0.248 / 0.250 m | 0.52 / 0.43 m | 1.89 / 1.55 m | 0.09 m | 0.33 (1.9) m | 458 / 233 |
| now, clipping 1.0 m | 0.076 m | 0.16 m | 0.38 m | 0.09 m | 0.046 (0.12) m | 205 |
| **now, vehicle preset (0.7 m)** | **0.065 m** | **0.12 m** | **0.33 m** | **0.05 m** | **0.041 (0.12) m** | 82 |

PR #57's error was along the road, up to 1.5 m ahead of the reference whenever the vehicle drove
off from a stop (680-1200 s, slow streets with traffic lights), in both runs: the replay of late
twists at every IMU message, which once triggered kept the node behind (see "Late twists", fixed
since in #57 as well; this branch's runs above happened not to trigger it). Relocalization
searched 4 times and restarted none.

### Relocalization by search

`relocalization.*` (`SearchRelocalization`, after Akai, "Reliable Monte Carlo localization for
mobile robots", JFR 2023): when the inlier ratio stays below 0.5 for 5 scans, the newest scan is
searched within 20 m and ±45 degrees of the estimate, at most every 10 s; a candidate restarts the
particles (half of them, the other half around the estimate) only if it scores 0.1 more than the
estimate on the same scan, both on the search's grid (`BranchAndBoundSearch::score()`).
`autoware_evaluation ... relocalize=1` searches synchronously at the scan that triggered it; in
the node the search runs in the background (0.2-4 s) while the scans are fused. 11-17 drive,
vehicle preset, the estimate jumped (`kidnap`) to the left, recovery: the error below 0.3 m (and
1 degree):

| jump | nothing | expansion resetting (0.001) | **relocalization** |
|---|---|---|---|
| 3 m at 200 s | 35.4 s (0.74 m RMSE) | 34.9 s (0.55) | **0.6 s** (0.12) |
| 6 m at 200 s | 43.3 s (1.76) | 33.3 s (0.71) | **0.7 s** (0.21) |
| 6 m at 100 s | 7.3 s (0.51) | 3.9 s (0.33) | **0.6 s** (0.23) |
| 10 m at 300 s | 13.6 s (1.14) | 2.6 s (0.53) | **0.5 s** (0.38) |
| 15 m at 200 s | never (8.3) | 35.3 s (1.47) | **0.6 s** (0.51) |
| 3 m and 29 degrees at 200 s | 99.4 s (7.1) | 32.6 s (0.52) | **0.6 s** (0.12) |
| 3 m and 6 degrees at 120 s, clipping 0.7 m | never | | **0.5 s** (0.12) |

False restarts while localized: none.

| run | searches | restarts | RMSE without / with |
|---|---|---|---|
| 11-17, unchanged | 0 | 0 | 0.065 / 0.065 m |
| 11-17, 50 % of the cells' structures removed + 20 boxes per scan | 36 | 0 | 0.146 / 0.146 m |
| 11-17, 70 % removed | 36 | 0 | 0.094 / 0.094 m |
| Odaiba, 21 min with the tunnel | 4 | 0 | 0.666 / 0.666 m |

- The suspicion fires on scenes that fit poorly by nature, as here with the map changed; the
  comparison with the estimate's score keeps the estimate there. Earlier versions show why each
  part is needed:
  - with an absolute threshold of 0.3 a 6 m jump went unnoticed (the ratio was 0.38 there);
  - over every yaw within 20 m the search timed out (5 s) before reaching the right pose, and its
    best candidates scored below the estimate; ±45 degrees and the estimate's score + 0.1 as the
    bar from the start (the search prunes everything that cannot beat the estimate) found it in
    2-4 s, here with the CPU shared by other runs;
  - the estimate scored at its own position, off the search's 1 m grid, lost up to a third of
    its points to voxel borders against candidates on the grid (in the unit test's room): it is
    now scored at the best of the 8 grid translations around it.
- Expansion resetting's threshold is on the likelihood, whose floor moves with the clipping
  distance (0.0022 with 0.7 m): with the vehicle preset it never fires. Relocalization does not
  depend on it.

### Adaptive Gaussian map

NDT on a map whose distributions follow the surfaces (`point_cloud_likelihood.type: ndt`,
`GaussianVoxelMap::Params::min_resolution`): a voxel whose points are neither planar nor linear
(eigenvalue ratio above `max_flatness` 0.05) is split into octants, down to `min_resolution`, as
the adaptive Gaussian maps for LiDAR localization (e.g. "Memory-efficient mapping based on
geometry-aware adaptive Gaussian control", Sensors 2026) and VoxelMap. Roads and walls stay 2 m
distributions, curbs, wall bases and poles get small or thin ones. Since the distributions follow
the surfaces, `sigma` (the noise added to each) can be smaller. Two changes of the likelihood came
with it:

- Lookup: each distribution is listed in the cells (half the largest voxel, at least the
  smallest: 1 m here) that its ellipsoid of the clipping (5 standard deviations) and its voxel
  grown by the clipping distance (5 sigma) both meet, and a point is compared with every
  distribution of its cell. It replaces the 7 face-neighboring
  voxels (`search_neighbors`, removed), which missed distributions across edges and corners. The
  ellipsoid alone (exact within the clipping) scored the same at 492 MB and 5.8 ms on Odaiba (2 m
  to 0.5 m): the tails of large planes past their edges only cost time.
- Inlier ratio in meters (`Localizer::kInlierDistance` 0.5 m; for NDT sigma times the Mahalanobis
  distance, the distance to a plane): in standard deviations, sigma 0.1 halved the distance and
  right poses scored lower (5th percentile 0.44 instead of 0.58 at Odaiba); a 6 m jump then
  triggered 10 searches instead of 1. In meters: 0.63 (median 0.88), 1 search, recovered in 0.7 s.

Vehicle preset otherwise, 500 particles; Odaiba outside the tunnel (seeds 1-3 where a range is
given), CPU update with 4 threads on a shared machine (back-to-back runs compare, absolute values
vary by ~10 %):

| Odaiba | RMSE [m] | p95 [m] | lateral [m] | height [m] | map | build | update CPU / GPU [ms] |
|---|---|---|---|---|---|---|---|
| likelihood field (0.2 m) | 0.064-0.065 | 0.125-0.127 | 0.047-0.048 | 0.048 | 3220 MB | 50 s | 3.9 / 1.4 |
| NDT 1 m, sigma 0.2, 7 face neighbors (before) | 0.074 | 0.149 | | 0.094 | 358 MB | 10 s | |
| NDT 1 m, sigma 0.2 | 0.070 | 0.144 | 0.055 | 0.094 | 513 MB | 13 s | 5.8 |
| NDT 1 m, sigma 0.1 | 0.059 | 0.118 | 0.040 | 0.030 | 275 MB | 9 s | 4.4 |
| NDT 2 m, sigma 0.1 | 0.059 | 0.121-0.122 | 0.043 | 0.036-0.037 | **72 MB** | **4 s** | 4.2-4.4 |
| **NDT 2 m to 1 m, sigma 0.1 (preset)** | **0.058-0.060** | 0.117-0.125 | **0.040-0.042** | **0.031-0.032** | 253 MB | 6 s | **3.9-4.1** |
| NDT 2 m to 0.5 m, sigma 0.1 | 0.059-0.060 | 0.115-0.123 | 0.040-0.041 | 0.030-0.031 | 293 MB | 7 s | 4.7-5.2 / 1.5 |

The tunnel (an unconstrained direction, see below) stays as it was: 3.3-3.5 m behind at 480 s
with every likelihood.

| 11-17 (3 seeds) | RMSE [m] | height [m] | map | update [ms] | 10 cars per scan, 30 % of the map changed |
|---|---|---|---|---|---|
| likelihood field | 0.053-0.059 | 0.029-0.031 | 1244 MB | 3.6-3.7 | 0.078 (height 0.22) |
| NDT 1 m, sigma 0.2 | 0.065-0.067 | 0.055-0.056 | 138 MB | 4.7 | |
| NDT 2 m, sigma 0.1 | 0.054-0.056 | 0.015-0.016 | 30 MB | 3.9-4.0 | 0.072 (0.18) |
| **NDT 2 m to 1 m, sigma 0.1** | **0.052-0.054** | **0.015** | 101 MB | **3.5-3.7** | **0.064** (0.17) |
| NDT 2 m to 0.5 m, sigma 0.1 | 0.053-0.054 | 0.014-0.015 | 101 MB | 3.7-3.8 | 0.067 (0.17) |

- Most of the gain comes from the smaller sigma, which NDT allows and the likelihood field does
  not (sigma 0.1 with the field: 0.066 m on 11-17 against 0.057 m with 0.2): a distribution
  measures the distance to its surface, the field the distance to the nearest of the map's points,
  0.1-0.2 m apart. The split adds the height (0.036 -> 0.031 m at Odaiba against fixed 2 m voxels)
  and robustness to objects not in the map (0.072 -> 0.064 m); one level (2 m to 1 m) is enough.
- Larger roots, toward fewer and larger distributions (4 m or 8 m, split down to 1 m): the map
  shrinks (Odaiba 253 -> 88 / 43 MB), but mostly through the larger lookup cells (half the root)
  with more candidates each, and most distributions stay 1 m. Updates take longer (Odaiba 3.9 ->
  5.0 / 7.9 ms), and objects not in the map pull more (11-17 with cars and 30 % of the map changed
  0.064 -> 0.071 / 0.080 m; Odaiba height 0.031 -> 0.033 / 0.051 m). With the map loaded around
  the estimate (map tiles, Autoware) only a fraction of it is in memory anyway.
- The same 6 m jump at 200 s on 11-17 with relocalization: 1 search, recovered in 0.7 s, as with
  the field; 5 m off at the start: 0.99 m RMSE over the drive against 1.74 m with the field.
- On a CUDA GPU (`ndt.device: cuda`) the update takes as long as the field's: 1.3 ms on 11-17
  (500 particles), 3.8 against 3.5 ms with 2000 particles.
- Through Autoware's nodes (the full Odaiba rosbag played in real time into the map loader's
  differential loading, pose_initializer and `autoware_amcl_3d`, initialized from GNSS; outside
  the tunnel against the recorded EKF):

  | likelihood | RMSE | p95 | max | height | output gaps > 40 ms |
  |---|---|---|---|---|---|
  | likelihood field | 0.065 m | 0.129 m | 0.32 m | 0.049 m | 254 (max 80 ms) |
  | **adaptive NDT (preset)** | **0.061 m** | **0.123 m** | 0.33 m | **0.029 m** | **22** (max 90 ms) |

  The map around the estimate (150 m, rebuilt every 50 m) takes 17-28 MB with NDT; building it
  is light enough that the output rarely waits for the map swap.

### Dense scans and distribution-to-distribution matching

The scans above are Autoware's localization input: the concatenated cloud cropped to 100 m and
reduced to one centroid per 3 m voxel (~1500 points). To test whether denser scans or scans as
distributions do better, the concatenated cloud
(`/sensing/lidar/concatenated/pointcloud`, ~200 000 points) was rebuilt by playing the bag's
packets through Autoware's sensing pipeline (with the bag's vehicle calibration) and stored at
0.1 m (12 of 12 439 scans missing, predicted only). The tool changes for these runs were not kept.

D2D (as NDT-MCL, Saarinen et al., IROS 2013, with D2D-NDT, Stoyanov et al., IJRR 2012): the scan
is reduced to one distribution per voxel (at least 6 points), and each is scored against the map's
candidates with the two covariances added, the scan's rotated per particle
(m = d^T (Sigma_map + sigma^2 I + R C R^T)^-1 d). Vehicle preset, Odaiba outside the tunnel,
seeds 1 and 2, CPU with 4 threads:

| scans | RMSE [m] | p95 [m] | max [m] | height [m] | update [ms] |
|---|---|---|---|---|---|
| **Autoware's, points (P2D)** | **0.060 / 0.061** | 0.121 / 0.127 | 0.30 / 0.29 | **0.031** | **3.5-3.9** |
| dense, 3 m voxels as Autoware, points | 0.065 / 0.064 | 0.134 / 0.130 | 0.34 | 0.034 | 5.8-6.0 |
| dense, 3 m distributions (D2D) | 0.101 / 0.099 | 0.183 / 0.184 | 0.72 / 0.65 | 0.141 / 0.144 | 22-25 |

- The rebuilt cloud reduced as Autoware does scores as Autoware's scans: the rebuild is right.
- D2D is worse (1.6x the error, 4.5x the height error, 6x the time; not kept): a 3 m voxel of a
  scan holds the road with walls or curbs, not one Gaussian, and its mean lies between them.
  Smaller voxels (1-2 m) put most distributions on the road near the vehicle and leave the
  horizontal directions weakly constrained (first 2 minutes: 0.200 / 0.157 / 0.128 m at 1 / 2 /
  3 m against 0.118 m with Autoware's scans). The literature credits D2D with a wider basin of
  convergence rather than precision.
- Finer voxels with the same random 200 points did worse too (0.5 m: 0.161 m over the first 2
  minutes): most points are on the road near the vehicle. How the points spread over the scene
  matters more than how many there are.

### Against Autoware's localization

The Odaiba rosbag played in real time on one machine (Ryzen 9 5900X) through Autoware's own
localization (ndt_scan_matcher, gyro_odometer, ekf_localizer, stop_filter, twist2accel; pilot-auto)
and through `autoware_amcl_3d` (vehicle preset), with the same map (prd_jt 2578), the same inputs
(Autoware's downsampled scans, twist, IMU, GNSS) and the same map loader and pose_initializer:

| | Autoware | amcl_3d |
|---|---|---|
| tunnel, forward error (RMSE / max) | 0.65 / 1.61 m | **0.19 / 0.48 m** |
| CPU while driving (70-280 s), OpenMP default | 62 % of a core | 63 % |
| CPU while driving, `OMP_WAIT_POLICY=passive` | 61 % | **39 %** |
| scan matching per scan: mean / p99 / max | 9.2 / 34 / 74 ms (NDT, 4 threads) | 3.6-3.8 / - / 6-8 ms |

- The tunnel's reference is the one above (the odometry between 345 and 510 s); on it the bag's
  own EKF gives 1.89 / 3.60 m. Replayed on this map Autoware drifts less, but 3x more than amcl_3d.
- Outside the tunnel the reference is the bag's EKF, so Autoware replayed agrees with it by
  construction (0.043 m against 0.061 m for amcl_3d over the drive); it does not rank them.
- CPU: Autoware's sum is NDT 37 %, the EKF 13 %, gyro_odometer 5 %, stop_filter and twist2accel
  3 % each. With OpenMP's default waiting, idle threads of amcl_3d spin between the many short
  parallel loops (each scan's stages, the predictions): passive waiting saves 40 % of its CPU and
  changes no estimate (offline: the same results, the update 3.6 -> 3.8 ms, 220 -> 175 CPU
  seconds over the drive). The launch files set it. Autoware's NDT does not change with it.
- NDT's time on this machine matches the vehicle's (9.0 ms mean in the bag's `exe_time_ms`).
  Its iterations grow where the scans are degenerate (in the bag, the tunnel: 12.8 on average, up
  to 30); amcl_3d's cost depends on the particles and points only.

### Scan points: voxels and sampling

The scan filter's voxel grid makes the density uniform before `scan_sample_num` points are drawn
at random. On a car's concatenated cloud (`/sensing/lidar/concatenated/pointcloud`, the default
input of `autoware_amcl_3d`, rebuilt as above), Odaiba outside the tunnel, seeds 1 and 2:

| scan points | RMSE [m] | p95 [m] | height [m] | update [ms] |
|---|---|---|---|---|
| 0.5 m voxels (centroids), 200 at random (generic default) | 0.076 / 0.076 | 0.165 | 0.070 / 0.076 | 9.3 |
| **3 m voxels (centroids), 200 at random (vehicle preset)** | **0.065 / 0.064** | **0.130-0.134** | **0.034** | 6 |
| 3 m voxels, the first point of each (pickup) | 0.070 / 0.070 | 0.146-0.147 | 0.050 | |
| 0.5 m voxels, 200 spread evenly (below) | 0.081 / 0.082 | 0.167 | 0.043 | 12 |
| Autoware's scans (3 m centroids), 200 at random | 0.060 / 0.061 | 0.121-0.127 | 0.031 | 3.9 |

- With 0.5 m voxels a third of the sampled points are within 10 m or on the road (the median
  range 35 m against 50 m with 3 m voxels). 3 m voxels are Autoware's own reduction for NDT;
  on Autoware's already reduced scans they change nothing (Odaiba 0.060 / 0.060 m, 11-17
  0.057 / 0.055 against 0.054 / 0.055 m). `autoware_evaluation`'s default follows the preset
  since; the tables above were run with 0.5 m, which on these scans gives the same.
- A centroid averages the points of its voxel, so it is less noisy than one point of them: the
  pickup filter (one point per voxel, as Autoware's `pickup_based_voxel_grid_downsample_filter`)
  is less accurate here, mostly in height.
- Spread evenly (cells of the largest size that leaves `scan_sample_num` occupied, one random
  point of each): uniform in space is uniform in volume, so most points end up far (median range
  62-75 m, two thirds beyond 50 m), where a small angle error moves them most and the scans are
  sparse. Worse on every input (Autoware's scans 0.070 m, 11-17 0.066-0.067 m against 0.054-0.055
  m); not kept.

## KITTI 07: map representations and particle counts

KITTI odometry sequence 07 (695 m, urban), evaluated with
[`kitti_evaluation`](../amcl_3d_core/tools/kitti_evaluation.cpp) (no ROS needed):

- map: even frames registered with the ground truth poses (0.2 m voxels)
- localized: odd frames (5 Hz, 540 frames after a 10 frame warm-up), initial guess off by
  0.5 m / 1.7 deg
- odometry: KITTI has none, so the twist is derived from the ground truth with a 2 % scale error,
  a 0.005 rad/s yaw rate bias and white noise; dead reckoning with it drifts 30-36 m (RMSE)
- defaults otherwise: 500 particles, 200 scan points, `scan_max_effective_points: 10`,
  systematic resampling

| configuration | translation RMSE [m] | yaw RMSE [deg] | max [m] | update mean / p95 [ms] |
|---|---|---|---|---|
| `kdtree` | 0.095-0.107 | 0.12 | 0.46 | 23.1 / 26.4 |
| `distance_field` 0.2 m (default) | 0.092-0.105 | 0.12 | 0.41 | **1.8 / 2.1** |
| `distance_field` 0.1 m | 0.100-0.104 | 0.11-0.13 | 0.46 | 2.4 / 2.9 |
| `distance_field` 0.2 m + NDT | 0.079-0.090 | 0.10 | 0.45 | 36.9 / 63.6 |
| `distance_field` 0.2 m + KLD (~100 particles) | 0.145-0.152 | 0.17 | 0.54 | 1.3 / 1.6 |
| `distance_field` 0.2 m, 10000 particles | 0.068-0.071 | 0.09-0.10 | 0.19 | 15.4 / 17.5 |
| `distance_field` 0.2 m, CUDA | 0.096-0.103 | 0.12 | 0.41 | 1.1 / 1.2 |
| `distance_field` 0.2 m, CUDA, 10000 particles | **0.068-0.070** | **0.09-0.10** | 0.18 | 1.9 / 2.1 |
| `distance_field` 0.2 m, CUDA, 50000 particles | 0.067-0.069 | 0.09 | 0.18 | 5.3 / 5.5 |

Ranges over 3 seeds (over 12 seeds the untempered default spread over 0.153-0.174 m, so
differences below ~0.01 m are noise); timing with `thread_num: 4` on an i9-14900K (the default 500 particles
take 4.1 / 5.0 ms on one thread, 1.5 / 1.8 ms on 8). The results do not depend on the thread
count. No frame was lost (error > 1 m). The distance field takes 4 s to
build and 227 MB (1.2 GB at 0.1 m) for this route.

More particles pay off up to about 10000 (0.07 m, 2 ms per update on the GPU backend, RTX 5080);
50000 no longer improve. With 50000 particles the likelihood takes under 1 ms; prediction runs in
parallel on `thread_num` threads, and the rest is resampling and the estimate on one thread.

Using every hardware thread (`thread_num: 0`, 32 threads) was slower than 4-16 threads
(6.2 ms): idle OpenMP threads spin on the cores the rest of the update runs on. Setting
`OMP_WAIT_POLICY=passive` avoids that.

## Centimeter-level accuracy

The options of `kitti_accurate.yaml` (removed with the GICP refinement), added one at a time to the
defaults of that time (500 particles, default motion noise), 3 seeds:

| configuration | translation RMSE [m] | mean [m] | p95 [m] | max [m] | frames > 5 cm | update mean / p95 [ms] |
|---|---|---|---|---|---|---|
| defaults | 0.092-0.105 | 0.080-0.089 | 0.16-0.19 | 0.28-0.41 | 73-78 % | 1.9 / 2.7 |
| + 5 annealing layers (removed) | 0.061-0.062 | 0.053 | 0.11 | 0.16-0.20 | 45-46 % | 5.6 / 6.3 |
| + `sigma` 0.1 m, 500 scan points | 0.043-0.045 | 0.036-0.038 | 0.08-0.09 | 0.18 | 20-24 % | 11.6 / 13.0 |
| + GICP refinement (`max_correction` 0.1 m) | 0.038-0.040 | 0.030-0.031 | 0.07-0.08 | 0.18-0.22 | 11-13 % | 14.1 / 16.1 |
| the same, `device=cuda` | **0.037-0.039** | **0.029-0.031** | **0.07** | 0.16-0.21 | 11-14 % | **4.3 / 5.8** |
| the same without annealing (removed) | 0.129-0.132 | | 0.25 | 0.40-0.52 | | |

- **Annealing** (removed, see [Removed options](#removed-options); `SensorParams::annealing_layer_num`, Deutscher et al., 2000): the default motion
  noise spreads the particles by ~0.5 m per 0.2 s at 10 m/s, 8 times the error of the simulated
  odometry, so few particles land where the scan fits. Each layer weights the cloud by the
  likelihood raised to the largest exponent that keeps half of the particles effective, resamples
  and moves the particles by a Gaussian with a quarter of the cloud's covariance. Each part
  matters (5 layers, `sigma` 0.1, 500 points): without the moves 0.15 m, with the exponent fixed to
  1 0.093 m, moves as wide as the cloud 0.20 m. Annealing reaches what matching the motion noise to
  the odometry does by hand (0.042-0.046 m), without knowing the odometry error.
- **Timing**: on the GPU, the 6 likelihood evaluations of an annealed update take 0.03 ms each
  (1.75 ms each on 4 CPU threads); the rest of the 4.3 ms is GICP (2.4 ms), scan filtering (~1 ms)
  and the filter itself (0.6 ms).
- **GICP refinement** (`GicpScanMatcher`): plane-to-plane GICP against the map points with their
  neighborhood covariances, with a Cauchy kernel. Registered from the ground truth offset by
  0.3 m and 1.7 deg, it lands within 2 cm (median); a GICP on 1 m voxel distributions stayed 5-10 cm
  off and PCL's NDT ~0.25 m,
  and NDT refinement instead of GICP (`NdtScanMatcher`, removed) gives 0.041-0.042 m. Refinements farther than
  `max_correction` from the particle estimate are rejected: without annealing the estimate is too
  far off for most of them (last row). It registers 1000 points of the scan
  (`GicpScanMatcher::Params::max_point_num`; their covariances still come from the whole scan),
  linearized about the sensor rather than the map origin, in ~8 iterations: 2.4 ms. All ~7500
  points of the filtered scan gave 0.035 m in 14 ms.
- **The reference itself**: registering every localized scan to the map from its ground truth pose
  (PCL GICP) moves it by 0.023 m RMSE (p95 0.039 m), and by 0.1-0.2 m around t = 110 s, where the
  drive closes its loop and the map holds both passes. Of the frames above 5 cm with the full
  configuration, about half lie where the ground truth disagrees with the map by more than 3 cm;
  on the others, 4-6 % of the frames exceed 5 cm.

The node used `scan_annealing_layers: 5` until tempered SMC replaced it (next sections); annealing
was then removed.

`kitti_accurate.yaml` then held the tempered SMC defaults plus GICP refinement: 0.043 m RMSE
(p95 0.083 m, seed 1). With tempered SMC, `sigma` 0.1 m and 500 points give the same 0.043 m
(p95 0.070 m) but a much sharper likelihood that takes more stages, so they were dropped from the
preset. The annealed configuration above stays 3-5 mm better at this one metric; its covariance
is not consistent (see below). (Timing of these runs is not reported: they ran on a loaded
machine.)

## Tempered SMC

Benchmark: [`kitti_benchmark.py`](../amcl_3d_core/tools/kitti_benchmark.py) with
[`benchmark.yaml`](../amcl_3d_core/tools/config/benchmark.yaml), KITTI 07, 03, 04, 06, 10 and 01
(highway) x 3 seeds, 500 particles, defaults otherwise. Means over the 18 runs of each scenario:

| scenario | method | RMSE [m] | max [m] | NEES (3) | 95 % coverage | likelihood evaluations | CPU / CUDA [ms] |
|---|---|---|---|---|---|---|---|
| nominal | importance | 0.160 | 0.73 | diverges | 0.92 | 1 | 1.9 / 1.1 |
| | annealing (5 layers, removed) | 0.081 | 0.28 | 0.44 | 1.00 | 6 | 5.6 / 1.8 |
| | **tempered SMC** | **0.071** | 0.34 | **2.79** | **0.95** | 8.4 | 7.1 / 2.3 |
| | tempered SMC, `scan_max_effective_points: 10` | 0.108 | 0.36 | 0.50 | 1.00 | 5.0 | |
| | tempered SMC, `max_stages: 5` | 0.089 | 0.38 | 59 | 0.75 | 6 | |
| 3 m / 8.6 deg off | annealing (removed) | 0.081 | 0.30 | 0.45 | 1.00 | 6 | |
| | tempered SMC | 0.073 | 0.40 | 3.64 | 0.95 | 8.4 | |
| kidnapped (frame 151, 5 m) | importance | 30.7 (4 / 18 wrong mode) | | | | | |
| | annealing (removed) | 0.146 | 2.10 | | | | |
| | tempered SMC | 0.117 | 1.73 | | | | |

Translation RMSE per sequence (nominal):

| method | 07 | 03 | 04 | 06 | 10 | 01 |
|---|---|---|---|---|---|---|
| importance | 0.100 | 0.107 | 0.146 | 0.144 | 0.100 | 0.362 |
| annealing (removed) | 0.062 | 0.078 | 0.075 | 0.077 | 0.055 | 0.139 |
| tempered SMC | **0.050** | **0.067** | **0.070** | **0.065** | **0.052** | **0.123** |

(timing: KITTI 07 alone, 4 threads; the benchmark ran 14 in parallel.)

- **What annealing gets wrong**: it applies the likelihood once per layer on top of the update and
  moves the particles by a Gaussian that keeps no distribution. On a Gaussian prior and
  observation whose posterior is known, its variance is 20-25 % too small on every axis; tempered
  SMC matches it within 15 % (`test_tempered_smc.cpp`). On KITTI both are *under*confident (NEES
  0.4-0.5) because `scan_max_effective_points: 10` softens the likelihood that much, which a
  single update needs to avoid collapsing (importance with 100 on KITTI 07: 16 % coverage, 0.144
  instead of 0.092 m).
- **Tempered SMC** (`TemperedSmcUpdate`) multiplies the weights by L^(tau db) per stage, the
  increments db chosen by bisection to keep the conditional ESS (Zhou et al., 2016) at N/2, until
  b = 1, so the likelihood is applied exactly once and needs no softening: with
  `scan_max_effective_points: 100` the covariance is consistent and the error 12 % lower than
  annealing, on every sequence. After each stage the particles are resampled if the ESS is below
  half and moved by a random walk Metropolis step invariant for p(x | ancestor, odometry)
  L(x)^(tau b) (resample-move). The predicted distribution is a mixture over the previous
  particles; on the extended space (ancestor, pose) the motion prior of a particle is the density
  of its own prediction, which `TransitionPrior` linearizes: the noise-free prediction of the
  ancestor (anchor) and the covariance of the motion model noise propagated through every step
  (exact to first order for one twist per scan, checked against Monte Carlo predictions).
- **Proposals**: per cluster of particles (`ParticleClustering`), the weighted covariance before
  resampling with clamped eigenvalues (1 rad counted as 5 m), scaled by 2.38 / sqrt(6) and adapted
  to a 0.3 acceptance rate (measured 0.29-0.31).
- **Budget**: `max_stages` caps the cost; capped at annealing's 6 evaluations, the forced last
  stage degenerates (NEES 59). A lower conditional ESS target does better at that budget (next
  section).
- **Delayed scans**: moves break the genealogy that reweighting a late measurement relied on, so
  states updated with moves made late measurements replay instead (reweighting was then removed).

## Gradient-based moves and the default

Langevin moves propose delta = h/2 M g + sqrt(h) M^(1/2) z in the frame of each particle (g the
gradient of the log target, motion prior included) and accept with the Metropolis-Hastings ratio
of the reverse proposal. Three preconditioners M were evaluated: isotropic (MALA), the cluster
covariance (preconditioned MALA) and the local Gauss-Newton curvature; only the last one is kept
(`GaussNewtonMove`, `kernel: gauss_newton`). The gradients come from the nearest map points the likelihood field
already finds (`PointCloudMap::nearestPoint()`; exact within their Voronoi cells, checked by
finite differences), on the CPU and on the GPU (17 sufficient statistics per particle reduced in
the kernel), with the Gauss-Newton curvature for the preconditioner. The derivatives of accepted
proposals are kept, so a step costs one evaluation like the random walk. Same benchmark as above:

| method | conditional ESS | nominal RMSE [m] | 3 m off | kidnapped | NEES | evaluations | KITTI 07 CPU / CUDA [ms] |
|---|---|---|---|---|---|---|---|
| annealing (former default, removed) | - | 0.081 | 0.081 | 0.146 | 0.44 | 6 | 5.7 / 1.8 |
| random walk | 0.5 | **0.071** | **0.073** | 0.117 | 2.79 | 8.4 | 7.1 / 2.3 |
| **random walk (default)** | 0.15 | 0.075 | 0.075 | **0.104** | 3.38 | **5.3** | **4.8 / 1.8** |
| MALA (removed) | 0.3 | 0.224 | 0.232 | 0.386 | diverges | 5.8 | |
| preconditioned MALA (cluster covariance, removed) | 0.3 | 0.072 | 0.075 | 0.124 | 3.00 | 6.6 | 8.3 / - |
| Gauss-Newton | 0.3 | **0.071** | **0.071** | 0.173 | 3.03 | 6.6 | |
| Gauss-Newton | 0.15 | 0.072 | 0.073 | 0.257 | 2.98 | 5.2 | 6.8 / 2.3 |

- At the cost of annealing or less, tempered SMC with random walk moves and a conditional ESS
  of 0.15 (fewer, larger stages) is more accurate in every scenario and its covariance is
  consistent: it is the node default now (`scan_tempered_smc`; `scan_max_effective_points` was
  100 then, 10 since the [Autoware rosbag](#autoware-rosbag-real-odometry) evaluation).
- Gauss-Newton moves are the most accurate near the truth (acceptance 0.47-0.52) but recover
  worse from a wrong pose: the local curvature pulls a particle into the nearest basin, which is
  what a far-off particle should leave. It stays as the option for accuracy near the truth.
- Preconditioned MALA is in between, dominated by the random walk (cheaper, recovers better) and
  Gauss-Newton (more accurate), and isotropic MALA does not mix in 6 DoF (position and rotation
  scales differ; acceptance 0.14): both were removed.
- The kernels keep the analytic posterior of the Gaussian test (`GaussNewtonMovesTargetThePosterior`).

## Tempering

The points of a scan are not independent (they see the same surfaces, with the same map and
calibration errors), but the likelihood multiplies them as if they were. `scan_max_effective_points`
lets a scan count as at most that many points (the log-likelihood is scaled by
min(1, limit / points)); the per-point likelihood used by recovery is not scaled. Default
configuration, 6 seeds:

| `scan_max_effective_points` | translation RMSE mean (range) [m] | yaw RMSE mean [deg] | max [m] |
|---|---|---|---|
| 0 (no limit, 200 points) | 0.165 (0.157-0.169) | 0.20 | 0.53 |
| 50 | 0.136 (0.132-0.140) | 0.17 | 0.46 |
| 25 | 0.120 (0.113-0.122) | 0.15 | 0.47 |
| **10** (default) | **0.102 (0.092-0.108)** | **0.12** | 0.41 |
| 5 | 0.101 (0.097-0.106) | 0.12 | 0.34 |
| 2 | 0.123 (0.119-0.126) | 0.12 | 0.41 |

The gain holds for every configuration tried (3 seeds): CUDA with 10000 particles 0.088 ->
0.069 m, the vehicle model 0.133 -> 0.10 m, NDT 0.18 -> 0.11 m. It also decouples the sharpness
from `scan_sample_num` (1000 points without a limit: 0.165 m). Initialized 1.5 m and 6 deg off, the
filter converges as fast as without the limit (2-9 frames). The price is slower convergence on
repeated identical scans: from a static scan, global localization in the synthetic test needs
~100 updates instead of 40 (but no seed locks onto the mirrored pose any more).

## Delayed measurements

`late_every=3 late_by=2` delivers every third scan after the next two (0.4 s late):

| | updates replayed | update mean / p95 / max [ms] | final state |
|---|---|---|---|
| in time order | 0 | 1.8 / 2.1 / 2.4 | - |
| every third scan late | 364 | 2.4 / 3.7 / 5.3 | identical |
| CUDA, 10000 particles, every third scan late | 364 | 2.6 / 3.7 / 4.4 | identical |

The estimates published while a scan is missing cannot use it, so the error of the published
poses is higher; once it arrives, the history is the one of time-ordered arrival, bit for bit.

Replaying versus reweighting late scans (`late_fusion=replay|reweight`; reweighting is removed), against dropping them
(`max_delay=0`); translation RMSE of the published estimates, mean (range) over seeds 1-6:

| every third scan late by | dropped | replayed | reweighted |
|---|---|---|---|
| 0.4 s (`late_by=2`) | 0.133 (0.128-0.140) | 0.126 (0.122-0.128) | 0.138 (0.127-0.149) |
| 1.4 s (`late_by=5`) | 0.133 (0.128-0.140) | 0.131 (0.124-0.135) | 0.138 (0.129-0.146) |
| 2.8 s (`late_by=10`, `max_delay=4`) | 0.133 (0.128-0.140) | 0.133 (0.123-0.138) | 0.135 (0.124-0.145) |

(0.102 in time order.) Update time per delivered scan, mean / p95 / max [ms], seed 1:

| every third scan late by | replayed | reweighted |
|---|---|---|
| 0.4 s | 2.4 / 3.6 / 4.4 | 2.1 / 2.6 / 3.0 |
| 2.8 s | 4.6 / 10.8 / 14.0 | 2.1 / 2.7 / 3.9 |

Reweighting keeps the cost of a late scan at one update whatever its delay, but on KITTI it was
no more accurate than dropping the scan, presumably because the newer scans already carry its
information. The exact replay is therefore the default. Reweighting pays off for a slow sensor
whose information the others lack, behind a fast one: in the tests, an absolute pose sensor 1.5 s
late behind 10 Hz updates, reweighted, is nearly as accurate as in time order (0.15 vs 0.14 m over
ten seeds, 0.22 m without the sensor), with no replay.

### Late twists

Replayed through Autoware (autoware_amcl_3d, the Odaiba rosbag, 21 min), the estimate ran up to
1.5-2 m ahead of the reference whenever the vehicle drove off from a stop, from a few minutes on
(0.25 m RMSE outside the tunnel, two runs). Offline, with the same inputs in order, the same core
gave 0.046 m. The cause was the replay of late twists: the node pairs each IMU message (200 Hz)
with the vehicle velocity into a twist, and a twist older than the newest scan replayed the scans
after it at once. Once the IMU messages queued behind a scan update for a moment, every one of them
was late, every one replayed a scan (~5 ms), and the IMU callback took 960 ms of every second: the
queue never emptied, about 40 % of the IMU messages were dropped, and the velocity paired with an IMU
message was up to 0.5 s away from it, ahead while accelerating.

Late twists are now replayed once, at the next measurement (`Localizer::applyLateTwists()` to do
it earlier), whatever their number: one replay per scan at most. Afterwards the state is the same
as before, bit for bit (the tests compare it with time-ordered arrival). The same replay:

| replay through Autoware, outside the tunnel | RMSE | max | 680-1200 s RMSE |
|---|---|---|---|
| replay at every late twist | 0.250 m | 1.55 m | 0.338 m |
| replay once per measurement | 0.078 m | 0.36 m | 0.045 m |

## Scan likelihoods

Same protocol and defaults (500 particles), 3 seeds:

| `point_cloud_likelihood.type` | translation RMSE [m] | yaw RMSE [deg] | max [m] | update mean / p95 [ms] | map memory |
|---|---|---|---|---|---|
| `likelihood_field` (distance field 0.2 m, default) | **0.092-0.105** | **0.12** | 0.41 | **1.8 / 2.1** | 227 MB |
| `ndt` (1 m, 7 voxels, default then) | 0.111-0.114 | 0.13-0.14 | 0.34 | 2.7 / 3.0 | **20 MB** |
| `ndt` (1 m, `search_neighbors: false`) | 0.141-0.156 | 0.17-0.18 | 0.60 | 2.0 / 2.2 | 15 MB |
| `gicp` (1 m, 7 voxels, 10 neighbors; removed) | 0.114-0.118 | 0.12-0.13 | 0.33 | 4.0 / 4.5 | 20 MB |

Measured with the 7 face-neighboring voxels as candidates (removed since, see [Adaptive Gaussian
map](#adaptive-gaussian-map); not re-measured on KITTI). NDT trades ~10 % of accuracy for a 10x
smaller map, whose size depends on the mapped surface
rather than on the volume around it. Other NDT settings were less accurate before tempering:
0.5 m voxels 0.183, 2 m 0.193, `sigma` 0.1 0.188 and 0.3 0.185 vs 0.177 (seed 1). Scoring with
the face-neighboring voxels widens the basin beyond one voxel and removes the jumps at voxel
boundaries; precomputing the candidate voxels of each cell keeps it at one hash lookup per point.

The GICP likelihood (removed) did not improve on NDT here (measured before tempering; with it both are within 0.01 m).
Adding the scan covariance (from the 10 nearest points of the
0.5 m filtered scan) widens each pair of distributions and blurs the score; Segal-style
plane-ized covariances, 0.5 m voxels and `sigma` 0.05-0.1 all stayed at 0.185-0.199 (seed 1),
and with zero scan covariances it reduces to NDT exactly (0.177). It may pay off with denser
scans or finer maps, which this benchmark does not cover.

```bash
./kitti_evaluation <kitti>/dataset 07 likelihood=ndt
```

## Motion models

Same protocol, but with odometry like a car provides it (forward speed and yaw rate only,
`odometry=wheel`) and the base frame at the rear axle center (`base_x=0.86 base_pitch=0.0143`,
estimated from the ground truth as the point with the least lateral velocity and the direction of
travel), 3 seeds:

| `motion_model.type` | translation RMSE [m] | yaw RMSE [deg] | max [m] |
|---|---|---|---|
| `twist` | 0.102-0.111 | 0.12-0.13 | 0.41 |
| `vehicle` | **0.093-0.110** | **0.09-0.10** | 0.46 |
| `vehicle`, base frame not aligned (`base_pitch=0`) | 0.092-0.110 | 0.09-0.10 | 0.40 |

Before tempering the vehicle model also had 25 % lower translation error (0.115-0.122 vs
0.158-0.176 m); with it, the gain is in yaw (25 %).

The velodyne of KITTI is pitched by 0.84 deg against the direction of travel. A vehicle model
without vertical slip noise moved the particles along that tilted axis, sank by 0.1 m/s and
diverged; `vertical_noise_scale` makes it robust to such a misalignment (last row). During the
5 s stop of the sequence both models are equally accurate. Freezing the particles while stopped
was tried and dropped: it gave no gain on KITTI, but a car initialized while parked then stayed
at the error of its best initial particle (the first scan collapses the cloud), so the noise keeps
a floor of `min_noise_speed`.

```bash
./kitti_evaluation <kitti>/dataset 07 motion=vehicle odometry=wheel base_x=0.86 base_pitch=0.0143
```

Caveats: map and localized scans come from the same drive (not a test of robustness to map
changes), the KITTI ground truth itself has errors in the order of 0.1 m, and scans are not
deskewed. Reproduce:

```bash
# sequence 07 from https://www.cvlibs.net/datasets/kitti/eval_odometry.php (velodyne, calib, poses)
./kitti_evaluation <kitti>/dataset 07 map=distance_field resolution=0.2 seed=1 output=trajectory.csv
```

`likelihood_benchmark` measures the likelihood evaluation alone (synthetic 40 m map):

| particles x points | `kdtree` 1 / 4 threads [ms] | `distance_field` 0.1 m 1 / 4 threads [ms] | CUDA [ms] |
|---|---|---|---|
| 500 x 100 | 77 / 22 | 2.4 / 0.6 | 0.05 |
| 2000 x 300 | 971 / 256 | 23 / 6.4 | 0.09 |
| 10000 x 300 | 4709 / 1290 | 120 / 29 | 0.23 |
| 10000 x 2000 | - | - / 196 | 0.72 |

CUDA includes the upload of poses and points and the download of the sums. The GPU computes in
single precision; sums agree with the CPU to rounding except for rare points on voxel boundaries
(see `test_cuda_distance_field_map.cpp`).
