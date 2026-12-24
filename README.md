# amcl_3d

3D Monte Carlo localization (particle filter) of a vehicle in a point cloud map with a LiDAR, for ROS 2.

## Packages

| package | description |
|---|---|
| [`amcl_3d_core`](amcl_3d_core) | ROS independent C++17 library (Eigen, PCL). Particle filter, motion / measurement models, resamplers. |
| [`amcl_3d_mapping`](amcl_3d_mapping) | ROS independent offline map building on `amcl_3d_core` (Eigen): LiDAR odometry, a pose graph with GNSS, gravity and loop closure, a map of many drives kept up to date as drives are added ([docs/mapping.md](docs/mapping.md)). |
| [`amcl_3d_mapping_gui`](amcl_3d_mapping_gui) | A desktop tool (Godot 4) for the mapping: adds drives, optimizes, freezes and shows the map; runs `amcl_3d_mapping`'s tools. `ros2 run amcl_3d_mapping_gui mapping_gui` |
| [`amcl_3d`](amcl_3d) | ROS 2 node (`rclcpp_components`) wrapping the library. |
| [`autoware_amcl_3d`](autoware_amcl_3d) | Autoware's localization with amcl_3d (Autoware's interfaces; depends on Autoware). |

## Build

Built and tested with ROS 2 Humble and Jazzy (see [CI](.github/workflows/ci.yml)).

```bash
cd <ros2_ws>/src
git clone https://github.com/yukkysaito/amcl_3d.git
cd ..
rosdep install --from-paths src/amcl_3d/amcl_3d_core src/amcl_3d/amcl_3d_mapping src/amcl_3d/amcl_3d --ignore-src -y
colcon build --packages-skip autoware_amcl_3d --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select amcl_3d_core amcl_3d_mapping amcl_3d && colcon test-result --verbose
```

`autoware_amcl_3d` needs Autoware: see [its README](autoware_amcl_3d/README.md).

The libraries can also be built without ROS:

```bash
cmake -S amcl_3d_core -B build && cmake --build build && ./build/test_amcl_3d_core
# the mapping library, with the core next to it
cmake -S amcl_3d_mapping -B build_mapping && cmake --build build_mapping && ./build_mapping/test_amcl_3d_mapping
```

### CUDA (optional)

With the CUDA toolkit (tested with 12.8), the likelihood of the distance field can run on the GPU:

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DAMCL3D_USE_CUDA=ON
```

then set `point_cloud_likelihood.likelihood_field.map.device: cuda` (or `ndt.device: cuda`).
`CMAKE_CUDA_ARCHITECTURES` defaults to the GPU of the build machine
(`native`); set it explicitly (e.g. `"86;89"`) when building elsewhere. Without CUDA, the node
reports the `cuda` device as an error at startup.

## Run

```bash
ros2 launch amcl_3d amcl_3d.launch.py rviz:=true \
  input_map:=/map_points input_points:=/points input_odom:=/odom
```

Then set the initial pose with "2D Pose Estimate" in RViz.

In Autoware, [`autoware_amcl_3d`](autoware_amcl_3d/README.md) replaces the localization.

### Topics

| topic | type | |
|---|---|---|
| `~/input/map` | `sensor_msgs/PointCloud2` (transient local) | map points (or set `map_pcd_file`, or `map_tiles.directory` for a map in PCD tiles loaded around the estimate) |
| `~/input/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | (re)initializes the particles |
| `~/input/odom` | `nav_msgs/Odometry` | twist in the base frame, used for prediction (unless `velocity_source` takes neither part from it) |
| `~/input/imu` | `sensor_msgs/Imu` | angular velocity, if `velocity_source.angular: imu` |
| `~/input/points` (`point_cloud_topics`) | `sensor_msgs/PointCloud2` | LiDAR scans, any frame with a TF to the base frame; several LiDARs as several topics, each fused at its own stamps |
| `pose_inputs.<name>.topic` | `geometry_msgs/PoseWithCovarianceStamped` | absolute poses of the base frame (e.g. GNSS), one per pose input |
| `~/output/pose` | `geometry_msgs/PoseStamped` | estimate in the global frame, at each measurement (or each twist, see `publish_on_twist`) |
| `~/output/pose_with_covariance` | `geometry_msgs/PoseWithCovarianceStamped` | estimate with the covariance of the particles |
| `~/debug/particles` | `geometry_msgs/PoseArray` | at each measurement |
| `tf` (out) | | `map` -> `odom`, with the pose |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | health: ERROR when not initialized or the scans stop fitting the map, WARN when scans stop, the position is uncertain or the scans leave a direction unconstrained (e.g. a tunnel), with the values behind it (`diagnostics.*`) |

The launch file remaps the inputs (`input_*` arguments).

Service `~/global_localization` (`std_srvs/Trigger`) localizes without a pose: by default it
searches the newest scan in the whole map (branch and bound, below) in the background and starts a
particle cluster around each candidate; `global_localization.method: uniform` spreads particles
over the map instead (use `resampling.type: kld` with it).

Parameters are documented in [`amcl_3d/config/amcl_3d.param.yaml`](amcl_3d/config/amcl_3d.param.yaml).
Its motion noise covers odometry with a few % of error. A car with accurate wheel and gyro odometry
needs about 10 times less: load the preset
[`amcl_3d/config/vehicle.param.yaml`](amcl_3d/config/vehicle.param.yaml) after it with the
`extra_param_file` launch argument.

## Features

- **Asynchronous, delayed sensors**: measurements and odometry are fused in the order of their
  stamps whatever their arrival order; one that arrives up to `max_measurement_delay` late is
  inserted at its time and the newer measurements are replayed, with the same result as if it had
  arrived in time (see Design)
- **Several LiDARs** (`point_cloud_topics`): no merging node needed; each scan is fused at its
  own stamp, tempered and watched for recovery on its own, against the shared map
- **Prediction**: odometry twists (optionally with IMU angular velocity) are buffered and integrated
  on SE(3) up to each measurement stamp. Without odometry (or without a gyro), `velocity_source`
  takes the linear and / or angular velocity from the estimates (a constant velocity model): 0.096 m
  with an IMU alone and 0.115 m with no motion sensor on the Autoware rosbag, against 0.065 m with
  the odometry ([evaluation](docs/evaluation.md#without-odometry)); white velocity noise independent of the odometry rate,
  with
  - `twist`: generic 6-DoF motion with isotropic noise, or
  - `vehicle`: car-like motion (forward speed and yaw rate, base frame at the rear axle) with
    anisotropic noise growing with the speed; 25 % lower yaw error than `twist` on KITTI with
    wheel-like odometry ([evaluation](docs/evaluation.md#motion-models))

  The bias of the angular velocity (e.g. a gyro's) is estimated from the rotations the scans
  apply and subtracted (`angular_velocity_bias`): a 0.01 rad/s gyro bias no longer costs accuracy
  ([evaluation](docs/evaluation.md#angular-velocity-bias))
- **Correction** by a scan likelihood (`point_cloud_likelihood.type`), robust to points not in
  the map by clipping:
  - `likelihood_field` (default): distance from each point to the nearest map point, on
    - `distance_field` (default): precomputed sparse field of nearest map points, ~12x faster
      updates than `kdtree` with the same accuracy on KITTI, or
    - `kdtree`: exact nearest neighbor search
  - `ndt`: Mahalanobis distance to the normal distributions of the map points in voxels, a 10x
    smaller map than the distance field. Adaptive (`min_resolution`): voxels that are not one
    surface are split into octants, so that the distributions follow planes, edges and poles;
    with it and a tighter `sigma` (the vehicle preset) it is as accurate as the likelihood field
    horizontally (slightly better) with 35-50 % less height error on the Autoware rosbags, at the
    same update time, with a 13x smaller map built 8x faster
    ([evaluation](docs/evaluation.md#adaptive-gaussian-map)). Each point is
    compared with the distributions around it, so the voxel boundaries do not show in the score,
    on the CPU or a CUDA GPU
  - tempered: a scan counts as at most `scan_max_effective_points` independent points, since
    its points are strongly correlated
  - particles are evaluated in parallel on `thread_num` CPU threads (OpenMP), or on a CUDA
    GPU (`device: cuda`), which affords 10-100x more particles
- **Absolute pose inputs** (`pose_inputs`): GNSS, motion capture, another localizer, a compass,
  ..., each a sensor of its own using some of the pose components (e.g. x and y of a GNSS fix, the
  yaw of a dual antenna GNSS) with their covariance (or a fixed std dev for drivers that report
  placeholders) and an optional outlier floor; keeps the horizontal error at 1.5 m instead of 34 m
  over 6 min without scans on the Autoware rosbag
  ([evaluation](docs/evaluation.md#absolute-pose-input-gnss))
- **Other sensors** plug in as a `MeasurementModel` fused by `Localizer::update()` (see Design)
- **Scan preprocessing**: motion compensation (deskewing) from a per-point time field
  (`scan_deskew`; raw scans of the Autoware rosbag: 0.30 -> 0.074 m RMSE,
  [evaluation](docs/evaluation.md#raw-lidar-scans-and-motion-compensation)), range / height crop,
  vehicle body box (`scan_filter.exclude_box`), voxel grid, random subsampling
- **Resampling**: systematic or KLD sampling, triggered by the effective sample size
- **Recovery**: relocalization by search (`relocalization`, after Akai, JFR 2023, on by default):
  when few points of the scans are near the map at the estimate (the inlier ratio), the scan is
  searched around the estimate in the background, and a pose that fits clearly better restarts
  the particles; from 3-15 m and 30 degree jumps it recovered within 0.6 s of the search instead
  of 35 s to never, without a single false restart while localized, also with half of the map's
  structures gone ([evaluation](docs/evaluation.md#relocalization-by-search)). Also augmented MCL,
  expansion resetting (statistics per sensor), sensor resetting (particles drawn from a pose input
  that disagrees with all of them), global localization
- **Reliability**: the inlier ratio of each scan (`Localizer::lastScanInlierRatio()`, the points
  within 2.5 sigma of the map at the estimate) separates right from wrong poses (AUC 0.975 on
  failed initializations of the Autoware rosbag) independently of the likelihood's clipping; the
  diagnostics report a lost estimate on it
  ([evaluation](docs/evaluation.md#scan-fit-the-inlier-ratio))
- **Global localization by branch and bound** (`global_localization.search`, `BranchAndBoundSearch`):
  the poses (x, y, z, yaw; roll and pitch from the IMU's gravity or the estimate) where the most
  scan points fall into occupied map voxels, exhaustive over a 1 m grid and 0.015 rad of yaw but
  pruned by bounds on voxels of doubling size (as Cartographer and 3D-BBS), depth first with a
  timeout; a particle cluster starts around each of the best distinct candidates. On the Autoware
  rosbags within 10 m of a guess: the best candidate right in 87-100 % of the scans, one of the 5 in
  97-100 %, in 0.3-0.5 s ([evaluation](docs/evaluation.md#global-localization-branch-and-bound-search))
- **Tempered SMC** (default): each scan enters in adaptive stages with MCMC moves in between
  (`scan_tempered_smc`; random walk or Gauss-Newton moves), which gather the cloud where the scan
  fits rather than where the motion model scattered it, while keeping the posterior: the particle
  covariance matches the error (NEES ~3)
- **Estimate**: mean and covariance (quaternion averaging) of the most likely cluster of particles
  (`estimate.type`), so that a multimodal cloud, e.g. during global localization, yields a pose on
  its strongest mode rather than between the modes; plus `map` -> `odom`
- **Output at the odometry rate** (`publish_on_twist`): at each twist, the estimate of the newest
  measurement extrapolated with the twists since, stamped in order; as accurate as the estimate at
  the scans on the Autoware rosbag (0.065-0.067 m at 100-200 Hz,
  [evaluation](docs/evaluation.md#output-at-the-odometry-rate))

## Design

```
Localizer                      time handling, resampling policy, recovery
 ├─ ParticleFilter             initialize / predict / update / resample / estimate
 │   └─ ParticleSet            structure of arrays + log weights (vectorization / GPU friendly)
 ├─ MotionModel                TwistMotionModel, VehicleMotionModel
 ├─ MeasurementModel           one measurement of any sensor, fused by Localizer::update()
 │   ├─ PoseMeasurementModel   absolute pose (external scan matching, GNSS)
 │   └─ PointCloudMeasurementModel
 │       └─ PointCloudLikelihood   sensor model of scans
 │           ├─ LikelihoodField    on PointCloudMap: KdTreeMap, DistanceFieldMap,
 │           │                     CudaDistanceFieldMap (batched over particles x points)
 │           └─ NdtLikelihood      on GaussianVoxelMap
 ├─ MeasurementUpdate          per sensor: ImportanceUpdate, TemperedSmcUpdate
 │   └─ MoveKernel             MCMC moves of tempered SMC: RandomWalkMetropolis,
 │                             GaussNewtonMove (log-likelihood gradients and Gauss-Newton
 │                             curvature from LikelihoodField on CPU and CUDA, PoseMeasurementModel)
 ├─ Resampler                  SystematicResampler, KldResampler
 └─ ScanFilter
PoseSampler                    GaussianPoseSampler, GroundPoseSampler, MixturePoseSampler
BranchAndBoundSearch           global localization of a scan on a MultiResolutionVoxelMap
SearchRelocalization           when to search around the estimate, and what to restart from
createMotionModel()            builds the MotionModel selected by MotionModelParams
createPointCloudLikelihood()   builds the likelihood and its map selected by
                               PointCloudLikelihoodParams (type, map type, device)
```

The extension points are interfaces with a factory where a parameter selects the implementation:

- **A new sensor** (camera landmarks, GNSS, UWB, ...) implements `MeasurementModel`: one instance
  holds one measurement and returns the log-likelihood of each particle. `Localizer::update()`
  fuses it with the prediction, resampling and recovery shared by all sensors; the localizer
  needs no change. Long-lived state (a landmark map, camera intrinsics and extrinsics) belongs to a
  sensor model shared by the measurement instances, as `PointCloudLikelihood` is for scans.
- **A new scan likelihood** implements `PointCloudLikelihood`, which owns the map representation
  it needs (distance field, voxel Gaussians, ...), and is added to `createPointCloudLikelihood()`.
  The localizer hands it the whole filtered scan with the sampled points
  (`createMeasurementModel()`), so that per-scan features (e.g. local covariances) are computed
  once per scan.
- **A new map backend** for the likelihood field implements `PointCloudMap` and is added to
  `createPointCloudMap()`; a new motion model implements `MotionModel` and is added to
  `createMotionModel()`.

Per sensor, `SensorParams` sets how many independent observations one update may count as
(tempering) and whether the sensor drives recovery. Augmented MCL and expansion resetting keep
their statistics per recovery sensor: likelihoods of different sensors are not comparable.

**Time.** Sensors are asynchronous and some are slow (a GNSS, a heavy detector), so the localizer
keeps the inputs of the last `max_measurement_delay` seconds, each measurement with the filter
state after it (particles, random generator, recovery statistics):

```
base state ─ m1 ─ m2 ─ m3 ─ m4          m2' arrives late (stamp between m2 and m3):
                                         restore the state after m2, insert m2',
base state ─ m1 ─ m2 ─ m2' ─ m3 ─ m4     replay m3 and m4 (prediction and correction)
```

A late twist replays the measurements after its stamp in the same way, once at the next
measurement for all the twists that arrived late since: an IMU at 200 Hz whose twists arrive
after a scan would otherwise replay it 200 times a second (see
[evaluation](docs/evaluation.md#late-twists)). Because the random
generator is part of the restored state and scans are sampled from a generator seeded by their
stamp, the result is bit for bit the one of time-ordered arrival (tested on synthetic data and on
the whole KITTI sequence). Inputs older than the history are rejected. The cost is one particle set
of memory per measurement within the delay and, for a late measurement, one update per newer
measurement. A fixed-lag queue was rejected: it would delay every output by the slowest sensor.

Replaying costs delay x update rate updates, e.g. 30 scan updates for a sensor 3 s late. A
retroactive particle filter (reweighting the descendants of the particles at the measurement time)
was evaluated and removed: it cannot follow particles moved by MCMC, so with tempered SMC it always
fell back to replay ([evaluation](docs/evaluation.md#removed-options)).

All measurement models follow one convention: the log-likelihood of an observation is <= 0 and 0
when it is perfectly explained, so that `exp(log-likelihood / observation count)` is a likelihood
per observation in (0, 1] comparable across sensors, which augmented MCL and expansion resetting
use.

Source layout of `amcl_3d_core` (headers under `include/amcl_3d_core/`, sources under `src/`):

| directory | contents |
|---|---|
| `.` | `Localizer`, `ParticleFilter`, `ParticleSet`, `ScanFilter`, value types, math, random |
| `map/` | `PointCloudMap` and its implementations, `map_factory`; `src/map/cuda/` holds the CUDA code (also NDT's) |
| `measurement_model/`, `point_cloud_likelihood/`, `motion_model/`, `resampler/`, `pose_sampler/` | one interface and its implementations each |
| `tools/` | KITTI and Autoware rosbag evaluations (`kitti_dataset`, `autoware_dataset`, `statistics`) and the likelihood benchmark |

## Evaluation

On a real vehicle with Autoware (a 6 min urban drive, real wheel and gyro odometry, Autoware's
1500-point NDT input scans and its point cloud map; the bag's EKF output as ground truth), the
node's configuration with the vehicle preset:

| | horizontal RMSE [m] | p95 [m] | scan-to-scan jitter lon / lat [m], yaw [deg] | update [ms] |
|---|---|---|---|---|
| vehicle preset (adaptive NDT), 3 seeds | 0.052-0.054 | 0.093-0.104 | 0.012 / 0.011, 0.036 | 3.6 |
| ... with the likelihood field (clipping 0.7 m), 3 seeds | 0.053-0.059 | 0.097-0.106 | 0.010 / 0.009, 0.030 | 3.6 |
| ... with the likelihood field, clipping 1.0 m (the preset before), 5 seeds | 0.065 | 0.119 | 0.013 / 0.012, 0.038 | 3.0 |
| motion noise for simulated odometry (the generic defaults), 100 effective points | 0.135 | 0.251 | 0.117 / 0.099, 0.129 | 11.0 |
| Autoware's NDT, against the same reference (which fuses it) | 0.058 | 0.111 | 0.034 / 0.026, 0.033 | |

The motion noise matches the odometry, and a scan counts as at most 10 independent points: each
scan then corrects the estimate without dragging it around with the noise of its sampled points
([evaluation](docs/evaluation.md#autoware-rosbag-real-odometry)). Roll and pitch follow the body's
vibrations through the gyro: against a gyro-based reference their fast error is 0.052 / 0.036 deg
(0.033 / 0.024 deg with `angular_noise_bias: 0.002` and an IMU), where Autoware's EKF misses
them (0.108 / 0.051 deg; [roll and pitch](docs/evaluation.md#roll-and-pitch)).

KITTI odometry sequences 07, 03, 04, 06, 10 and 01 (highway), 3 seeds each, 500 particles,
tempered SMC with random walk moves, 100 effective points and the C++ default motion noise
(matched to the simulated odometry): the map from even frames registered with the ground truth,
odd frames localized with odometry derived from the ground truth with a 2 % scale error, a yaw
rate bias and noise. Means over the 18 runs:

| scenario | translation RMSE [m] | NEES (x, y, yaw; 3 if consistent) | likelihood evaluations / scan | KITTI 07 update CPU / CUDA [ms] |
|---|---|---|---|---|
| initial guess 0.5 m / 1.7 deg off | 0.075 | 3.38 | 5.3 | 4.8 / 1.8 |
| initial guess 3 m / 8.6 deg off | 0.075 | | | |
| kidnapped (5 m, expansion resetting) | 0.104 | | | |

[docs/evaluation.md](docs/evaluation.md) holds every measurement behind the defaults: the
Autoware rosbag, map representations, particle counts, tempering, tempered SMC against the
annealed particle filter, move kernels, delayed measurements, scan likelihoods, motion models, and
the options removed because they lost. Reproduce with
[`kitti_benchmark.py`](amcl_3d_core/tools/kitti_benchmark.py) and
[`benchmark.yaml`](amcl_3d_core/tools/config/benchmark.yaml), and for a rosbag with
[`extract_autoware_dataset.py`](amcl_3d_core/tools/extract_autoware_dataset.py) and
`autoware_evaluation` (roll and pitch against a gyro-based reference with
[`attitude_reference.py`](amcl_3d_core/tools/attitude_reference.py); where the rosbag's reference
itself disagrees with the map, the odometry or gravity with
[`reference_check.py`](amcl_3d_core/tools/reference_check.py)):

```bash
# sequences from https://www.cvlibs.net/datasets/kitti/eval_odometry.php (velodyne, calib, poses)
./kitti_evaluation <kitti>/dataset 07 update=tsmc effective=100 cess=0.15 seed=1
# an Autoware rosbag (mcap; needs ROS 2 and the Autoware messages) and its divided map
extract_autoware_dataset.py <rosbag_dir> <dataset_dir>
./autoware_evaluation <dataset_dir> <map_dir> seed=1 output=trajectory.csv
attitude_reference.py <dataset_dir> trajectory.csv
reference_check.py <dataset_dir> <map_dir> --trajectory trajectory.csv
```

## Mapping

Offline map building, in the `amcl_3d_mapping` package (in progress): LiDAR odometry aided by the
wheel speed and IMU, submaps on disk and an Autoware divided point cloud map (`autoware_mapping`), a
pose graph of the submaps with GNSS, gravity and loop closure (`autoware_map_optimization`;
`kitti_mapping` runs the whole pipeline on KITTI), the removal of moving objects from a new map
(`moving=true`), a map of many drives kept up to date as drives are added, each aligned to the
others by loops across them and optimized with the part of the map around it
(`autoware_map_database`), and the update of an existing map such as Autoware's with a new drive
(`autoware_map_optimization reference_map=`). See [docs/mapping.md](docs/mapping.md).

## Limitations

- Memory of the distance field grows with the mapped area (~0.3 MB per meter of route at 0.2 m);
  very large maps need `ndt` (~0.03 MB per meter) or `map_tiles` (loaded around the estimate;
  global localization then covers the loaded tiles only).
- With KLD sampling the particle count shrinks to `min_particle_num`, which costs accuracy
  ([evaluation](docs/evaluation.md)); raise it if accuracy matters more than computation.
- Global localization searches x, y, z and yaw with a given roll and pitch; the uniform method
  assumes a ground vehicle (single ground level). Both can lock onto a wrong mode in (nearly)
  symmetric environments such as tunnels; the search returns several candidates for the particles
  to decide. Over a wide area (50 m around a guess) it timed out in dense streets (66 % right).
- The CUDA backend copies the whole distance field to the GPU (227 MB for KITTI 07 at 0.2 m).
- PCL works in single precision: shift maps in large coordinates (e.g. UTM) near the origin.

## Roadmap

- Prediction, resampling and estimation on the GPU, to keep particles resident there (the CPU
  side dominates beyond ~50000 particles)
- Evaluation on more datasets (other platforms and sensors)

## References

- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics* — http://www.probabilistic-robotics.org/
- D. Fox, "Adapting the sample size in particle filters through KLD-sampling", IJRR 2003
- F. L. Markley et al., "Averaging quaternions", JGCD 2007
- P. F. Felzenszwalb, D. P. Huttenlocher, "Distance Transforms of Sampled Functions", ToC 2012
- E. Takeuchi, K. Ohno, S. Tadokoro, "Modularized retroactive particle filter" (in Japanese),
  ROBOMECH 2010, 1A2-E15 — https://doi.org/10.1299/jsmermd.2010._1A2-E15_1
- S. Maeyama, A. Ohya, S. Yuta, "Non-stop outdoor navigation of a mobile robot: retroactive
  positioning data fusion with a time consuming sensor system", IROS 1995
- R. Ueda et al., "Expansion resetting for recovery from fatal error in Monte Carlo localization", IROS 2004
- M. Magnusson, "The three-dimensional normal-distributions transform", 2009
- Effective sample size — http://www.cns.nyu.edu/~eorhan/notes/particle-filtering.pdf
- Avoiding numerical underflow — http://www.maths.lu.se/fileadmin/maths/forskning_research/InferPartObsProcess/particlemethods.pdf
- Japanese: http://lab.cntl.kyutech.ac.jp/~nishida/lecture/psc/no11.pdf ,
  https://gihyo.jp/book/2018/978-4-7741-9646-6 , https://qiita.com/MoriKen/items/dfb6eb168649873589f0
