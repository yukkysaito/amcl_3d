# autoware_amcl_3d

amcl_3d as [Autoware](https://github.com/autowarefoundation/autoware)'s localization. One node
takes the place of six. They have the same outputs and the same initialization:

| Autoware node | here |
|---|---|
| pointcloud preprocessing (crop box, voxel grid, random downsampling) | amcl_3d's scan filter (`scan_filter.*`) and sampling (`scan_sample_num`) |
| ndt_scan_matcher | the particle filter; `ndt_align_srv`, `trigger_node` and the differential map loading as NDT |
| gyro_odometer | the vehicle velocity and the IMU directly; the gyro bias estimated from the scans (`angular_velocity_bias`) |
| ekf_localizer | the outputs at `output_rate` (50 Hz): the newest estimate moved on to the current time with the twists; `trigger_node` |
| stop_filter | the kinematic state's twist is zero below `stop_filter.*` |
| twist2accel | the acceleration from the kinematic state, as twist2accel (`accel_lowpass_gain`) |

Kept from Autoware:
- pose_initializer, the initialization (GNSS, the API).
- pose_initialization_requester (automatic_pose_initializer in older Autoware), to initialize
  automatically.
- localization_error_monitor: Autoware's diagnostic graph reads its accuracy status.
- pose_instability_detector, off by default.

The algorithm is the one of [amcl_3d](../amcl_3d), with its parameters
(`amcl_3d.param.yaml` with the car preset `vehicle.param.yaml`).

## Run

Run Autoware without its localization, and this launch file beside it:

```bash
ros2 launch autoware_launch autoware.launch.xml ... launch_localization:=false
ros2 launch autoware_amcl_3d localization.launch.xml

# rosbag replay
ros2 launch autoware_launch logging_simulator.launch.xml ... localization:=false
ros2 launch autoware_amcl_3d localization.launch.xml use_sim_time:=true system_run_mode:=logging_simulation
```

The arguments of `localization.launch.xml`:

| argument | default | |
|---|---|---|
| `input_pointcloud` | `/sensing/lidar/concatenated/pointcloud` | deskewed scans, any frame with a TF to `base_link` |
| `input_twist` | `/sensing/vehicle_velocity_converter/twist_with_covariance` | vehicle velocity |
| `input_imu` | `/sensing/imu/imu_data` | |
| `sub_gnss_pose_cov` | `/sensing/gnss/pose_with_covariance` | for pose_initializer |
| `initial_pose`, `gnss_enabled`, `system_run_mode` | | as Autoware's localization launch |
| `automatic_pose_initializer` | `pose_initialization_requester` | with `gnss_enabled`; `automatic_pose_initializer` for Autoware before the rename |
| `launch_localization_error_monitor` | `true` | |
| `launch_pose_instability_detector` | `false` | |
| `*_param_path` | the packages' own | |

## Interfaces

| | Autoware name | type |
|---|---|---|
| in | `input_pointcloud` | `sensor_msgs/PointCloud2` |
| in | `input_twist` | `geometry_msgs/TwistWithCovarianceStamped` |
| in | `input_imu` | `sensor_msgs/Imu` |
| in | `/initialpose3d` | `geometry_msgs/PoseWithCovarianceStamped` |
| out | `/localization/kinematic_state` | `nav_msgs/Odometry`, 50 Hz |
| out | `/localization/acceleration` | `geometry_msgs/AccelWithCovarianceStamped`, 50 Hz |
| out | tf `map` -> `base_link` | 50 Hz |
| out | `/localization/pose_with_covariance`, `/localization/pose_twist_fusion_filter/pose`, `.../twist_with_covariance` | as ekf_localizer |
| out | `/localization/pose_estimator/pose_with_covariance` | per scan, as ndt_scan_matcher |
| out | `/localization/pose_estimator/particles` | `geometry_msgs/PoseArray`, per scan |
| out | `/diagnostics` | `ndt_scan_matcher: scan_matching_status`, `localization: ekf_localizer` |
| service | `/localization/pose_estimator/ndt_align_srv` | `autoware_internal_localization_msgs/PoseWithCovarianceStamped` |
| service | `/localization/pose_estimator/trigger_node`, `/localization/pose_twist_fusion_filter/trigger_node` | `std_srvs/SetBool` |
| client | `/map/get_differential_pointcloud_map` | `autoware_map_msgs/GetDifferentialPointCloudMap` |

Not published: `biased_pose*` and `estimated_yaw_bias` of ekf_localizer (only NDT reads the biased
pose), and NDT's debug topics.

## Behavior

- **Map:** the cells within `map.radius` (150 m) of the estimate, loaded again once the estimate has
  moved `map.update_distance` (50 m). The likelihood is rebuilt in the background. The previous
  one stays in use meanwhile.
- **Initialization (`ndt_align_srv`):**
  - The map is loaded around the guess. pose_initializer sends GNSS with a yaw variance of
    10 rad², so the yaw is effectively unknown.
  - The next scan is searched in the map around the guess (`BranchAndBoundSearch`, every yaw).
    The roll and pitch come from the IMU's gravity, with the vehicle's own acceleration removed.
    The region is 3 std devs of the guess, at least 10 m, plus the distance driven since the
    guess, ±10 m in height: pose_initializer fits the GNSS height to the map, on multi-level roads
    to the wrong level.
  - The particles start around the candidates and from the guess. The guess stays a prior of its
    own, so wrong candidates cannot take every particle away from it.
  - Scans are fused until all particles gather within `align.max_position_stddev` and
    `align.max_yaw_stddev`. This checks every particle, not only the most likely cluster, so a
    second mode left elsewhere does not count as converged.
  - The answer is reliable if the particles gathered before `align.timeout`. If the scan does not
    fit the map at the answer (fewer than `diagnostics.min_inlier_ratio` of its points near the
    map, e.g. the guess beyond the search region), the alignment fails instead, so that
    pose_initializer reports it and is asked again (automatic_pose_initializer retries).
  - The filter then continues from the answer with `initial_particle_num` particles. The reset
    that pose_initializer sends back with its own covariance is ignored.
  - `/initialpose3d` from elsewhere (RViz, the DIRECT method) re-initializes the filter.
  - Results on the Odaiba rosbag: see
    [docs/evaluation.md](../docs/evaluation.md#in-autoware-initialization-through-pose_initializer).
- **Relocalization:** amcl_3d's `relocalization.*` (on by default): when the scans fit poorly, the
  scan is searched around the estimate in the background, and a pose that fits clearly better
  restarts the particles. The map stays loaded (the search stays within its radius).
- **Activation:** deactivated by default, as ekf_localizer and ndt_scan_matcher. pose_initializer
  activates the node after the initialization. While deactivated, nothing is published and scans
  are used only by an alignment.
- **Diagnostics:** the statuses carry the names that Autoware's diagnostic graph reads for NDT and
  the EKF, so the graph needs no change. The names are `diagnostics.*_name`.
  - The scan matching status is amcl_3d's localization status (see
    [amcl_3d.param.yaml](../amcl_3d/config/amcl_3d.param.yaml)).
  - The fusion status warns when the node is deactivated or not initialized, or when no velocity
    or IMU has arrived for `diagnostics.max_twist_age`.

## Parameters

[`config/autoware_amcl_3d.param.yaml`](config/autoware_amcl_3d.param.yaml), loaded after amcl_3d's
files.
