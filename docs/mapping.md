# Mapping

Offline map building from a vehicle's LiDAR, wheel speed and IMU, and the update of an existing
map, in `amcl_3d_core`'s `amcl_3d_mapping` library (plain C++, Eigen and PCL as the core, the same
optional CUDA backend). It is built in phases, each evaluated before the next:

| phase | content | status |
|---|---|---|
| P1 | LiDAR odometry aided by the vehicle's odometry, submaps on disk, an Autoware divided map | this document |
| P2 | pose graph of the submaps with GNSS, solved on the GPU (CPU reference) | planned |
| P3 | loop closure: candidates, global search (3D-BBS), verification, outlier rejection | planned |
| P4 | update of an existing map: changed regions found by the localizer, rebuilt tiles only | planned |
| P5 | removal of moving objects, scale tests (10 km x 10 km) | planned |

Odometry drifts (below, mostly in roll and pitch, which turn into height); P1 makes each submap
locally consistent, and the later phases make the map globally consistent.

## Pipeline (P1)

```
scan ──> LidarOdometry ──(keyframes)──> SubmapWriter ──> submaps/ ──> writeTileMap ──> map/
          │  predict: wheel speed + IMU since the last scan
          │  align: scan to the local map (VoxelMomentsMap), the prediction as a prior
          └─ keyframe: every 1 m or 0.1 rad, added to the local map (the last 100 m of path)
```

- **Local map** ([`VoxelMomentsMap`](../amcl_3d_core/include/amcl_3d_core/mapping/voxel_moments_map.hpp)):
  1 m voxels that keep the moments of their points (count, sum, sum of outer products), so that a
  keyframe leaving the window is removed exactly, without rebuilding the map from the remaining
  keyframes.
- **Alignment** ([`ScanRegistration`](../amcl_3d_core/include/amcl_3d_core/mapping/scan_registration.hpp)):
  point-to-distribution NDT, each point (0.5 m voxel centroids of the scan) against the nearest
  distribution of its voxel and the 6 face neighbors, a Cauchy kernel, Levenberg-Marquardt, and
  the predicted motion as a Gaussian prior. The per point terms are one inline function compiled
  for the CPU (threads, a fixed partition: the sums do not depend on the thread count) and for CUDA
  (per block partial sums added in double on the host); a test checks that they agree.
- **Regularized distributions**: a planar or linear distribution constrains only its thin
  directions (the others get a variance of 100 m^2), as GICP's plane regularization. Without it
  the spread of a floor or a wall within its voxel pulls along the surface toward the voxel grid;
  in a synthetic corridor the position along it followed that pull instead of the odometry (2 cm
  per scan of 0.5 m steps, growing).
- **Prior**: the motion since the previous scan with a standard deviation of 0.02 m + 1 % of the
  distance per axis and 0.002 rad + 0.002 rad/m. Where the scan leaves a direction unconstrained
  (a tunnel), the prior keeps it; elsewhere the scan dominates.
- **Submaps** ([`submap_store.hpp`](../amcl_3d_core/include/amcl_3d_core/mapping/submap_store.hpp)):
  the keyframes of 20 m of path, their points within 2-60 m merged into 0.2 m voxel centroids in
  the frame of the first keyframe, written to disk; the index files hold the poses. The back end
  (P2) moves submaps, and the map is assembled from them at their poses.
- **Tile map**: the submaps at their poses into Autoware's divided point cloud map (20 m tiles,
  absolute coordinates, `pointcloud_map_metadata.yaml`), the points the 0.2 m voxel centroids.
  Out of core: the points go through a file per tile, so the memory is bounded by the largest
  tile, not by the map.

## Tool

```bash
extract_autoware_dataset.py <rosbag_dir> <dataset_dir>   # then the dense scans, see below
./autoware_mapping <dataset_dir> <output_dir> start=25 backend=cuda
```

Options: `scans=` (the scan subdirectory, default `scans_dense`), `odometry=` (`wheel_imu`,
`gyro_odometer`, `wheel`), `start=` / `duration=` [s], `backend=` (`cpu`, `cuda`), `threads=`,
`map=` (`false`: no tile map). It writes `trajectory.csv` (the pose, inlier ratio, iterations,
time and the alignment's correction of the prediction per scan), `submaps/` and `map/`, and
prints the drift against the bag's `/localization/kinematic_state` (KITTI's metric: the relative
pose error over 100 m and 400 m of path), of the LiDAR odometry and of the vehicle's odometry
alone.

The scans are Autoware's concatenated clouds before its downsampling for NDT
(`/sensing/lidar/concatenated/pointcloud`, ~116 000 points after 0.1 m voxels), rebuilt from the
bag's LiDAR packets by Autoware's sensing launch and stored as the dataset's `scans_dense/`, in the
format of `scans/` ([evaluation](evaluation.md#dense-scans-and-distribution-to-distribution-matching)).
Autoware's 1500-point NDT input is too sparse for a map.

## Results (P1, Odaiba)

The 21 min Odaiba drive from 25 s (the reference jumps while Autoware initializes before 20 s),
12 226 scans, 6.8 km, the tunnel included:

| | drift over 100 m | over 400 m |
|---|---|---|
| LiDAR odometry (this) | 0.51 %, 0.61 deg/100 m | 1.29 %, 0.44 deg/100 m |
| vehicle odometry alone (wheel speed + IMU) | 0.76 %, 0.93 deg/100 m | 1.37 %, 0.49 deg/100 m |

On the first 2 minutes (873 m) against KISS-ICP 1.3.0 on the same scans (1 m voxels, 2-100 m, no
deskewing: the scans are deskewed):

| | drift over 100 m | over 400 m |
|---|---|---|
| LiDAR odometry (this) | 0.57 %, 0.61 deg/100 m | 1.67 %, 0.50 deg/100 m |
| KISS-ICP | 1.32 %, 0.53 deg/100 m | 1.76 %, 0.35 deg/100 m |

- The rotation drifts about 0.5 deg per 100 m with either, mostly roll and pitch; over the whole
  drive the height drifts the most (31 m after the first 873 m). The vehicle's odometry does not
  fix it, and neither does gravity here: the accelerometer at rest is 1.6 degrees off the
  reference's attitude, as the localization found
  ([global localization](evaluation.md#global-localization-branch-and-bound-search)). GNSS (P2)
  and loops (P3) bound it.
- Through the tunnel (345-510 s of the bag) the path length is within -0.16 % of the reference's
  (1841 of 1844 m): the prior keeps the direction along the tunnel. The scans stay aligned (inlier
  ratio 0.99 median, 0.94 at least).
- Against Autoware's map of the area, near the start the built map's points lie within 0.2 m of
  its points for 70 % (median 0.14 m; the rest are vehicles and places Autoware's map lacks); the
  odometry's drift moves it off further on (0.43 m median at the 10th submap, ~200 m; 2.8 m at
  ~400 m).
- Time per scan (RTX 5070, 8 threads): mean 11.8 ms on the GPU, 17.6 ms on the CPU (the same
  results); the whole drive takes 4.1 min on the GPU (5x faster than real time), 5.0 min on the
  CPU. The map (331 submaps, 1573 tiles, 26 million points) takes 10 s to write. Per keyframe,
  rebuilding the alignment's target from the local map (56 000 distributions, an eigen
  decomposition each, threaded) takes 9 ms; the alignment itself 4 ms on the GPU and 10 ms on the
  CPU (13 000 points, 30 iterations).
