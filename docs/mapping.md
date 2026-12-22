# Mapping

Offline map building from a vehicle's LiDAR, wheel speed and IMU, in `amcl_3d_core`'s
`amcl_3d_mapping` library (plain C++, Eigen and PCL as the core, the same optional CUDA backend).
It is built in phases, each evaluated before the next:

| phase | content | status |
|---|---|---|
| P1 | LiDAR odometry aided by the vehicle's odometry, submaps on disk, an Autoware divided map | this document |
| P2 | pose graph of the submaps with GNSS and gravity | this document |
| P3 | loop closure: candidates, global search (3D-BBS), verification, outlier rejection | this document |
| P4 | update of an existing Autoware map (the submaps aligned to it): optional, a separate change after the others | |
| P5 | removal of moving objects; scale (10 km x 10 km) | this document |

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
  fix it, and neither does gravity directly: the accelerometer at rest is 1.6 degrees off the
  reference's attitude, as the localization found
  ([global localization](evaluation.md#global-localization-branch-and-bound-search)), a constant
  offset in the body frame (see P2). GNSS (P2) and loops (P3) bound it.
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

## Back end (P2)

```
submaps/ (origins, keyframes) ─┐
GNSS positions ────────────────┤
IMU + wheel speed (gravity) ───┼─> optimizeSubmaps (PoseGraph) ──> submap poses ──> writeTileMap
odometry between submaps ──────┘
```

- **Pose graph** ([`PoseGraph`](../amcl_3d_core/include/amcl_3d_core/mapping/pose_graph.hpp)):
  the submap origins as nodes, Levenberg-Marquardt with the perturbations of `retract()`, the
  normal equations in a sparse matrix of fixed pattern (dense 6x6 blocks written in place) solved
  by Eigen's sparse Cholesky factorization (`SimplicialLDLT`, AMD ordering). No dependency beyond
  Eigen. Factors: priors, relative poses, positions of a point of a node (GNSS).
- **Odometry**: consecutive submaps are related by the odometry's relative pose, with a deviation
  of sigma + drift x distance per axis of the later submap's frame. The drift is what the odometry
  showed over 20 m against the reference: 0.6 % in translation, 0.25 mrad/m in roll and pitch and
  0.08 mrad/m in yaw. Roll and pitch drift several times more than yaw (no gravity), and yaw makes
  the horizontal error: an isotropic rotation drift (0.2 mrad/m) let the GNSS outliers below bend
  the path by 8-9 m.
- **GNSS**: the position of the body origin at the GNSS stamp, interpolated between the keyframes
  around it, attached to the submap of the earlier keyframe, with the receiver's covariance; one
  measurement per second (consecutive errors are correlated, multipath). A position bias, one
  variable shared by all GNSS factors with a prior per axis (an axis of deviation 0 is fixed),
  absorbs a constant offset: here the heights are ellipsoidal and the map's orthometric (the
  geoid, ~36.7 m in Tokyo).
- **Outliers**: GNSS factors are robust, weighted by graduated non-convexity with the
  Geman-McClure kernel (Yang et al., 2020; threshold: Mahalanobis distance 3). The kernel starts
  convex at the largest residual and is tightened by 1.4x per round to the plain kernel, so that
  outliers are dropped even from the odometry's start, hundreds of metres off. The same factor
  type is to carry the loops of P3.
- **Gravity**: each submap's up direction from the accelerometer, the vehicle's own acceleration
  removed (d(speed)/dt along x from the wheel speed, the centripetal speed x yaw rate along y),
  each sample rotated into the submap frame by its keyframe's attitude, averaged over the submap's
  time span; against the submap's attitude, it observes roll and pitch, which GNSS positions do
  not (roll on a straight road). A gravity alignment, one rotation shared by all gravity factors,
  absorbs the accelerometer's mounting offset (roll and pitch, prior deviation 0.05 rad): the
  Odaiba vehicle's accelerometer reads 1.6 deg of pitch off the reference's attitude at every stop,
  whatever the heading. Deviation per submap 0.01 rad (the compensated accelerometer against the
  reference: 0.56 deg in roll, 0.29 deg in pitch); robust as GNSS.
- **Anchor**: the first submap is held at its pose (its frame is the reference's here); without
  it the GNSS defines the frame.

```bash
./autoware_map_optimization <dataset_dir> <submap_dir> <output_dir> bias_sigma=0,0,100
```

Options: `gnss=`, `gravity=` (`false`: without the factor), `anchor=`, `bias_mean=x,y,z`, `bias_sigma=x,y,z` [m],
`map=`. It writes the optimized `submaps.csv` and `keyframes.csv` (moved with their submaps) and
the map, and prints the keyframes' errors against the bag's `/localization/kinematic_state`.

### GNSS of the Odaiba drive

`/sensing/gnss/pose_with_covariance` at 5 Hz (Septentrio), against the reference: horizontal error
median 1.1 m, the height 37 m above (the geoid) with a deviation of 3.9 m. `/sensing/gnss/fixed`
is always true: it is not an RTK fix. None in the tunnel (136 s). For 100 s (900-1000 s of the
bag) the positions are 20-27 m off while the receiver reports a deviation of 5 m (Mahalanobis
distance ~3): consistent outliers.

### Results (P2, Odaiba)

The submaps of P1 (331, 6.8 km), the first held at the reference, the height offset estimated
(`bias_sigma=0,0,100`):

| keyframes against the reference | horizontal median / p95 / max | vertical median / p95 / max | drift over 100 m | over 400 m |
|---|---|---|---|---|
| odometry (P1) | 77 / 260 / 278 m | 446 / 1102 / 1163 m | 0.58 %, 0.66 deg | 1.53 %, 0.48 deg |
| + GNSS | 0.88 / 4.7 / 5.5 m | 1.8 / 8.6 / 8.8 m | 0.54 %, 0.54 deg | 0.73 %, 0.24 deg |
| + GNSS + gravity | 0.88 / 4.8 / 5.5 m | 1.1 / 3.0 / 3.3 m | 0.50 %, 0.48 deg | 0.55 %, 0.16 deg |

| submaps' attitude against the reference (median / p90) | roll | pitch | yaw |
|---|---|---|---|
| + GNSS | 0.93 / 2.1 deg | 0.25 / 0.83 deg | 0.14 / 0.37 deg |
| + GNSS + gravity | 0.23 / 0.82 deg | 0.11 / 0.32 deg | 0.17 / 0.37 deg |

- The estimated height offset is 36.40 m (the geoid there: ~36.7 m); 939 of 978 GNSS
  measurements are inliers. The estimated gravity alignment is 1.65 deg of pitch and -0.46 deg of
  roll, as the stops showed (-1.64 and +0.34 deg, read the other way); 327 of 331 gravity factors
  are inliers.
- The largest errors: through the tunnel (no GNSS for 1.8 km) up to 5 m horizontally and 8 m in
  height; under the consistent GNSS outliers 2.2-2.5 m (8-9 m with an isotropic rotation drift).
  Elsewhere 0.3-1.5 m horizontally.
- The drift over 100 m improves a little (0.58 to 0.54 %): GNSS does not bend the path locally.
- **Gravity fixes roll**: with GNSS alone the submaps' roll stays off (GNSS positions cannot
  observe it on straight roads, and the LiDAR odometry drifts in roll); at 60 m range 1 deg is
  1 m. Against Autoware's map, each region's offset removed (the absolute error is the GNSS's),
  the built map's median distance drops with gravity from 1.6 to 0.18 m, 1.9 to 0.40 m and 2.1 to
  0.41 m in the regions where roll was off; near the start it is 0.14 m (72 % within 0.2 m).

### Scale

A synthetic 10 km x 10 km road grid (25 000 submaps of 20 m, 500 km of path; 4 GNSS
measurements per submap):

| loops | time | of which the factorizations |
|---|---|---|
| none | 3.1 s | 0.8 s (24 ms each) |
| 5 000 (every 100 m to the next road) | 17 s | 14 s (380 ms each) |

The rest of the pipeline at that scale (the odometry over 500 km of drive, at 5x real time) takes
hours, so the solve stays on the CPU: a GPU solver (preconditioned conjugate gradients) would
shorten seconds of an hours-long run. The GPU is for P3's registration between overlapping
submaps, which dominates there.

## Loop closure (P3)

```
optimized poses ──> candidates ──> align (from the estimate) ──> global search for a better fit
      ^                                                                 │
      └──── optimizeSubmaps (loops as robust relative poses) <── verify ┘   (repeat while the
                                                                             loops change)
```

- **Candidates** ([`LoopDetector`](../amcl_3d_core/include/amcl_3d_core/mapping/loop_closure.hpp)):
  for each submap, the nearest earlier one within 30 m (horizontally, at the current estimate)
  and at least 100 m back along the path; nearer ones the odometry relates already.
- **Alignment** ([`SubmapAligner`](../amcl_3d_core/include/amcl_3d_core/mapping/submap_alignment.hpp)):
  the points of the later submap (0.5 m voxel centroids) to the
  distributions of the earlier one (1 m), `ScanRegistration` as the odometry's (on the CPU or
  CUDA), from the current relative pose.
- **Global search**: `BranchAndBoundSearch` (the localizer's 3D-BBS-like search) over 15 m and
  every yaw, in the earlier submap's frame levelled by its roll and pitch, with the roll and pitch
  of the later one from the poses. It runs for every candidate, with the alignment's score as the
  bar (which prunes most of the search): from a start too far off, the alignment converges to a
  wrong place, and its inlier ratio does not tell, since the ground fits anywhere (a test with
  8 m and 0.5 rad of drift accepted a pose 9 m off before). If the search finds a pose that fits
  better, the alignment from there replaces it.
- **Verification**: the alignment keeps at least half of the points, stays within 2 m of its
  start, and scores at least 0.5 (the fraction of points in occupied 1 m voxels). In the graph
  the loops are robust factors, weighted by graduated non-convexity as GNSS.
- **Information**: the alignment's Hessian claims millimetres (thousands of points, as if
  independent), which would let one loop override the odometry; its covariance gets a floor of
  0.05 m and 2 mrad (`floorCovariance`: H^-1 + S^2, also for a singular H).
- **Rounds** (`optimizeSubmapsWithAlignments`): optimize, find loops at the optimized poses,
  optimize with them; repeat while the loops change (at most 3 rounds). A loop verified before and aligned again within 0.5 m of where
  it was is not searched again.

```bash
./kitti_mapping <kitti_dataset_dir> 06 <output_dir> backend=cuda
./autoware_map_optimization <dataset_dir> <submap_dir> <output_dir> bias_sigma=0,0,100 backend=cuda
```

`kitti_mapping` runs the whole pipeline on a KITTI odometry sequence (no wheel speed, IMU or GNSS):
the odometry predicts with the previous scan's motion (constant velocity), and the scans' vertical
angle error is corrected (0.205 deg, as KISS-ICP does; without it the rotation drifted 0.56 deg
per 100 m instead of 0.13). The scans are motion compensated already: deskewing them again from
the azimuth made the drift worse in either direction of the sweep.

### Results (P3)

KITTI 06 (1101 scans, 1.2 km, the road driven out, back on the other side and out again), 05
(2761 scans, 2.2 km) and 00 (4541 scans, 3.7 km, many revisits). ATE both from the same first
pose, and after the best rigid alignment (Umeyama, as SLAM benchmarks report it):

| keyframes against the ground truth | ATE rmse / max | ATE aligned | drift over 100 m | over 400 m |
|---|---|---|---|---|
| 06 odometry | 1.70 / 4.2 m | 0.41 m | 0.47 %, 0.13 deg | 0.22 %, 0.08 deg |
| 06 + loops (33, all inliers) | 1.21 / 2.5 m | **0.26 m** | 0.51 %, 0.13 deg | 0.29 %, 0.07 deg |
| 05 odometry | 4.02 / 8.6 m | 1.68 m | 0.43 %, 0.19 deg | 0.21 %, 0.12 deg |
| 05 + loops (24, all inliers) | 0.87 / 1.5 m | **0.24 m** | 0.49 %, 0.16 deg | 0.31 %, 0.05 deg |
| 00 odometry | 9.64 / 18.7 m | 4.97 m | 0.75 %, 0.36 deg | 0.43 %, 0.16 deg |
| 00 + loops (40, 39 inliers) | 6.06 / 10.8 m | **0.79 m** | 0.81 %, 0.34 deg | 0.56 %, 0.11 deg |

- 33 loops, all inliers, aligned to 0.1 m and 0.1 deg of the ground truth (both directions of
  the road, 6-18 m apart). The search took 18 s in all (0.5 s per candidate in the first round).
- The remaining error from the first pose is the attitude of the first stretch (06: a heading
  0.43 deg off; 00: a tilt, 4.3 m of height at the far end): the loops make the map consistent
  with itself but cannot observe it. Aligned, it is gone.
- 00's one rejected loop matched the road in the opposite direction, rotated 180 deg and 11 m
  off; graduated non-convexity dropped it. The others are within 0.2-1.8 m and 1 deg of the
  ground truth's relative poses (KITTI's ground truth itself is off by decimetres at revisits).
- Odaiba: one revisit (a crossing), found and kept; no false loop. GNSS already bounds the drift
  there.

## Moving objects (P5)

A new map is assembled from every keyframe's scan, so what drove or walked by while the map was
recorded is in it: trails of vehicles along the lanes, people on the pavements. With `moving=true`
the drive's own scans are ray cast through the new map, and what they see through is left out of
the tiles (`writeTileMap`'s `keep`):

- **Occupancy** ([`MapChangeDetector`](../amcl_3d_core/include/amcl_3d_core/mapping/map_change.hpp)):
  each voxel of the map counts the scans that hit it and the scans whose rays pass through it
  (Amanatides-Woo traversal); the last metre of a ray does not count as passing through, and
  rays are cut at 60 m. Every voxel of the map is hit by some scan; a moving vehicle's voxels
  only by the few scans while it was there, and seen through by those before and after. A voxel
  seen by at least 3 scans is a candidate if at most 20 % of them hit it (foliage is seen through
  between its hits, but is hit by more of them).
- **Erosion**: a candidate is removed if no neighbour (26) is unobserved space (DUFOMap's
  erosion, Duberg et al. 2024): a ray that grazes the ground passes through the ground's voxels
  for metres before it hits (7.5 m of a 0.5 m layer at 30 m from 2 m high), but never below the
  ground; nor behind a wall.
- The voxels are 0.25 m: what stood on the ground keeps its lowest voxel layer (next to the
  ground's, which is hit), and finer voxels make that layer thinner.
  Ignoring the map's voxels below in the erosion instead took more of the vehicles but holes in
  the ground where it fills two layers (2.3 % of it);
- A vehicle parked for the whole drive is static for the scans and stays, as in Autoware's maps.
- **Scans**: Autoware's localization input is sampled down to 1500 points per scan, too few to
  see a surface hit; `scans=raw` uses the LiDAR sweeps decoded from the packets, deskewed with the
  twists. The rays start at one origin per scan (`sensor`, the base frame): the concatenated
  cloud no longer tells which LiDAR saw a point.

```bash
./autoware_map_optimization <dataset_dir> <output_dir>/submaps <map_dir> moving=true scans=raw backend=cuda
```

### Results (P5, moving objects)

**Synthetic vehicles**, for a ground truth: in the November drive's raw sweeps (1542 keyframes at
poses aligned to the Autoware map of the area), 4.5 x 1.8 x 1.5 m vehicles ray cast into the scans
every 25 s, three kinds 3.5 m to the side of the path: oncoming at 8 m/s, overtaking at 12 m/s,
and one keeping 12 m ahead of the ego vehicle. The map is the 0.2 m centroids of all the scans
(14 M points, 2.8 % of the vehicles). Static points: within 0.15 m of the Autoware map of the
area, and not of a vehicle.

| voxel | vehicles removed (oncoming / overtaking / with the ego) | static points removed (ground / 0.3-3 m / above) |
|---|---|---|
| 0.5 m | 55 % (58 / 57 / 52) | 0.09 % (0.18 / 0.06 / 0.06) |
| **0.25 m** | **82 %** (83 / 84 / 81) | **0.58 %** (0.47 / 0.67 / 0.58) |
| 0.2 m | 86 % (88 / 87 / 86) | 0.88 % (0.43 / 1.19 / 0.92) |

**The drive itself** (submaps from Autoware's 1500-point scans, the rays from the raw sweeps,
1.3 M points at the matched poses): 8.3 % of the map removed, half of it 0.4-2.5 m above the
ground (the vehicles' height). 2.6 % of the points within 0.15 m of the Autoware map were removed
too, more than with the dense map above: a sparse map's points stand for few hits each.
114 s for the removal (1542 keyframes, 20 threads), 0.3 s to write the tiles.

- The removal needs the dense scans (`scans=raw`).
- It runs region by region (below, Scale), so the memory does not grow with the map.

## Scale (P5)

What grows with the map, and how it is bounded for 10 km x 10 km (500 km of road, 25 000
submaps):

- **Pose graph**: one sparse factorization, 17 s with 5 000 loops on the synthetic grid (P2's
  Scale); 100 000 submaps took 174 s and 1 GB.
- **Odometry and submaps**: the local map is the last 100 m; submaps are written to disk.
- **Loop closure**: the candidates from a grid of the submap origins (not every earlier submap
  per submap); at most 256 submaps kept prepared for the alignment (least recently used dropped,
  `LoopDetector::Params::cache_size`). KITTI 00 and 05 found the same loops as before.
- **Moving objects**: `detectByRegion` runs the change detector per square region
  (`region=500` m): a region reads the map's points within it and a margin of two voxels, and the
  scans that reach it; the removals are the same as at once (a test, and the drive below:
  identical tiles). A scan is read by each region it reaches (more often with small
  regions).
- **Tiles**: written out of core (per-tile files), as before.

| November drive (1.9 km) | time | peak memory |
|---|---|---|
| moving objects, all at once | 94 s | 0.70 GB |
| moving objects, region 500 m | 90 s | 0.60 GB |

The removed voxels are kept for the whole map until the tiles are written: a small fraction of
the map (8 % of the voxels on this drive).
