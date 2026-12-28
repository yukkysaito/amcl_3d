# Mapping

Offline map building from a vehicle's LiDAR, wheel speed and IMU, and the update of an existing
map, in the `amcl_3d_mapping` package: a library on `amcl_3d_core` (plain C++ and Eigen, the same
optional CUDA backend) and its tools. It is built in phases, each evaluated before the next:

| phase | content | status |
|---|---|---|
| P1 | LiDAR odometry aided by the vehicle's odometry, submaps on disk, an Autoware divided map | this document |
| P2 | pose graph of the submaps with GNSS and gravity | this document |
| P3 | loop closure: candidates, global search (3D-BBS), verification, outlier rejection | this document |
| P4 | update of an existing map (e.g. Autoware's): the submaps aligned to it (a reference map of P6), what changed added and removed, the changed tiles rewritten | this document |
| P5 | removal of moving objects; scale (10 km x 10 km) | this document |
| P6 | a map of many drives, kept up to date as drives are added | this document |

Odometry drifts (below, mostly in roll and pitch, which turn into height); P1 makes each submap
locally consistent, and the later phases make the map globally consistent.

## Pipeline (P1)

```
scan ──> LidarOdometry ──(keyframes)──> SubmapWriter ──> submaps/ ──> writeTileMap ──> map/
          │  predict: wheel speed + IMU since the last scan
          │  align: scan to the local map (VoxelMomentsMap), the prediction as a prior
          └─ keyframe: every 1 m or 0.1 rad, added to the local map (the last 100 m of path)
```

- **Local map** ([`VoxelMomentsMap`](../amcl_3d_mapping/include/amcl_3d_mapping/voxel_moments_map.hpp)):
  1 m voxels that keep the moments of their points (count, sum, sum of outer products), so that a
  keyframe leaving the window is removed exactly, without rebuilding the map from the remaining
  keyframes.
- **Alignment** ([`ScanRegistration`](../amcl_3d_mapping/include/amcl_3d_mapping/scan_registration.hpp)):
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
- **Submaps** ([`submap_store.hpp`](../amcl_3d_mapping/include/amcl_3d_mapping/submap_store.hpp)):
  the keyframes of 20 m of path, their points within 2-60 m merged into 0.2 m voxel centroids in
  the frame of the first keyframe, written to disk; the index files hold the poses. The back end
  (P2) moves submaps, and the map is assembled from them at their poses.
- **Tile map**: the submaps at their poses into Autoware's divided point cloud map (20 m tiles,
  absolute coordinates, `pointcloud_map_metadata.yaml`), the points the 0.2 m voxel centroids.
  Out of core: the points go through a file per tile, so the memory is bounded by the largest
  tile, not by the map.

## Tool

```bash
extract_autoware_dataset.py <rosbag_dir> <dataset_dir>
autoware_dense_scans.py <rosbag_dir> <dataset_dir> \
  --vehicle-model j6_gen2 --sensor-model aip_x2_gen2 --vehicle-id <id>   # Autoware's environment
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
Autoware's 1500-point NDT input is too sparse for a map. `autoware_dense_scans.py` replays the bag's
LiDAR packets, IMU and vehicle status through Autoware's sensing (the logging simulator, in its own
DDS domain on the loopback interface), in real time, records the concatenated clouds and keeps one
point per 0.1 m voxel of each, named by the stamp of the bag's localization scan it goes with. The
vehicle id selects the sensors' calibration: bags do not always tell it.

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

- **Pose graph** ([`PoseGraph`](../amcl_3d_mapping/include/amcl_3d_mapping/pose_graph.hpp)):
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
  outliers are dropped even from the odometry's start, hundreds of metres off. The loops of P3
  are robust factors of the same kind.
- **Gravity**: each submap's up direction from the accelerometer, the vehicle's own acceleration
  removed (d(speed)/dt along x from the wheel speed, the centripetal speed x yaw rate along y),
  averaged per keyframe in the body frame; against the submap's attitude, it observes roll and
  pitch, which GNSS positions do not (roll on a straight road). A gravity alignment, one rotation
  shared by all gravity factors, absorbs the accelerometer's mounting offset (roll and pitch, prior
  deviation 0.05 rad): the Odaiba vehicle's accelerometer reads 1.6 deg of pitch off the
  reference's attitude at every stop, whatever the heading. The alignment acts in the body frame,
  so each keyframe's up is aligned, then rotated into the submap frame by the keyframe's attitude
  and averaged (one factor per submap, the keyframes weighted by their samples): averaged in the
  submap frame first, a submap that turns 90 deg puts a 1.6 deg offset 1 deg off. On the Odaiba
  drive, the keyframes of the submaps turning more than 30 deg are 0.30 deg off the reference's
  tilt (median; 0.37 deg averaged first), the others 0.35 deg. Deviation per submap 0.01 rad (the
  compensated accelerometer against the reference: 0.56 deg in roll, 0.29 deg in pitch); robust
  as GNSS.
- **Frame**: with GNSS, the GNSS positions define the map frame, and the height offset is given
  (`bias_mean=0,0,<geoid height>`): GNSS alone cannot tell the map's height from the offset.
- **Height reference** (`height=`): GNSS heights are ellipsoidal, a map's orthometric, and the
  geoid between them varies with the place (EGM2008: 35.87-36.20 m over the five X2 drives, 0.5 m
  across 10 km of Tokyo), which one offset cannot follow. `height=geoid` subtracts the geoid height
  of a model (`geoid_model=egm2008-1`, GeographicLib's, an optional dependency of the tools) at
  each GNSS measurement's latitude and longitude (the receiver's fixes, `navsat_*.csv`); the
  offset left (`bias_mean`) is then the model's from the map's datum: about 0.7 m against the
  Autoware map at Odaiba (Japan's maps use the GSI geoid). A database keeps one reference for all
  its drives. On the five drives (`bias_mean=0,0,36.3` against `height=geoid bias_mean=0,0,0.677`)
  the keyframes' heights against the localization, one constant removed, are 0.810 and 0.778 m
  off (median; p95 2.56 and 2.49 m): over this small area the geoid's variation is small against
  the GNSS heights' own errors (each drive's median from -1.3 to +0.8 m).
  Without GNSS that can be used (none, or none within the keyframes' time span), the first
  submap is held at its pose (the anchor), and each later session loosely at its own start.
- **Start**: the odometry starts at the localization's pose at the bag's first scan, which may be
  far off (Autoware not yet initialized: 488 m and 111 deg on the Odaiba bag from its start). A
  drive with GNSS is first moved as a whole onto its GNSS positions (`alignToGnss`: a rotation
  about the vertical and a translation, least squares, again without the measurements more than
  3x the median off); the pose graph then corrects its shape. Held at the localization's start
  pose instead, the Odaiba drive from its first scan ended 723 m off.

```bash
./autoware_map_optimization <dataset_dir> <submap_dir> <output_dir> bias_mean=0,0,36.4
```

Options: `gnss=`, `gravity=` (`false`: without the factor), `loops=` (P3), `anchor=`,
`bias_mean=x,y,z`, `bias_sigma=x,y,z` [m], `height=ellipsoidal|geoid`, `geoid_model=`,
`backend=cpu|cuda` (the loops' alignments), `map=`, and
for moving objects (P5) `moving=`, `scans=autoware|raw`, `sensor=x,y,z`, `region=`; a value that
cannot be read is an error. It prints how the optimization ended (converged, iteration limit,
stalled or solver failure) and writes the optimized `submaps.csv` and `keyframes.csv` (moved with their submaps) and
the map, and prints the keyframes' errors against the bag's `/localization/kinematic_state`.

### GNSS of the Odaiba drive

`/sensing/gnss/pose_with_covariance` at 5 Hz (Septentrio), against the reference: horizontal error
median 1.1 m, the height 37 m above (the geoid) with a deviation of 3.9 m. `/sensing/gnss/fixed`
is always true: it is not an RTK fix. None in the tunnel (136 s). For 100 s (900-1000 s of the
bag) the positions are 20-27 m off while the receiver reports a deviation of 5 m (Mahalanobis
distance ~3): consistent outliers.

### Results (P2, Odaiba)

The submaps of P1 (331, 6.8 km), the first held at the reference, the height offset estimated
(`bias_sigma=0,0,100`; measured before the frame was the GNSS's, above):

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

- **Candidates** ([`LoopDetector`](../amcl_3d_mapping/include/amcl_3d_mapping/loop_closure.hpp)):
  for each submap, the nearest earlier one within 30 m (horizontally, at the current estimate)
  and at least 100 m back along the path; nearer ones the odometry relates already.
- **Alignment** ([`SubmapAligner`](../amcl_3d_mapping/include/amcl_3d_mapping/submap_alignment.hpp),
  shared with the map update): the points of the later submap (0.5 m voxel centroids) to the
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
- **Rounds** (`optimizeSubmapsWithAlignments`, with the loops): optimize, find loops at the
  optimized poses, optimize with them; repeat while the loops change (at most 3 rounds). A loop
  verified before and aligned again within 0.5 m of where it was is not searched again.

```bash
./kitti_mapping <kitti_dataset_dir> 06 <output_dir> backend=cuda
./autoware_map_optimization <dataset_dir> <submap_dir> <output_dir> bias_mean=0,0,36.4 backend=cuda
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

- **Occupancy** ([`MapChangeDetector`](../amcl_3d_mapping/include/amcl_3d_mapping/map_change.hpp)):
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

## Many drives (P6)

A year of drives is recorded one by one, each a few kilometres, many over the same streets. A map
of them is built drive by drive, and kept up to date as drives come: `MapDatabase`
([map_database.hpp](../amcl_3d_mapping/include/amcl_3d_mapping/map_database.hpp)) keeps on disk
what was found for the drives so far (sessions), so that adding one does not redo it:

```
drive ──> autoware_mapping ──> submaps/ ──> MapDatabase::add ──> poses, loops ──> writeMap ──> map/
                                              │ 1. the session alone, the others held: GNSS places it
                                              │ 2. its loops: its submaps against all earlier ones
                                              │    (its own and every other session's)
                                              │ 3. optimized with the submaps within 500 m of it
                                              └ 4. what its scans see through (moving, gone)
```

- **Sessions in one graph** (`optimizeSessions`): the submaps of all the sessions, indexed one
  after another; within a session, the odometry, GNSS and gravity factors of P2. The sessions
  share the GNSS offset and the accelerometer's alignment (one vehicle). A session without GNSS is
  held loosely (10 m, 0.1 rad) where its own start put it, so that one no loop relates stays put.
- **Loops across sessions** (`LoopDetector` over several submap directories): for each submap of
  the added session, the nearest earlier submap of each session within 30 m (of its own, at least
  100 m back along its path, as in P3), the nearest three of them aligned (P3's search and
  verification). Pairs among the earlier sessions are not searched again: their loops are kept
  (`loops.csv`).
- **Local optimization**: adding a session optimizes its submaps and those of the others within
  `local_radius` (500 m) of it, from their last poses; the rest, the GNSS offset and the
  alignment are held (factors only between a free submap and a held one). So adding a drive costs
  what is around it, not the map. `optimize` frees everything (e.g. after many drives, or for
  drives without GNSS whose loops bend a large part of the map).
- **Tiles**: only those of the submaps added or moved (2 cm, 0.2 mrad) since the map was written
  are rewritten, where they were and where they are, from the submaps that reach them
  (`writeTileMap` with `tiles`).
- **The latest wins**: the scans of an added session (the dense ones: `scans=dense` or `raw`) are
  ray cast through the map around it, all sessions' points (`MapChangeDetector`, as for moving
  objects in P5: 0.25 m voxels hit by at most 20 % of the scans that saw them). The voxels seen
  through are kept with the session, in the frame of its nearest submap (they move with it). A
  point of a session is left out where that session or a later one saw through: what moved
  through a drive, and what went away since the earlier drives (a parked vehicle, a removed
  sign); what a later drive saw there again is kept.
- **A finalized map** (`freeze`): the map is written, then its sessions are frozen. Their submaps
  are held where they are, and their tiles (`map/frozen_tiles.csv`) are never rewritten. The
  drives added after it are joined to it by their loops to its submaps (whose points must be
  kept). The GNSS offset is estimated against it, all three axes, around its last estimate
  (`frozen_bias_sigma`, 10 m), with the frozen sessions' GNSS left out, so that a drive whose
  GNSS is off the map (a drive's GNSS heights are often a metre off another's) goes on at the
  map's heights where it leaves it. A new drive's points within the frozen tiles are kept in the
  database but not written, until the map is updated: `freeze update=true` rewrites the frozen
  tiles that the drives not frozen yet reach (their points, and what they saw through), with them
  (the latest wins, as everywhere), then freezes them too. The finalized map changes only then.
- **Removing a draft** (`remove <name>`, e.g. a drive that went wrong): its submaps, loops,
  matches and removed voxels are taken out (the later sessions' submap indices move down), the
  drafts left are optimized as by `optimize`, and the tiles it was written into are rewritten
  (`map/stale_tiles.csv`, listed first, so that they are rewritten even after a failure). What it
  saw through is in the map again. Its submap directory is kept: it can be added again. On the
  five drives, removing the 1.9 km drive of 11-05 (90 submaps, 95 loops) took 69 s, and the map
  was the same, byte for byte, as one written whole. A frozen session cannot be removed.
- **A reference map** (`reference <map_dir>`, before the first drive): a finalized map that the
  database did not build, e.g. the area's Autoware tile map (in the same map frame), which has no
  submaps to find loops to. Each added drive's submaps are aligned to it (`MapMatcher`: each
  submap's points to the distributions of the map within 80 m, P3's search and verification, in
  the path's order, each from the correction of the one before) at each round of the loops, and
  held there by robust priors (`matches.csv`); the GNSS offset is estimated against it as against
  a frozen map. The database writes no tile that the reference map has, only those beyond it.

```bash
# each drive: its submaps (autoware_mapping), then
./autoware_map_database <database_dir> add <output_dir>/submaps name=2026-08-25 dataset=<dataset_dir> \
  scans=dense bias_mean=0,0,36.3 backend=cuda
./autoware_map_database <database_dir> optimize   # all of it, when wanted (the GNSS offset kept)
./autoware_map_database <database_dir> freeze   # finalize: what is added later extends it
./autoware_map_database <database_dir> freeze update=true   # and update it with the drives since
./autoware_map_database <database_dir> remove 2026-08-25   # a draft taken out again

# or extend an existing map: set it before the first drive
./autoware_map_database <database_dir> reference <autoware_map_dir>
```

`preview [voxel=0.5]` writes the map, the reference map and the voxels the drives saw through,
thinned to one point per voxel, for a viewer (`preview/*.bin`, float32 x, y, z from
`map_origin.csv`). `add` also writes each keyframe's error against the drive's localization
(`sessions/<name>/localization_errors.csv`). The [GUI](../amcl_3d_mapping_gui/README.md) runs all
of this.

Layout of the database: see `MapDatabase`; the submap directories stay where they are, recorded
relative to the database: keep them beside it (e.g. in it), and move or back up the whole folder.
The database cannot be optimized or extended without them (the tile map alone has lost which
submap each point came from); the bags and the datasets are needed only to add a drive.

### Results (P6)

**KITTI 00, four sessions** (the drive's submaps cut in four by a script outside the repository,
each but the first moved 5 m and 5 deg about its start, no GNSS), added one by one:

| added | its loops (to other sessions) | submaps optimized | loop search | map |
|---|---|---|---|---|
| session 0 | 0 | 45 of 45 | 0 s | 307 tiles |
| session 1 | 10 (10) | 90 of 90 | 22 s | 439 tiles |
| session 2 | 20 (20) | 135 of 135 | 27 s | 584 tiles |
| session 3 | 20 (20) | 180 of 180 | 21 s | 682 tiles |

Aligned ATE of the keyframes 0.788 m, against 0.786 m with the whole drive at once (P3); 48 of
the 50 loops inliers. The drive is within 500 m, so every add optimizes all of it; `optimize`
afterwards gives the same.

**The two X2 drives with every sensor** (08-25 Odaiba, 6.8 km; 11-17, 1.9 km around Odaiba, 0.2
km of it over the first drive's road), with GNSS, gravity and the dense scans:

| added | loops (to the other) | submaps optimized | its keyframes against its localization (horizontal / vertical median) | seen through | tiles rewritten |
|---|---|---|---|---|---|
| 08-25 | 1 (0) | 331 of 331 | 0.88 / 1.07 m | 3.2 M voxels, 523 s | 1654 |
| 11-17 | 10 (10) | 190 of 423 | 0.82 / 0.82 m | 0.24 M voxels, 117 s | 985 of 2210 |

- The second drive was aligned to the first through the 0.2 km they share, and only the part of
  the first within 500 m of it was optimized and rewritten.
- The tiles left as they were differ from the whole map written again by the submaps' moves
  below the 2 cm threshold: 159 tiles, their points 7 mm apart at the median (18 mm at most).
- What the scans saw through, by height above the ground (a sample of the tiles; the November
  drive alone with P5 for comparison): the vehicles' height is taken most, as expected, more on
  the Odaiba drive (expressway and tunnel traffic).

| | ground (< 0.3 m) | 0.3-3 m | above 3 m | all |
|---|---|---|---|---|
| the database (both drives) | 3.2 % | 30.9 % | 8.8 % | 17.3 % |
| November drive alone (P5) | 2.6 % | 18.9 % | 7.9 % | 10.0 % |

- The removals take 1.8 GB at most (region 500 m), the time of P5 per keyframe (0.09 s for the
  Odaiba drive's dense scans).

**Five X2 drives** (08-25 Odaiba 7.3 km; 11-05 1.9 km; 11-24 13:38, 13:49, 14:27, consecutive,
3.0, 10.0 and 8.0 km; about 30 km, 10 km of them over another drive's road), each from its bag's
first scan, added in that order with `bias_mean=0,0,36.3` (the GNSS heights against the
localization: 35.4-37.4 m per drive):

| added | loops to the others | submaps optimized | against its localization (horizontal / vertical median) | seen through | time, peak memory |
|---|---|---|---|---|---|
| 08-25 | 0 | 331 of 331 | 0.88 / 1.17 m | 3.2 M voxels | 524 s, 1.8 GB |
| 11-05 | 8 | 188 of 421 | 0.72 / 1.42 m | 0.6 M | 285 s, 2.4 GB |
| 11-24 13:38 | 9 | 316 of 565 | 1.74 / 0.54 m | 1.1 M | 471 s, 2.8 GB |
| 11-24 13:49 | 98 | 746 of 1049 | 1.47 / 0.87 m | 5.2 M | 1553 s, 7.2 GB |
| 11-24 14:27 | 251 (7 rejected) | 992 of 1437 | 1.03 / 0.78 m | 7.1 M | 1832 s, 7.8 GB |

- Against the localization the error is the GNSS's: its positions are 0.6-1.5 m off the
  localization per drive (median), and the November drives' localization ran on another
  Autoware map than the August one.
- The drives agree with one another where they meet: the optimized poses against the loops'
  alignments, median 1-10 mm and 0.00-0.03 deg per pair of drives, 90 % within 2.2 cm.
- The peak memory was the loop detection's: it keeps 256 submaps prepared (`cache_size`), which
  the drives that meet others fill, and it was kept through the removals. Freed before them, and
  a submap's points kept once in single precision (as stored; both copies were in double), adding
  14:27 to the four others peaks at 2.75 GB instead of 5.86 GB (memory returned to the system at
  once, `GLIBC_TUNABLES=glibc.malloc.trim_threshold=0:glibc.malloc.mmap_threshold=131072`, to
  tell the steps apart; 7.8 GB above was with the default allocator), with the same loops and
  removals: the loop detection 2.7 GB, the removals 2.1-2.3 GB (region 500 m).
- The removals stay on disk (`removed.bin`, 12 bytes per voxel, grouped by the submap they are
  anchored to, 195 MB for the five drives) and are read only for the tiles to write: the groups
  within their radius of a tile. Opening the five drives' database took 13 s and 2.5 GB with the
  removals read into memory (as text); it takes 0.08 s and 17 MB. Adding 14:27 peaks at 3.1 GB
  with the default allocator (7.8 GB before), the same map written (2423 tiles, 54 227 994
  points).

**A reference map** (the area's Autoware map, 12 193 tiles of 20 m): the 14:27 drive (388
submaps) added to an empty database with it, against the drive's localization (on that map):

| | horizontal median | vertical median | submaps aligned (inliers) | matching |
|---|---|---|---|---|
| without it (the drive alone, its GNSS) | 1.295 m | 0.619 m | — | — |
| with it | **0.075 m** | **0.061 m** | 361 (354) | 215 s |
| with it, the GNSS heights raised by 1 m | **0.075 m** | **0.060 m** | 361 (354) | 216 s |

**Updating a finalized map**: the four drives frozen and the fifth added as above, `freeze
update=true` rewrote the 2007 of the 5260 frozen tiles that the fifth drive reaches, in 33 s and
0.13 GB; again, nothing (the fifth is frozen now).

The raised GNSS moved the offset's estimate by 1.00 m (1.229 to 2.228 m) and the map not at all.
The search only for the first submap of a run of matches took the matching from 556 s (CUDA; 617 s
on the CPU) to 215 s, with more matches (347, 269 inliers before: the search let some submaps
jump to a wrong fit). 0.3 GB at most; the database wrote 212 tiles, all beyond the reference map.

**Drives that cannot be added yet**: the four other November bags (11-05, 11-06, 11-10, 11-12)
recorded no LiDAR packets, IMU, GNSS or localization input; only the localization's output, the
wheel speed, the obstacle segmentation's points and the cameras.

**Limits**:

- The held part does not move when a session is added: a long drive without GNSS whose loops
  close a large cycle needs `optimize` to spread the correction.
- Writing every tile (the first write, or after `optimize` moved every submap) reads every
  session's removals near the tiles at once: the voxels of the whole map in memory.
- Sessions are only added (none removed or replaced).
- A reference map is set before the first drive: the drives of a database are not aligned to one
  set later. The reference map itself is not updated by the database (its tiles are not
  rewritten): the update of an existing map is P4's (below).
- A match to the reference map is confirmed without the search if the submap before matched and
  it converges within 0.5 m of that one's correction: the odometry between consecutive submaps
  must be right to the alignment's reach (about 0.25 m against flat ground), which a jump of the
  odometry would break.

## Update of an existing map (P4)

An existing map, e.g. Autoware's, that this package did not build (no submaps of its drives, so
not a database of P6), updated with a new drive through it: the drive's submaps (P1) are held to
the map, the scans at the keyframes show what changed, and the tiles that changed are rewritten.
A map of P6 is updated by adding the drive instead.

```
submaps (P1) ──> map matches ──> optimizeSubmaps (odometry, gravity, matches as robust priors)
                   ^   (repeat while they change)  │
                   └───────────────────────────────┤
                                                   v
   keyframes moved with their submaps ──> MapChangeDetector (rays of the scans) ──> updateTileMap
```

- **Map matches** ([`MapMatcher`](../amcl_3d_mapping/include/amcl_3d_mapping/map_matching.hpp)):
  each submap aligned to the map's points within 80 m of its origin by the loop closure's
  `SubmapAligner` (the map frame is gravity aligned: no levelling). In the order of the path,
  each submap starts from its pose corrected as the last match corrected its own: consecutive
  submaps share the odometry's drift, so each starts within centimetres however far the drift has
  gone (15 m on the drive below: 48 of 92 submaps matched from the odometry's poses, all 92 this
  way, and in half the time). The global search runs only for the first submap of a run of
  matches (P6's reference map: 556 to 215 s); the drive below was matched with it for every
  submap, before. The tiles stay loaded while consecutive submaps use them.
- **Graph**: the matches are robust priors on the submap poses (`PoseGraph::addPrior(...,
  robust)`), weighted by graduated non-convexity as GNSS and loops: where the place changed, the
  match keeps fewer points or fails, and the odometry bridges. The map defines the frame (no
  anchor). GNSS is needed when the odometry starts far from the map (the first submap is
  searched within 15 m and 3 m in height; an odometry started before the localization was
  initialized is off by much more).
- **Only the submaps held to the map** (a match within 0.3 m and 0.01 rad of the optimized pose)
  give the rays: the others rest on the odometry alone. With none, the map is not updated (an
  error): a drive off the map would write its points where they are not.
- **Changes** ([`MapChangeDetector`](../amcl_3d_mapping/include/amcl_3d_mapping/map_change.hpp),
  P5's, with the voxels added too), 0.5 m voxels, region by region:
  - a map voxel is removed if at least 3 scans saw it, none hit it, and no neighbour is
    unobserved space (the erosion: without it, 380 000 ground points of the drive below were
    removed);
  - a voxel away from the map (more than a voxel from it: the alignment's error) is added if at
    least 3 scans hit it and at least half of the scans that saw it: what moved through (traffic,
    people) is seen through afterwards;
- **Tiles** (`updateTileMap`): a tile with at least 20 changed voxels gets the points of its
  removed voxels dropped and the added points (0.2 m centroids) inserted; the other tiles are
  copied, so the output is a complete map; `changes.csv` lists the rewritten tiles.
- **Scans**: the raw sweeps (`scans=raw`), as for the moving objects (P5): with Autoware's
  1500-point scans a tree's crown got no hit and was removed.

```bash
./autoware_mapping <dataset_dir> <output_dir> scans=scans backend=cuda map=false
./autoware_map_optimization <dataset_dir> <output_dir>/submaps <update_dir> \
  reference_map=<autoware_map_dir> gnss=false scans=raw backend=cuda
# <update_dir>/map: the updated map; <update_dir>/map/changes.csv
# with GNSS when the odometry starts far from the map: gnss=true height=geoid bias_sigma=10,10,10
```

### Results (P4)

A drive of 1.9 km in November (`2026-11-17`, 3605 scans, 92 submaps) against the Autoware map of
the area (36 052 tiles), on an RTX 4090 and 20 threads:

| keyframes against the bag's localization | horizontal median / p95 / max | vertical median / max |
|---|---|---|
| odometry (P1) | 0.94 / 13.0 / 14.2 m | 3.2 / 11.8 m |
| matched to the map | **0.06 / 0.18 / 0.28 m** | **0.08 / 0.19 m** |

- All 92 submaps matched and kept as inliers. 108 s in all: 57 s the matches (0.55 s per submap
  in the first round, the global search's check included; 0.05 s once verified), 51 s the
  changes over 1542 keyframes of raw sweeps; 0.9 GB at the peak. Region by region: 0.83 GB at
  500 m regions (57 s the changes), 0.49 GB at 100 m (84 s), the same changed tiles.
- Changes found: 17 000 voxels removed (72 000 points, 0.6 % of the map near the drive) and
  24 000 added (138 000 points), in 360 tiles. The removed ones are mostly the outer crowns of
  roadside trees and the tops of hedges, the trunks and branches kept: the trees in November
  against a map from an earlier season, or pruned.
- The localizer on the updated map: horizontal RMSE 0.071 m against 0.074 m on the original
  (`autoware_evaluation`, the same drive).

That drive's data is gone. The 14:27 drive of 2026-11-24 (388 submaps, against the area's map of
12 193 tiles, Autoware's scans: the dataset has no raw sweeps), with the search only for the
first submap of a run of matches and the rays only of the submaps held to the map:

- Without GNSS: its odometry started 140 m off in height (before the localization was
  initialized); no submap matched, and the update stopped with an error. Before that rule, it
  wrote a million points of the drive, 140 m off, into 1589 tiles.
- With GNSS (`height=geoid`, the offset free): 362 submaps matched (355 inliers); the keyframes
  0.074 m horizontally and 0.062 m vertically (medians) from the localization (p95 0.355 /
  0.143 m). The 6027 keyframes of the 355 held submaps found 33 000 voxels removed and 35 000
  added: 850 of 12 206 tiles updated (13 new). 190 s, 0.46 GB.

**Synthetic changes**, to have a ground truth: in a copy of the map along the drive, 15 objects
deleted (their points above 0.3 m in 4 x 4 m columns, 5-25 m from the road; 28 000 points) and
8 boxes inserted (2 x 2 x 2.5 m surfaces, 4-12 m from the road, in free space), all 4 m or more
from what the drive itself shows changed (a box put where a vehicle is parked now must stay).
[`synthetic_map_changes.py`](../amcl_3d_mapping/tools/synthetic_map_changes.py) makes and scores
them.

| | result |
|---|---|
| deleted objects restored (points within 0.3 m of an added point) | 45 % (13-60 % per object) |
| inserted boxes removed | 51 % of the points; 72 % above their lowest 0.8 m |
| other points of the map removed | 0.62 % (the real changes above) |

- What stays of a box is its bottom (it shares voxels with the ground, which is hit) and its top
  where nothing behind it at that height is in range (unobserved above it). Removing next to hit
  map voxels too took 71 % of the boxes but 4.6 % of the rest of the map (where the ground fills
  two voxel layers, the upper one goes).
- Restoring needs the object's surfaces seen by 3 scans, more than a voxel from what remains, and
  hit by half the scans that saw them: without the last condition 64 % came back, but four times
  as many voxels were added (traffic and people).

## Map quality

`map_quality` measures how sharp a map is without a ground truth
([`measureMapQuality`](../amcl_3d_mapping/include/amcl_3d_mapping/map_quality.hpp)): the map's
points in 1 m voxels; a voxel whose points lie on a plane (the smallest eigenvalue under 0.3 of
the middle one, spread over 0.15 m) is a surface, and its thickness is the 5th to 95th percentile
of the points' distances to the plane. A wall seen from poses that disagree is thicker: walls
(|normal z| < 0.2) measure the error across them, the ground (> 0.9) the error in height. The
idea is ain_slam's (github.com/RyuYamamoto/ain_slam: the thickness of hand-picked wall panels);
here every surface voxel counts, so no panel is picked.

```bash
map_quality <map_database>        # per drive too, and the offsets between drives
map_quality <submap_dir> [poses=<id,x,y,z,qx,qy,qz,qw csv>]
map_quality <tile_map_dir>        # e.g. Autoware's
```

With a map database, each drive's points are also measured alone, and where two drives saw the
same surface the distance between their two planes (along the voxel's normal) is their offset: a
drive that does not fit the others shows there. The map is measured in 50 m columns through a file
per column, so the memory is bounded by a column. The submaps' points are their 0.2 m voxel
centroids, moving objects included; the values compare maps built the same way (the same scans
and submaps, different poses), not maps of different densities.

The five drives of the database of P6: walls 0.19 m, ground 0.19 m in the
median; between two drives, 0.01-0.03 m in the median (53 s, 1.9 GB).

## A handheld LiDAR: Newer College

The Newer College dataset (2020: an Ouster OS1-64 and its IMU carried by hand at about 1 m/s;
CC BY-NC-SA 4.0, non-commercial) has a ground truth from a survey; ain_slam reports its LiDAR-IMU
odometry against FAST-LIO and DLIO on sequences 01 (1.6 km around a college, 1530 s) and 06 (the
device spun by hand, up to 3.5 rad/s).

```bash
extract_newer_college.py <sequence_dir> <dataset_dir>   # raw format or rosbag; the ground truth in the LiDAR frame
newer_college_mapping <dataset_dir> <output_dir> threads=16
newer_college_errors.py <dataset_dir>/ground_truth.csv ours=<output_dir>/scans_loops.csv --revisits
newer_college_mapping <dataset_dir> <map_dir> poses=<another trajectory>   # its map, for map_quality
```

`newer_college_mapping` is the pipeline without wheel speed: the gyro's rotation and the last
velocity predict each scan, and deskew it (its points' times) to its middle. To its start, the
velocity estimated from the last scans fed back on itself (the shift a velocity error makes is as
large as the error it causes next: the estimated speed grew to 3 m/s) and the odometry diverged; at
the middle an error stretches the scan but does not shift it. On 06, deskewing cut the ATE from
198 to 99 mm.

ain_lio was run on the same scans (its standalone library, its sample configuration, every scan
fed as fast as it went; 15290 poses on 01 and 1189 on 06, as ain_slam reports), with and without
its voxel history (`voxel_history_capacity` 4194304), and every trajectory was scored by
`newer_college_errors.py` against the ground truth at its own stamps. The map columns are
`map_quality` of each trajectory's map, built by `newer_college_mapping poses=` from the same
scans.

| 01 | ATE | RPE 1 s | RPE 10 m | revisits | walls | ground |
|---|---|---|---|---|---|---|
| ain_lio | 617 mm | 66 mm | 205 mm | 1084 mm | 0.33 m | 0.22 m |
| ain_lio, voxel history | 400 mm | 66 mm | 205 mm | 325 mm | 0.31 m | 0.11 m |
| amcl_3d_mapping odometry | 464 mm | 53 mm | 194 mm | 681 mm | 0.25 m | 0.13 m |
| amcl_3d_mapping + loops (36) | **339 mm** | 53 mm | 194 mm | 340 mm | **0.18 m** | **0.07 m** |

| 06 | ATE | RPE 1 s | RPE 10 m |
|---|---|---|---|
| ain_lio | 106 mm | 185 mm | 165 mm |
| amcl_3d_mapping odometry | 99 mm | 173 mm | 173 mm |

- ain_slam reports 588 mm and 366 mm (01, without and with its history) and 85 mm (06) on its
  common timestamps; here the same runs score 617, 400 and 106 mm: the scoring differs a little,
  the order is the same.
- The odometry alone is better than ain_lio without its history on 01 and as good on 06; with
  the loops, the map is the sharpest. ain_lio's history (the first observation of a place kept)
  helps its revisits, where the odometry here has only the loops.
- The walls and the ground follow the ATE and the revisits: the metric ranks the trajectories as
  the ground truth does. The ground truth's own map is not sharper (walls 0.34 m): its attitude
  is not that precise from scan to scan, so it is not a floor for the metric.
- ain_slam's SLAM (`ain_slam_3d`, its loop closure) runs as a ROS node and was not run here.
- 5.8 ms per scan here (the odometry, 16 threads, the CPU); the loops took 6 s.
