# amcl_3d_mapping_gui

A desktop tool for [the mapping](../docs/mapping.md): a map database's drives and its map in 3D,
and the steps that build it, without the tools' command lines. It is a [Godot 4](https://godotengine.org)
project (GDScript only, no add-on) that runs `amcl_3d_mapping`'s tools as processes and reads the
database's files; it computes nothing itself. Not a ROS package.

## Run

Needs Godot 4.8 or later (the standard build, one binary:
[download](https://godotengine.org/download/linux/)), the mapping tools built
(`colcon build --packages-up-to amcl_3d_mapping`, or the CMake build), and, to add drives, an
Autoware workspace (its `install/setup.bash`: the datasets read Autoware's messages, the dense scans
run its sensing).

```bash
godot --path amcl_3d_mapping_gui    # or open project.godot in the editor and press F5
```

The first time, check **Settings**: the paths found are the repository (from where the project
is), the tools (`<workspace>/install/amcl_3d_mapping/lib/amcl_3d_mapping`) and Autoware's setup.
Set the sensing map (any Autoware map: the sensing launch loads one) and the vehicle. The settings
are kept in Godot's user directory (`~/.local/share/godot/app_userdata/amcl_3d mapping/`).

## Use

- **Open database…**: a database directory, or an empty one to start a map.
- **Reference map…** (before the first drive): an existing Autoware tile map to extend; the drives
  are aligned to it and only the tiles beyond it are written.
- **Add a drive…**: a rosbag, its name (from the bag's date by default) and the vehicle id (its
  sensors' calibration). It queues the steps: the dataset (`extract_autoware_dataset.py`), the
  dense scans (`autoware_dense_scans.py`: real time, as long as the drive), the submaps
  (`autoware_mapping`), then `autoware_map_database add` (the loops to the other drives, the GNSS)
  and the view's points. The drive's files go to `<database>/drives/<name>/` unless set; a step
  done before (a marker file) is skipped, so a drive that failed is resumed by adding it again.
  *Advanced*: the GNSS heights (geoid by default) and offset, start and duration in the bag.
- **Optimize all**, **Write the map**, **Freeze**, **Freeze + update**: `autoware_map_database`'s
  `optimize`, `map`, `freeze` and `freeze update=true` (see [many drives](../docs/mapping.md#many-drives-p6)).
- **Jobs**: one at a time, in order; each one's output, progress and time, and its log in
  `<database>/logs/`. A job that fails cancels those queued after it. **Cancel** sends SIGINT to
  the job's processes (SIGKILL after 30 s).

The 3D view shows the map (`autoware_map_database preview`: one point per 0.5 m voxel), the
reference map, each drive's path (its keyframes, coloured per drive or by its error against the
bag's localization), the loops (yellow across drives), what the drives saw through (removed), and
the frozen and reference tiles. Drag to orbit, right- or shift-drag to pan, wheel to zoom; click a
path to select its drive, double-click to centre there.
