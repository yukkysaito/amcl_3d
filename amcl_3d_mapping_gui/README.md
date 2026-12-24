# amcl_3d_mapping_gui

A desktop tool for [the mapping](../docs/mapping.md): a map database's drives and its map in 3D,
and the steps that build it, without the tools' command lines. It is a [Godot 4](https://godotengine.org)
project (GDScript only, no add-on) that runs `amcl_3d_mapping`'s tools as processes and reads the
database's files; it computes nothing itself. It is installed with colcon like the other packages
(the project and the command that runs it; nothing is compiled).

## Run

```bash
colcon build --packages-up-to amcl_3d_mapping_gui --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run amcl_3d_mapping_gui mapping_gui
```

It needs Godot 4.8 or later: `$GODOT`, `godot` or `godot4` on the PATH, or else, after asking, the
official build downloaded (checked against its SHA-512) to `~/.local/share/amcl_3d_mapping_gui/`.
The first run prepares the project (a few seconds). To add drives it also needs an Autoware
workspace (its `install/setup.bash`: the datasets read Autoware's messages, the dense scans run its
sensing). From the source, `amcl_3d_mapping_gui/mapping_gui` does the same, or open
`project.godot` in the Godot editor.

**Settings** asks for two places, each shown found or not: the colcon workspace where amcl_3d is
built (given by `ros2 run`), and an Autoware workspace (only to add drives, found by itself when it
lies next to this repository); a bar at the top says what is missing. The vehicle and sensor models are
the defaults of a new drive; the rest is under *Advanced*. The settings are kept in Godot's user
directory (`~/.local/share/godot/app_userdata/amcl_3d mapping/`).

## Use

The left side is the map and what to do; the right side only shows it (the view) and the jobs
that the steps run.

A map's drives are in one of two states, the same colour everywhere (list, view):

- **Finalized** (blue): fixed. The drives added later are joined to them; their area of the map
  is not rewritten.
- **Draft** (orange): added since. Each new drive is adjusted with its neighbours as it is added,
  so a draft can still move a little.

The steps, top to bottom:

1. **Add drives…**: a rosbag, or a folder of them. The bags are listed by their times, each
   with a name from its date (editable); those the map already has (by name or by time) are left
   out. With the vehicle id (its sensors' calibration), each drive runs, as jobs: the dataset
   (`extract_autoware_dataset.py`), the dense scans (`autoware_dense_scans.py`: as long as the
   drive), the submaps (`autoware_mapping`), then joins it to the map (`autoware_map_database
   add`: the loops to the other drives, the GNSS) as a draft. A drive's files go to
   `<map>/drives/<name>/`; a step done before is skipped, so a drive that failed is resumed by
   adding it again, and a drive that fails does not stop the next ones. *Advanced*: the GNSS
   heights, the GNSS offset (set by the first drive, then the map's), the part of one bag.
2. **Re-adjust the drafts together** (optional, `optimize`): after adding several drives, all the
   drafts adjusted again as one. The finalized part does not move.
3. **Finalize the drafts…** (`freeze`): fixes the drafts where they are. With *also update the
   finalized area* (`freeze update=true`), the finalized tiles that they reach are rewritten with
   what they saw (a building gone, a new wall); without it, the finalized area stays as it was.
   The drafts off from their bags' localization by more than 0.5 m (medians) are listed first.

A draft that went wrong is taken out with **Remove this drive…** under its details (`remove`):
the other drafts are adjusted again without it and the map rewritten; its files are kept, so it
can be added again.

**Start from an existing map…** (only before the first drive, `reference`): an Autoware map to
extend; the drives are aligned to it and only what lies beyond it is written.

The map's tiles and the view's points are written after each step by themselves; the map for
Autoware (`<map>/map`, its `pointcloud_map`) is shown under the map's state, with a button to its
folder. The jobs run one at a time, in order, in the bar under the view (**Output** shows their
list and output); each one's log is kept in `<map>/logs/`. A job that fails cancels the next steps
of its drive. **Stop** sends SIGINT to the job's processes (SIGKILL after 30 s); closing the
window while jobs run asks to stop them first.

The view shows the map (one point per 0.5 m), the base map, each drive's path (coloured by its
state, per drive, or by its error against the bag's localization), the loops (yellow across
drives), the points removed as moving objects, the finalized and base map areas, and a grid, with
a scale bar and a compass (**Layers** lists what to show). It starts
from above, north up, and is moved as a map: drag to move it (the point under the cursor follows
it), right-drag (or ctrl-drag) to turn and tilt it, wheel to zoom at the cursor; **Top view** goes
back to above, **Fit all** shows everything. Click a path to select its drive, double-click to
centre there.

The interface is in English or Japanese (**Settings**, *Language*; by default the system's).
