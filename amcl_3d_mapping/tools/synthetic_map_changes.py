#!/usr/bin/env python3
"""Synthetic changes to an Autoware map along a dataset's route, to measure a map update.

  synthetic_map_changes.py make <map_dir> <dataset_dir> <out_dir> [<real_update_dir>]
      writes <out_dir>/original (the tiles within 100 m of the route), <out_dir>/changed (objects
      deleted, boxes inserted) and <out_dir>/changes.npz (the deleted points, the inserted
      points). With <real_update_dir> (the update of <out_dir>/original), the sites keep 4 m
      away from what really changed (a box put where a vehicle is parked now must stay).
  synthetic_map_changes.py score <out_dir> <updated_map_dir>
"""
import glob, os, sys
import numpy as np
from scipy.spatial import cKDTree

def read_pcd(path):
    with open(path, 'rb') as f:
        h = {}
        while True:
            line = f.readline().decode().strip()
            k = line.split(' ')[0]; h[k] = line.split(' ')[1:]
            if k == 'DATA': break
        n = int(h['POINTS'][0]); fields = h['FIELDS']; sizes = [int(x) for x in h['SIZE']]
        dt = np.dtype([(fields[i], '<f%d' % sizes[i]) for i in range(len(fields))])
        d = np.frombuffer(f.read(n * dt.itemsize), dtype=dt)
        return np.stack([d['x'], d['y'], d['z']], 1).astype(np.float64)

def write_pcd(path, p):
    p = np.asarray(p, dtype=np.float32)
    with open(path, 'wb') as f:
        f.write(('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n'
                 'TYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\n'
                 'DATA binary\n' % (len(p), len(p))).encode())
        f.write(p.tobytes())

def read_tiles(map_dir):
    tiles = {}
    for line in open(map_dir + '/pointcloud_map_metadata.yaml'):
        if line.startswith('x_res') or line.startswith('y_res') or ':' not in line: continue
        name, v = line.split(':', 1)
        x, y = [float(a) for a in v.strip().strip('[]').split(',')]
        tiles[name.strip()] = (x, y)
    return tiles

def write_map(out, tiles, points):
    os.makedirs(out + '/pointcloud_map.pcd', exist_ok=True)
    with open(out + '/pointcloud_map_metadata.yaml', 'w') as f:
        f.write('x_resolution: 20\ny_resolution: 20\n')
        for name, (x, y) in tiles.items():
            write_pcd(out + '/pointcloud_map.pcd/' + name, points[name])
            f.write('%s: [%d, %d]\n' % (name, x, y))

def route(dataset):
    gt = np.concatenate([np.loadtxt(f, delimiter=',') for f in sorted(glob.glob(dataset + '/gt_*.csv'))])
    return gt[::20, 1:4]

def real_changes(original, updated):
    """Points added or removed by the update of the original map."""
    changed = []
    for n in read_tiles(original):
        a = read_pcd(original + '/pointcloud_map.pcd/' + n); b = read_pcd(updated + '/pointcloud_map.pcd/' + n)
        if len(a) == len(b) and np.array_equal(a, b): continue
        if len(a) and len(b):
            changed.append(a[cKDTree(b).query(a)[0] > 0.01]); changed.append(b[cKDTree(a).query(b)[0] > 0.01])
        else:
            changed += [a, b]
    return np.concatenate(changed) if changed else np.zeros((0, 3))

def make(map_dir, dataset, out, real_update=None):
    rng = np.random.default_rng(3)
    path = route(dataset)
    tree = cKDTree(path[:, :2])
    tiles = {n: c for n, c in read_tiles(map_dir).items()
             if tree.query(np.array(c) + 10)[0] < 100}
    points = {n: read_pcd(map_dir + '/pointcloud_map.pcd/' + n) for n in tiles}
    if not os.path.exists(out + '/original'):
        write_map(out + '/original', tiles, points)
    real = real_changes(out + '/original', real_update) if real_update else np.zeros((0, 3))
    real = cKDTree(real[:, :2]) if len(real) else None
    def clear(center):
        return real is None or not real.query_ball_point(center, 4.0)
    allp = np.concatenate(list(points.values()))
    owner = np.concatenate([[n] * len(points[n]) for n in tiles])
    d, i = tree.query(allp[:, :2])
    above = allp[:, 2] - path[i, 2]  # height above the route nearby
    keep = np.ones(len(allp), bool)
    # deletions: objects 5-25 m from the route, 0.5-6 m high, a 4 x 4 m column above 0.3 m
    deleted = []
    candidates = np.where((d > 5) & (d < 25) & (above > 0.5) & (above < 6))[0]
    rng.shuffle(candidates)
    centers = []
    for c in candidates:
        center = allp[c, :2]
        if any(np.linalg.norm(center - o) < 40 for o in centers) or not clear(center): continue
        box = (np.abs(allp[:, 0] - center[0]) < 2) & (np.abs(allp[:, 1] - center[1]) < 2) & (above > 0.3)
        if box.sum() < 300: continue
        deleted.append(allp[box]); keep &= ~box; centers.append(center)
        if len(centers) == 15: break
    # insertions: 2 x 2 x 2.5 m boxes (surface every 0.1 m) 4-12 m from the route, in free space
    occupied = cKDTree(allp[above > 0.3][:, :2])
    inserted = []
    placed = []
    for k in rng.permutation(len(path)):
        offset = rng.uniform(4, 12) * rng.choice([-1, 1])
        j = min(k + 1, len(path) - 1)
        t = path[j, :2] - path[max(k - 1, 0), :2]
        if np.linalg.norm(t) < 1e-3: continue
        n = np.array([-t[1], t[0]]) / np.linalg.norm(t)
        center = path[k, :2] + offset * n
        if occupied.query_ball_point(center, 2.5) or tree.query(center)[0] < 3.5 or not clear(center): continue
        if any(np.linalg.norm(center - o) < 40 for o in placed + centers): continue
        g = np.arange(-1, 1.0001, 0.1); h = np.arange(0, 2.5001, 0.1)
        faces = []
        for a in g:
            for z in h:
                faces += [(a, -1, z), (a, 1, z), (-1, a, z), (1, a, z)]
        for a in g:
            for b in g:
                faces.append((a, b, 2.5))
        box = np.array(faces) + [center[0], center[1], path[k, 2] - 0.3]
        inserted.append(box); placed.append(center)
        if len(placed) == 15: break
    changed = {n: allp[keep & (owner == n)] for n in tiles}
    corner = {n: np.array(c) for n, c in tiles.items()}
    for box in inserted:
        c = box[:, :2].mean(0)
        name = min(tiles, key=lambda n: np.abs(corner[n] + 10 - c).max())
        changed[name] = np.concatenate([changed[name], box])
    write_map(out + '/changed', tiles, changed)
    np.savez(out + '/changes.npz', deleted=np.concatenate(deleted), inserted=np.concatenate(inserted),
             deleted_sites=np.array(centers), inserted_sites=np.array(placed))
    print('tiles', len(tiles), 'deleted objects', len(deleted), np.concatenate(deleted).shape[0], 'points;',
          'inserted boxes', len(inserted))

def score(out, updated):
    c = np.load(out + '/changes.npz')
    tiles = read_tiles(updated)
    up = np.concatenate([read_pcd(updated + '/pointcloud_map.pcd/' + n) for n in tiles])
    orig = np.concatenate([read_pcd(out + '/original/pointcloud_map.pcd/' + n) for n in read_tiles(out + '/original')])
    t_up = cKDTree(up)
    restored = t_up.query(c['deleted'])[0] < 0.3
    remaining = t_up.query(c['inserted'])[0] < 0.01
    # per site
    def site_of(points, sites):
        return cKDTree(sites).query(points[:, :2])[1]
    def per_site(points, sites, mask):
        s = site_of(points, sites)
        return [mask[s == k].mean() for k in range(len(sites))]
    def above_base(points, sites, height):
        """Whether each point lies above its site's lowest point by `height`."""
        s = site_of(points, sites)
        base = np.array([points[s == k][:, 2].min() for k in range(len(sites))])
        return points[:, 2] > base[s] + height
    print('deleted objects restored: %.1f %% of the points' % (100 * restored.mean()),
          ' per object', np.round(per_site(c['deleted'], c['deleted_sites'], restored), 2))
    print('inserted boxes removed:   %.1f %% of the points' % (100 * (1 - remaining.mean())),
          ' per box', np.round(1 - np.array(per_site(c['inserted'], c['inserted_sites'], remaining)), 2))
    # above their lowest 0.8 m (the bottom shares the voxels next to the ground's)
    high = above_base(c['inserted'], c['inserted_sites'], 0.8)
    print('  of them above 0.8 m:    %.1f %%' % (100 * (1 - remaining[high].mean())))
    high = above_base(c['deleted'], c['deleted_sites'], 0.8)
    print('deleted objects above their lowest 0.8 m restored: %.1f %%' % (100 * restored[high].mean()))
    # the rest of the map: original points gone away from the synthetic sites
    sites = np.concatenate([c['deleted_sites'], c['inserted_sites']])
    away = cKDTree(sites).query(orig[:, :2])[0] > 5
    gone = t_up.query(orig[away])[0] > 0.01
    print('elsewhere: %d of %d original points removed (%.2f %%)' % (gone.sum(), away.sum(), 100 * gone.mean()))

if __name__ == '__main__':
    if sys.argv[1] == 'make': make(*sys.argv[2:6])
    else: score(*sys.argv[2:4])
