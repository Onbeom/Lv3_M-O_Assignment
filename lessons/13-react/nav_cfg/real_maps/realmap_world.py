#!/usr/bin/env python3
"""14번 A — p3 SLAM map derivative -> .02 m simulation world (non-ROS, nominal). Lv3 L3-45 Q3, L3-47.

Input:  artifacts/p3_maps_v1/p3_{A,B,C}.{pgm,yaml} (image SHA checked against its manifest),
        nav_cfg/real_maps/p3_layout_nominal_v1.json (nominal bins, tape zones, start, map->layout fits).
Output: a NEW folder per map: world.pgm / world.yaml (Nav2 trinary, .02 m, same origin as the source map),
        collision_grid.npy (bool, ROS bottom-left row order), manifest.json.

Rules (all conservative):
- A .02 cell is blocked if it overlaps (positive length on both axes) any source 5 cm cell that is occupied OR unknown,
  or lies (partly) outside the source raster.
- Bins: the three bins (used_xy .196 x .246, body .195 m tall > lidar plane .132 -> visible to lidar) are placed by the
  INVERSE of the nominal layout fit. Every .02 cell whose square touches the bin rectangle is blocked. The p3 rasters
  contain no bin of their own; these positions are NOMINAL. Lv3 L3-47: any D5 / docking result from this world must
  carry "bin 명목 위치" and is not strict-reach evidence.
- Tape zones are floor marks only (not visible to lidar): manifest only, never in the grid.
Nothing here is measured. Status label is always "nominal".
"""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
MAPS_DIR = REPO / 'artifacts' / 'p3_maps_v1'
LAYOUT = HERE / 'p3_layout_nominal_v1.json'
sys.path.insert(0, str(HERE.parent / 'compare_dwb_rpp'))
import compare_map as CM  # noqa: E402  (clearance(), FOOTPRINT; unchanged)

RES = .02
EPS = 1e-9
FREE_THRESH = .19          # p3_maps_v1 derivative (prepare.py), checked below
OCC_THRESH = .65


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def to_layout(xy, fit):
    return np.asarray(xy, float) @ rot(math.radians(fit['deg'])).T + [fit['dx'], fit['dy']]


def to_map(xy, fit):
    """Inverse of layout_xy = R(deg) @ map_xy + [dx, dy] (same as se2_fixture_v2.to_map)."""
    return (np.asarray(xy, float) - [fit['dx'], fit['dy']]) @ rot(math.radians(fit['deg']))


def read_pgm(path):
    data = Path(path).read_bytes()
    parts, i = [], 0
    while len(parts) < 4:                       # P5 header: magic, width, height, maxval
        while data[i:i + 1].isspace() or data[i:i + 1] == b'#':      # skip whitespace and '#' comment lines
            if data[i:i + 1] == b'#':
                while data[i:i + 1] not in (b'\n', b'\r', b''): i += 1
            else: i += 1
        j = i
        while not data[j:j + 1].isspace(): j += 1
        parts.append(data[i:j]); i = j
    if parts[0] != b'P5' or int(parts[3]) != 255: raise ValueError('unsupported pgm')
    w, h = int(parts[1]), int(parts[2]); i += 1
    px = np.frombuffer(data[i:i + w * h], np.uint8)
    if px.size != w * h: raise ValueError('pgm truncated')
    return px.reshape(h, w)


def classify(px, meta):
    """Nav2 map_io trinary: p = (255 - px)/255 (negate 0); occ p > occupied_thresh, free p < free_thresh, else unknown.
    Returns int8 in ROS bottom-left order: 100 occupied, 0 free, -1 unknown."""
    p = (255. - px.astype(float)) / 255.
    out = np.full(px.shape, -1, np.int8)
    out[p > meta['occupied_thresh']] = 100
    out[p < meta['free_thresh']] = 0
    return np.flipud(out)


def load_source(letter, maps_dir=MAPS_DIR):
    maps_dir = Path(maps_dir)
    man = json.loads((maps_dir / 'manifest.json').read_text())
    entry = [m for m in man['maps'] if m['name'] == f'p3_{letter}']
    if len(entry) != 1: raise ValueError('map not in manifest')
    entry = entry[0]
    ypath = maps_dir / f'p3_{letter}.yaml'
    meta = yaml.safe_load(ypath.read_text())
    ipath = maps_dir / meta['image']
    if sha(ipath) != entry['image_sha256']: raise ValueError('map image SHA mismatch')
    if sha(ypath) != entry['derived_yaml_sha256']: raise ValueError('map yaml SHA mismatch')
    if (meta['mode'] != 'trinary' or meta['negate'] != 0 or meta['origin'][2] != 0
            or meta['free_thresh'] != FREE_THRESH or meta['occupied_thresh'] != OCC_THRESH):
        raise ValueError('unsupported map contract')
    px = read_pgm(ipath)
    if list(px.shape[::-1]) != list(entry['size']): raise ValueError('map size mismatch')
    if set(np.unique(px).tolist()) != {0, 205, 254}: raise ValueError('unexpected pixel values')
    return meta, classify(px, meta), dict(image=str(ipath.relative_to(REPO)), image_sha256=entry['image_sha256'],
                                          yaml=str(ypath.relative_to(REPO)), yaml_sha256=entry['derived_yaml_sha256'])


def _overlap_index(n_fine, n_coarse, res_c):
    """For each fine (.02) cell index i along one axis: range [lo, hi] of coarse cells it overlaps with positive length;
    hi may be >= n_coarse (outside the raster)."""
    lo = np.floor((np.arange(n_fine) * RES + EPS) / res_c).astype(int)
    hi = np.ceil(((np.arange(n_fine) + 1) * RES - EPS) / res_c).astype(int) - 1
    return lo, hi


def fine_grid(cls, res_c):
    """Blocked .02 grid over the same origin, extent = ceil(source extent / .02)."""
    hc, wc = cls.shape
    hf, wf = math.ceil(hc * res_c / RES - EPS), math.ceil(wc * res_c / RES - EPS)
    blk_c = cls != 0                                         # occupied or unknown
    rlo, rhi = _overlap_index(hf, hc, res_c); clo, chi = _overlap_index(wf, wc, res_c)
    g = np.zeros((hf, wf), bool)
    for r in range(hf):
        for c in range(wf):
            if rhi[r] >= hc or chi[c] >= wc:                 # partly outside the source raster
                g[r, c] = True
            else:
                g[r, c] = bool(blk_c[rlo[r]:rhi[r] + 1, clo[c]:chi[c] + 1].any())
    return g


def rect_corners(cx, cy, hx, hy):
    return np.array([[cx - hx, cy - hy], [cx + hx, cy - hy], [cx + hx, cy + hy], [cx - hx, cy + hy]])


def _touches(poly, box):
    """Closed-set SAT: touching (zero gap) counts as intersecting (conservative)."""
    for p in (poly, box):
        for e in np.roll(p, -1, axis=0) - p:
            ax = np.array([-e[1], e[0]])
            a, b = poly @ ax, box @ ax
            if a.max() < b.min() - EPS or b.max() < a.min() - EPS:
                return False
    return True


def stamp_polygon(grid, origin, poly):
    """Block every .02 cell whose closed square touches the polygon (map-frame coordinates). Returns cell count and
    whether the polygon stays inside the grid."""
    q = poly - origin
    h, w = grid.shape
    lo = np.floor(q.min(0) / RES).astype(int) - 1; hi = np.floor(q.max(0) / RES).astype(int) + 1
    inside = bool((q.min(0) >= 0).all() and q.max(0)[0] <= w * RES and q.max(0)[1] <= h * RES)
    n = 0
    for r in range(max(0, lo[1]), min(h, hi[1] + 1)):
        for c in range(max(0, lo[0]), min(w, hi[0] + 1)):
            box = np.array([[c, r], [c + 1, r], [c + 1, r + 1], [c, r + 1]], float) * RES
            if _touches(q, box):
                if not grid[r, c]: n += 1
                grid[r, c] = True
    return n, inside


def coarse_state_under(cls, origin, res_c, poly):
    """Counts of source cells (free / unknown / occupied / outside) whose square touches poly."""
    q = poly - origin; hc, wc = cls.shape
    lo = np.floor(q.min(0) / res_c).astype(int); hi = np.floor(q.max(0) / res_c).astype(int)
    out = dict(free=0, unknown=0, occupied=0, outside=0)
    for r in range(lo[1], hi[1] + 1):
        for c in range(lo[0], hi[0] + 1):
            box = np.array([[c, r], [c + 1, r], [c + 1, r + 1], [c, r + 1]], float) * res_c
            if not _touches(q, box): continue
            if not (0 <= r < hc and 0 <= c < wc): out['outside'] += 1
            else: out[{0: 'free', -1: 'unknown', 100: 'occupied'}[int(cls[r, c])]] += 1
    return out


def build(letter, layout=None, maps_dir=MAPS_DIR):
    layout = layout or json.loads(LAYOUT.read_text())
    meta, cls, src = load_source(letter, maps_dir)
    res_c = float(meta['resolution']); origin = np.array(meta['origin'][:2], float)
    fit = layout['fits'][letter]; yaw_map = -math.radians(fit['deg'])
    base = fine_grid(cls, res_c)
    grid = base.copy()
    bx, by = layout['bin_size']['used_xy']
    bins = {}
    for name, spec in layout['bins'].items():
        lay = rect_corners(*spec['centre'], bx / 2, by / 2)
        poly = to_map(lay, fit)
        n_new, inside = stamp_polygon(grid, origin, poly)
        bins[name] = dict(centre_layout=spec['centre'], centre_map=to_map(spec['centre'], fit).round(6).tolist(),
                          yaw_map_rad=round(yaw_map, 6), corners_map=poly.round(6).tolist(), tag_id=spec['tag_id'],
                          entrance_dir_map=(np.asarray(layout['bin_size']['entrance_direction_layout'])
                                            @ rot(math.radians(fit['deg']))).round(6).tolist(),
                          new_blocked_cells=n_new, inside_grid=inside,
                          source_cells_under=coarse_state_under(cls, origin, res_c, poly),
                          position='nominal_layout_fit_inverse', lidar_visible=True)
    zones = {}
    for name, z in layout['zones'].items():
        poly = to_map(rect_corners(*z['centre'], *z['half']), fit)
        zones[name] = dict(centre_layout=z['centre'], centre_map=to_map(z['centre'], fit).round(6).tolist(),
                           corners_map=poly.round(6).tolist(), in_grid=False, lidar_visible=False,
                           source_cells_under=coarse_state_under(cls, origin, res_c, poly))
    sx, sy, syaw = layout['start']
    start_map = [*to_map([sx, sy], fit).tolist(), syaw + yaw_map]
    # compare_map.clearance assumes the grid origin at (0, 0) and outside = occupied
    clr = CM.clearance(grid, RES, [start_map[0] - origin[0], start_map[1] - origin[1], start_map[2]])
    return dict(meta=meta, cls=cls, res_c=res_c, origin=origin, fit=fit, base=base, grid=grid, bins=bins,
                zones=zones, start_map=start_map, start_clearance=clr, src=src)


def check(w, layout=None):
    """Return a dict of named checks (all must be True)."""
    layout = layout or json.loads(LAYOUT.read_text())
    cls, res_c, base, grid = w['cls'], w['res_c'], w['base'], w['grid']
    hc, wc = cls.shape; hf, wf = base.shape
    blk_c = cls != 0
    out = {}
    # (1) every blocked source cell -> every .02 cell overlapping it is blocked
    ok = True
    for r, c in zip(*np.nonzero(blk_c)):
        r0 = int(math.floor(r * res_c / RES + EPS)); r1 = int(math.ceil((r + 1) * res_c / RES - EPS)) - 1
        c0 = int(math.floor(c * res_c / RES + EPS)); c1 = int(math.ceil((c + 1) * res_c / RES - EPS)) - 1
        if not base[r0:r1 + 1, c0:c1 + 1].all(): ok = False; break
    out['source_blocked_covered'] = ok
    # (2) every blocked .02 cell (before bins) inside the raster lies within +-1 source cell of a blocked source cell
    pad = np.pad(blk_c, 1, constant_values=True)
    near = np.zeros_like(blk_c)
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            near |= pad[1 + dr:1 + dr + hc, 1 + dc:1 + dc + wc]
    ok = True
    for r, c in zip(*np.nonzero(base)):
        y, x = (r + .5) * RES, (c + .5) * RES
        rc, cc = int(y // res_c), int(x // res_c)
        if rc >= hc or cc >= wc: continue                    # outside-raster padding
        if not near[rc, cc]: ok = False; break
    out['fine_blocked_within_1_cell'] = ok
    # (3) free source cells away from blocked ones stay free at .02 (no spurious blocking)
    ok = True
    for r, c in zip(*np.nonzero(~base)):
        y, x = (r + .5) * RES, (c + .5) * RES
        if blk_c[int(y // res_c), int(x // res_c)]: ok = False; break
    out['fine_free_is_source_free'] = ok
    # (4) world adds only bins on top of the map
    out['grid_superset_of_map'] = bool((grid | base).sum() == grid.sum())
    # (5) bins: inside, centre cell blocked, layout round trip
    fit = w['fit']; ok = True
    for name, b in w['bins'].items():
        cm = np.array(b['centre_map']) - w['origin']
        if not b['inside_grid'] or not grid[int(cm[1] // RES), int(cm[0] // RES)]: ok = False
        if not np.allclose(to_layout(b['centre_map'], fit), b['centre_layout'], atol=1e-5): ok = False
    out['bins_inside_and_blocked'] = ok
    # (6) tape zones never in grid (only bins and map), layout round trip
    out['zones_round_trip'] = all(np.allclose(to_layout(z['centre_map'], fit), z['centre_layout'], atol=1e-5)
                                  for z in w['zones'].values())
    # (7) start pose footprint clear
    out['start_clearance_positive'] = bool(w['start_clearance'] > 0)
    return out


def write(letter, out_root, layout=None):
    layout = layout or json.loads(LAYOUT.read_text())
    w = build(letter, layout)
    checks = check(w, layout)
    out = Path(out_root) / letter
    out.mkdir(parents=True, exist_ok=False)
    grid = w['grid']
    pixels = np.where(grid, 0, 254).astype(np.uint8)[::-1]
    (out / 'world.pgm').write_bytes(f'P5\n{grid.shape[1]} {grid.shape[0]}\n255\n'.encode() + pixels.tobytes())
    (out / 'world.yaml').write_text(yaml.safe_dump(dict(image='world.pgm', mode='trinary', resolution=RES,
        origin=[float(w['origin'][0]), float(w['origin'][1]), 0.], negate=0, occupied_thresh=OCC_THRESH,
        free_thresh=FREE_THRESH)))
    np.save(out / 'collision_grid.npy', grid)
    # (8) written pgm reloads (Nav2 formula) to exactly the saved grid
    re = classify(read_pgm(out / 'world.pgm'), dict(occupied_thresh=OCC_THRESH, free_thresh=FREE_THRESH))
    checks['pgm_round_trip'] = bool(np.array_equal(re != 0, grid) and set(np.unique(re).tolist()) <= {0, 100})
    manifest = dict(
        schema='realmap_world_v1', status='nominal', map=f'p3_{letter}', operational_verified=False,
        source=w['src'], layout=str(LAYOUT.relative_to(REPO)), layout_sha256=sha(LAYOUT),
        script=str(Path(__file__).resolve().relative_to(REPO)), script_sha256=sha(__file__),
        resolution=RES, origin=[float(w['origin'][0]), float(w['origin'][1]), 0.], shape=list(grid.shape),
        rules=dict(unknown='blocked', outside_raster='blocked', fine_cell_rule='blocked if overlapping any blocked 5 cm cell',
                   bins='nominal layout fit inverse; closed-square touch -> blocked; used_xy includes the 25 mm lip below '
                        'the lidar plane, so the grid is conservative for lidar',
                   tape_zones='floor marks only, not in the grid, not lidar-visible'),
        fit=w['fit'], fit_convention=layout['fit_convention'],
        bins=w['bins'], zones=w['zones'], bin_note='No bin exists in the SLAM raster. Bin positions are NOMINAL '
            '(layout fit inverse). Lv3 L3-47: results using them are labelled "bin 명목 위치" and are not strict-reach evidence.',
        start_layout=layout['start'], start_map=[round(v, 6) for v in w['start_map']],
        start_clearance_m=round(w['start_clearance'], 4), footprint=CM.FOOTPRINT.tolist(),
        counts=dict(source_cells={k: int((w['cls'] == v).sum()) for k, v in (('free', 0), ('unknown', -1), ('occupied', 100))},
                    fine_blocked_map=int(w['base'].sum()), fine_blocked_world=int(grid.sum()), fine_total=int(grid.size)),
        checks=checks, all_checks_pass=all(checks.values()),
        files={n: sha(out / n) for n in ('world.pgm', 'world.yaml', 'collision_grid.npy')})
    (out / 'manifest.json').write_text(json.dumps(manifest, indent=2, ensure_ascii=False))
    return manifest


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('out_root'); ap.add_argument('--maps', default='A,B,C')
    a = ap.parse_args()
    summary = {}
    for L in a.maps.split(','):
        m = write(L, a.out_root)
        summary[L] = dict(all_checks_pass=m['all_checks_pass'], checks=m['checks'], start_clearance_m=m['start_clearance_m'],
                          bins={k: dict(centre_map=v['centre_map'], under=v['source_cells_under']) for k, v in m['bins'].items()},
                          zones={k: v['source_cells_under'] for k, v in m['zones'].items()})
    Path(a.out_root, 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False))
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    sys.exit(0 if all(s['all_checks_pass'] for s in summary.values()) else 1)
