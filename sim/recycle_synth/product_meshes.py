"""Measured product mesh drafts; independent of v1 meshes/RNG. CPU-only, metres, Z-up.

python product_meshes.py --out artifacts/recycle_products_v2/meshes
Manufacturer CAD, printing, and physical crushing are not represented.
"""
import argparse
import json
from pathlib import Path

import numpy as np
import meshes as legacy

SPEC_FILE = Path(__file__).with_name('product_spec.json')


def dims(p):
    return (p.max(0) - p.min(0)).tolist()


def shape(cls, spec):
    s = spec[cls]
    nth = 60  # includes all five polygon corners, 12 vertices per edge
    if cls == 'can':
        r, z = legacy._dense([0, .003, .006, .126, .130, s['height']],
                             [.0235, .025, .02625, .02625, .024, .024], 36)
        points, quads, tris = legacy._rings(r, z, nth=nth)
    elif cls == 'pack':
        r, z = legacy._dense([0, s['height']], [s['width']/2]*2, 32)
        points, quads, tris = legacy._rings(r, z, nth=nth, square=True)
        points[:, 1] *= s['depth']/s['width']
    else:
        a = s['assumptions']
        r, z = legacy._dense([0, .004, a['body_top'], a['shoulder_top'],
                             a['cap_bottom'], a['cap_bottom']+.001, s['height']],
                            [.024, .0264, .0264, a['neck_diameter']/2,
                             a['neck_diameter']/2, s['cap_diameter']/2,
                             s['cap_diameter']/2], 44)
        points, quads, tris = legacy._rings(r, z, nth=nth)
        corners = np.column_stack([np.cos(np.arange(5)*2*np.pi/5),
                                   np.sin(np.arange(5)*2*np.pi/5)])
        ring = np.concatenate([(1-t[:, None])*corners[k]+t[:, None]*corners[(k+1)%5]
                               for k in range(5)
                               for t in [np.arange(nth//5)/(nth//5)]])
        ring *= s['width']/max(np.ptp(ring, axis=0))
        circle = np.column_stack([np.cos(np.arange(nth)*2*np.pi/nth),
                                  np.sin(np.arange(nth)*2*np.pi/nth)])
        for i, (rr, zz) in enumerate(zip(r, z)):
            blend = np.clip((zz-a['body_top'])/(a['shoulder_top']-a['body_top']), 0, 1)
            polygon = ring*(rr/.0264)
            points[i*nth:(i+1)*nth, :2] = (1-blend)*polygon+blend*circle*rr
    counts, indices = legacy._pack_faces(quads, tris)
    faces = quads+tris
    heights = np.array([points[f, 2].mean() for f in faces])
    if cls == 'pet':
        parts = {'body': heights < s['assumptions']['cap_bottom'],
                 'cap': heights >= s['assumptions']['cap_bottom']}
    elif cls == 'pack':
        band = (heights > s['height']*.5) & (heights < s['height']*.75)
        parts = {'body': ~band, 'band': band}
    else:
        parts = {'body': np.ones(len(faces), bool)}
    return dict(points=points, counts=counts, indices=indices, parts=parts,
                H=s['height'], nz=len(r), u=points[:, 2]/s['height'],
                th=np.arctan2(points[:, 1], points[:, 0]))


def triangles(counts, indices):
    out, start = [], 0
    for n in counts:
        f = indices[start:start+n]
        out.extend([[f[0], f[j], f[j+1]] for j in range(1, n-1)])
        start += n
    return np.asarray(out)


def validate(p, counts, indices):
    if not np.isfinite(p).all() or len(indices) != counts.sum():
        raise ValueError('nonfinite points or invalid face counts')
    if indices.min() < 0 or indices.max() >= len(p):
        raise ValueError('invalid indices')
    t = triangles(counts, indices)
    a, b, c = p[t[:, 0]], p[t[:, 1]], p[t[:, 2]]
    area2 = np.linalg.norm(np.cross(b-a, c-a), axis=1)
    if area2.min() < 1e-12:
        raise ValueError('degenerate triangle')
    volume = float(np.einsum('ij,ij->i', a, np.cross(b, c)).sum()/6)
    if volume <= 0:
        raise ValueError('nonpositive oriented volume')
    # Every triangle edge must occur twice with opposite orientation.
    edges = {}
    for tri in t:
        for x, y in zip(tri, np.roll(tri, -1)):
            key = tuple(sorted((int(x), int(y))))
            count, signed = edges.get(key, (0, 0))
            edges[key] = count+1, signed+(1 if x < y else -1)
    if any(v != (2, 0) for v in edges.values()):
        raise ValueError('nonmanifold edges / inconsistent winding')
    if abs(p[:, 2].min()) > 1e-8:
        raise ValueError('base origin not on z=0')
    return dict(extents_m=dims(p), oriented_volume_m3=volume,
                min_triangle_area_m2=float(area2.min()/2), closed_oriented_topology=True,
                self_intersection_checked=False, physical_validity_checked=False)


def deform(cls, base, rng, spec):
    # Legacy absolute dent depths and pack hinge (27.5mm) act in reference units.
    # Normalize measured geometry to reference box, then transform back.
    original = legacy.base_shape(cls)
    reference_extent = np.ptp(original['points'], axis=0)
    scale = np.ptp(base['points'], axis=0)/reference_extent
    normalized = base['points']/scale
    ref = {**base, 'points': normalized, 'H': base['H']/scale[2]}
    ref['u'] = normalized[:, 2]/ref['H']
    ref['th'] = np.arctan2(normalized[:, 1], normalized[:, 0])
    p, info = legacy.crush(cls, ref, rng)
    p = legacy._settle(p*scale)
    extent = dims(p)
    return p, {**info, 'height_m': extent[2], 'width_m': max(extent[:2]),
               'depth_m': min(extent[:2]), 'extents_m': extent,
               'normalized_legacy_distribution': True}


def build(out, spec, n, seed):
    out.mkdir(parents=True, exist_ok=False)  # never overwrite a previous dataset
    rng = np.random.default_rng(seed)
    report = {'seed': seed, 'spec': spec, 'classes': {}}
    for cls in legacy.CLASSES:
        base = shape(cls, spec)
        p0 = legacy._settle(base['points'])
        ext = np.ptp(p0, axis=0)
        assert np.isclose(ext[2], spec[cls]['height'], atol=1e-9)
        assert np.isclose(max(ext[:2]), spec[cls]['width'], atol=1e-9)
        if cls == 'pack':
            assert np.isclose(ext[1], spec[cls]['depth'], atol=1e-9)
        if cls == 'pet':
            cap = p0[p0[:, 2] >= spec[cls]['assumptions']['cap_bottom']+.001-1e-9]
            assert np.allclose(np.ptp(cap, axis=0)[:2], spec[cls]['cap_diameter'], atol=1e-9)
        ps, infos = [p0], [{'mode': 'intact', **validate(p0, base['counts'], base['indices'])}]
        for _ in range(n):
            p, info = deform(cls, base, rng, spec)
            info.update(validate(p, base['counts'], base['indices']))
            ps.append(p)
            infos.append(info)
        np.savez_compressed(out/f'{cls}.npz', points=np.asarray(ps, dtype=np.float32),
                            counts=base['counts'], indices=base['indices'],
                            **{f'part_{k}': v for k, v in base['parts'].items()})
        for i, p in enumerate(ps):
            legacy.write_usda(out/f'{cls}_{i:02d}.usda', p, base['counts'], base['indices'])
        saved = np.load(out/f'{cls}.npz')
        for actual, entry in zip(saved['points'], infos):
            validate(actual.astype(np.float64), saved['counts'], saved['indices'])
            assert np.allclose(dims(actual), entry['extents_m'], atol=2e-8, rtol=0)
            if entry['mode'] != 'intact':
                assert np.isclose(np.ptp(actual[:, 2]), entry['height_m'], atol=2e-8, rtol=0)
                assert np.isclose(max(np.ptp(actual[:, :2], axis=0)), entry['width_m'], atol=2e-8, rtol=0)
                assert np.isclose(min(np.ptp(actual[:, :2], axis=0)), entry['depth_m'], atol=2e-8, rtol=0)
        report['classes'][cls] = infos
    (out/'report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
    return report


def preview(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(12, 8))
    colors = {'can': '#cc252b', 'pet': '#89c6d1', 'pack': '#80523c'}
    for col, cls in enumerate(legacy.CLASSES):
        z = np.load(out/f'{cls}.npz')
        t = triangles(z['counts'], z['indices'])
        for row, variant in enumerate((0, min(1, len(z['points'])-1))):
            ax = fig.add_subplot(2, 3, row*3+col+1, projection='3d')
            p = z['points'][variant]*1000
            ax.add_collection3d(Poly3DCollection(p[t], facecolor=colors[cls], edgecolor='none', alpha=.9))
            center = (p.min(0)+p.max(0))/2
            half = max(np.ptp(p, axis=0))/2*1.1
            for f, c in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), center): f(c-half, c+half)
            ax.set_box_aspect((1, 1, 1)); ax.view_init(20, 35)
            ax.set_title(f'{cls} / {"intact" if variant == 0 else "deformed"}\n'+
                         ' x '.join(f'{x:.1f}' for x in np.ptp(p, axis=0))+' mm')
            ax.set_xlabel('X mm'); ax.set_ylabel('Y mm'); ax.set_zlabel('Z mm')
    fig.suptitle('Measured product geometry drafts - approximate details, preview colors only')
    fig.tight_layout(); fig.savefig(out/'preview.png', dpi=150); plt.close(fig)
    # Orthographic bottle views make five actual corner vertices inspectable.
    z = np.load(out/'pet.npz'); p = z['points'][0]*1000
    fig, axs = plt.subplots(1, 3, figsize=(11, 5))
    for ax, (i, j, title) in zip(axs, [(0,2,'Front XZ'), (1,2,'Side YZ'), (0,1,'Top XY')]):
        ax.scatter(p[:, i], p[:, j], s=.7)
        ax.set_aspect('equal'); ax.grid(alpha=.3)
        ax.set_title(f'{title}: {np.ptp(p[:,i]):.1f} x {np.ptp(p[:,j]):.1f} mm')
        ax.set_xlabel('XYZ'[i]+' mm'); ax.set_ylabel('XYZ'[j]+' mm')
    fig.suptitle('Bottle: 170mm high, max XY width 52.8mm, cap diameter 23mm; shoulder/neck approximate')
    fig.tight_layout(); fig.savefig(out/'bottle_views.png', dpi=150); plt.close(fig)


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--spec', type=Path, default=SPEC_FILE)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--n', type=int, default=40)
    ap.add_argument('--seed', type=int, default=20261202)
    a = ap.parse_args()
    if a.n < 0: ap.error('--n must be nonnegative')
    report = build(a.out, json.loads(a.spec.read_text()), a.n, a.seed)
    preview(a.out)
    print(json.dumps({c: {'variants': len(v), 'intact_mm': [round(x*1000,2) for x in v[0]['extents_m']]}
                      for c,v in report['classes'].items()}, ensure_ascii=False))
