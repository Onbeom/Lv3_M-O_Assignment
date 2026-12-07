#!/usr/bin/env python3
"""TACO curated_v1 + WaRP index_v2 -> one source-separated crop index (metadata only, no training).

Steps (each writes into a NEW path, frozen inputs are never modified):
  source-hash <TACO.zip> <taco manifest.jsonl> <out.json>
      Whole-photo dHash (8x8, 16x16) of every TACO source photo that has a crop, read from the verified zip
      in memory only (no extraction, no archive code). Used to find repeated shots of one scene.
  build <warp index_v2 manifest.jsonl> <taco manifest.jsonl> <source_hash.json> <visual_check.json> <out_dir>
      TACO regrouping: crops whose crop dHash <= CROP_THR, or whose source photos have dHash16 <= SRC16_THR,
      are merged into one split group; the merged group gets role_for(smallest member group) with the same
      seed as the original curation, so groups that were never merged keep their role. WaRP rows are copied
      unchanged (roles from index_v2). Exact SHA across roles fails; cross-dataset crop dHash <= CROP_THR pairs
      must match visual_check.json exactly with decision 'different_objects', else nothing is written.
TACO stays unreviewed: training_candidate=False for every TACO row until a visual review approves it.
"""
import hashlib, io, json, sys, zipfile
from collections import Counter
from pathlib import Path

SEED = 20261204            # same as taco_zenodo_curate.py
CROP_THR = 6               # crop-level dHash (8x8) used by curate_v1
SRC16_THR = 30             # source photo dHash16: observed same-scene pairs 7/12/23/26, next pair 47
ROLES = ('train', 'dev', 'holdout', 'reference_val')
TACO_ATTR = 'Proença & Simões, TACO (Zenodo 3587843), CC BY 4.0'


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def role_for(group):
    v = int(hashlib.sha256(f'{SEED}:{group}'.encode()).hexdigest(), 16) % 10
    return 'holdout' if v == 0 else 'dev' if v == 1 else 'train'


def ham(a, b):
    return bin(int(a, 16) ^ int(b, 16)).count('1')


def _dhash(im, n):
    from PIL import Image
    g = im.convert('L').resize((n + 1, n), Image.BILINEAR)
    p = list(g.getdata())
    bits = 0
    for y in range(n):
        for x in range(n):
            bits = (bits << 1) | (p[y * (n + 1) + x] > p[y * (n + 1) + x + 1])
    return f'{bits:0{n * n // 4}x}'


def source_hash(zpath, taco_manifest, out):
    from PIL import Image, ImageOps
    Image.MAX_IMAGE_PIXELS = 40_000_000
    out = Path(out)
    if out.exists():
        raise SystemExit(f'{out} exists')
    rows = [json.loads(l) for l in Path(taco_manifest).read_text().splitlines()]
    want = {r['source_member']: r['source_sha256'] for r in rows}
    z = zipfile.ZipFile(zpath)
    res = {}
    for m in sorted(want):
        info = z.getinfo(m)
        if info.file_size > 40 << 20:
            raise SystemExit('member too large ' + m)
        data = z.read(m)
        if hashlib.sha256(data).hexdigest() != want[m]:
            raise SystemExit('source sha mismatch ' + m)
        im = ImageOps.exif_transpose(Image.open(io.BytesIO(data)))
        res[m] = dict(dh8=_dhash(im, 8), dh16=_dhash(im, 16), wh=list(im.size))
    doc = dict(zip=str(zpath), taco_manifest=str(taco_manifest), taco_manifest_sha256=sha(taco_manifest), sources=res)
    out.write_text(json.dumps(doc, indent=1))
    print(len(res), 'sources')
    return doc


class UF:
    def __init__(self):
        self.p = {}

    def find(self, x):
        self.p.setdefault(x, x)
        while self.p[x] != x:
            self.p[x] = self.p[self.p[x]]
            x = self.p[x]
        return x

    def union(self, a, b):
        a, b = self.find(a), self.find(b)
        if a != b:
            self.p[max(a, b)] = min(a, b)


def regroup_taco(rows, sources):
    """Return (new rows, regroup records). Groups never merged keep their original role."""
    uf = UF()
    for r in rows:
        uf.find(r['split_group'])
    evidence = []
    for i, a in enumerate(rows):
        for b in rows[i + 1:]:
            if a['split_group'] != b['split_group'] and ham(a['dhash'], b['dhash']) <= CROP_THR:
                uf.union(a['split_group'], b['split_group'])
                evidence.append(dict(kind='crop_dhash', a=a['split_group'], b=b['split_group'], d=ham(a['dhash'], b['dhash'])))
    members = sorted(sources)
    for i, a in enumerate(members):
        for b in members[i + 1:]:
            d = ham(sources[a]['dh16'], sources[b]['dh16'])
            if d <= SRC16_THR:
                ga, gb = 'taco:' + a.split('TACO/data/', 1)[1], 'taco:' + b.split('TACO/data/', 1)[1]
                uf.union(ga, gb)
                evidence.append(dict(kind='source_dhash16', a=ga, b=gb, d=d))
    out, changed = [], []
    for r in rows:
        if role_for(r['split_group']) != r['role']:
            raise ValueError('curated role does not match seed rule: ' + r['split_group'])
        root = uf.find(r['split_group'])
        n = dict(r, merged_group=root, original_role=r['role'], role=role_for(root))
        if n['role'] != r['role']:
            changed.append(dict(annotation_id=r['annotation_id'], label=r['label'], split_group=r['split_group'],
                                merged_group=root, role_from=r['role'], role_to=n['role']))
        out.append(n)
    return out, dict(evidence=evidence, role_changes=changed)


def normalize_taco(r):
    if r['source'] != 'taco_zenodo_3587843' or r['license'] != 'CC-BY-4.0':
        raise ValueError('unexpected TACO source/license')
    if r['label'] not in ('can', 'pet', 'pack', 'other') or r['role'] not in ('train', 'dev', 'holdout'):
        raise ValueError('unexpected TACO label/role')
    if r.get('training_eligible') or r.get('review_status') != 'unreviewed':
        raise ValueError('TACO rows must still be unreviewed')
    if any(r.get(k) is not None for k in ('depth', 'intrinsics', 'pose', 'action')):
        raise ValueError('unexpected fabricated 3D/action data')
    return dict(r, id=f"taco:a{r['annotation_id']:05d}", dataset='TACO', source_type='external_real', cohort='taco_v1',
                sample_kind='classification_crop', sha256=r['crop_sha256'], source_group=r['merged_group'],
                attribution=TACO_ATTR, training_candidate=False, operational_product_validated=False,
                review_approval_pending=True, camera_pose=None)


def validate(rows):
    ids, by_sha = set(), {}
    for r in rows:
        if r['id'] in ids:
            raise ValueError('duplicate identity ' + r['id'])
        ids.add(r['id'])
        if r['role'] not in ROLES:
            raise ValueError('unknown role')
        if r['dataset'] == 'TACO' and r['training_candidate']:
            raise ValueError('unreviewed TACO may not be a training candidate')
        prior = by_sha.setdefault(r['sha256'], r)
        if prior is not r and prior['role'] != r['role']:
            raise ValueError('exact duplicate across roles')
    groups = {}
    for r in rows:
        prior = groups.setdefault(r['source_group'], r['role'])
        if prior != r['role']:
            raise ValueError('source group across roles ' + r['source_group'])
    cross, cross_ds = [], []
    for i, a in enumerate(rows):
        for b in rows[:i]:
            if a['role'] != b['role'] and a['source_group'] != b['source_group'] and ham(a['dhash'], b['dhash']) <= CROP_THR:
                if a['dataset'] != b['dataset']:
                    # TACO (outdoor Flickr) vs WaRP (conveyor plant): 8x8 dHash collides on tall bottle crops.
                    # Not a failure, but every pair must be listed and visually checked before any use.
                    cross_ds.append(dict(a=b['id'], b=a['id'], roles=[b['role'], a['role']], d=ham(a['dhash'], b['dhash'])))
                elif a['dataset'] == 'TACO':
                    raise ValueError(f"near duplicate across roles {a['id']} {b['id']}")
                else:
                    cross.append([b['id'], a['id']])   # WaRP-internal, already recorded in index_v2 review
    return dict(total=len(rows),
                dataset_role_label=dict(sorted(Counter(f"{r['dataset']}/{r['role']}/{r['label']}" for r in rows).items())),
                role_counts=dict(Counter(r['role'] for r in rows)),
                training_candidates=dict(Counter(r['dataset'] for r in rows if r['training_candidate'])),
                warp_internal_near_dup_cross_role=cross, cross_dataset_dhash_pairs_need_visual_check=cross_ds)


ALLOWED_VISUAL = ('different_objects',)   # 'same_object' has no role-alignment path yet -> fail


def check_visual(pairs, visual_json):
    """Every cross-dataset near-hash pair must have exactly one visual record with an allowed decision (L3-12 C1)."""
    doc = json.loads(Path(visual_json).read_text())
    key = lambda p: (frozenset((p['a'], p['b'])), int(p['d'] if 'd' in p else p['dhash']))
    want = {key(p) for p in pairs}
    got = [key(p) for p in doc['pairs']]
    if len(got) != len(set(got)):
        raise ValueError('duplicate visual-check record')
    if set(got) != want:
        raise ValueError(f'visual-check records do not match near-hash pairs: missing {want - set(got)}, extra {set(got) - want}')
    bad = [p for p in doc['pairs'] if p.get('decision') not in ALLOWED_VISUAL]
    if bad:
        raise ValueError(f'visual-check decision not allowed (same_object needs a role-alignment path): {bad}')
    return len(got)


def build(warp_manifest, taco_manifest, source_hash_json, visual_json, out):
    out = Path(out)
    if out.exists():
        raise FileExistsError(str(out))
    warp = [json.loads(l) for l in Path(warp_manifest).read_text().splitlines()]
    for r in warp:
        if r.get('dataset') != 'WaRP-C' or r['license'] != 'CC0-1.0' or r['role'] not in ROLES:
            raise ValueError('unexpected WaRP row ' + r['id'])
    taco = [json.loads(l) for l in Path(taco_manifest).read_text().splitlines()]
    sh = json.loads(Path(source_hash_json).read_text())
    if sh['taco_manifest_sha256'] != sha(taco_manifest):
        raise ValueError('source hash was made from a different TACO manifest')
    taco_root = Path(taco_manifest).resolve().parent
    taco, regroup = regroup_taco(taco, sh['sources'])
    taco = [normalize_taco(dict(r, image=str(taco_root / r['path']))) for r in taco]
    rows = warp + taco
    result = validate(rows)
    result['cross_dataset_visual_checked'] = check_visual(result['cross_dataset_dhash_pairs_need_visual_check'], visual_json)
    out.mkdir(parents=True, exist_ok=False)
    for role in ROLES:
        (out / f'{role}.jsonl').write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in rows if r['role'] == role))
    (out / 'manifest.jsonl').write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in rows))
    (out / 'taco_regroup.json').write_text(json.dumps(regroup, indent=1))
    result.update(status='index_only_pending_review', thresholds=dict(crop_dhash=CROP_THR, source_dhash16=SRC16_THR),
                  taco_role_changes=len(regroup['role_changes']),
                  input_sha256={str(p): sha(p) for p in (warp_manifest, taco_manifest, source_hash_json, visual_json)},
                  model_selection_allowed=False, training_executed=False, holdout_predictions=0,
                  limitations=('TACO crops unreviewed (training_candidate false); outdoor litter, not our products or '
                               'wrist-camera view. TACO pack has some plastic-wrap label errors; 250 crops with EXIF '
                               'orientation need review. WaRP reference_val33 stays reference only. dHash grouping '
                               'is a heuristic, not proof of independence: it only catches near-identical re-shots; the same place/object '
                               'shot from another angle or distance (same batch sequence) is not caught, so TACO holdout '
                               'independence is photo-level + near-reshot merge only.'))
    (out / 'registry.json').write_text(json.dumps(result, indent=2, ensure_ascii=False))
    print(json.dumps({k: v for k, v in result.items() if k != 'input_sha256'}, indent=1, ensure_ascii=False))
    return result


if __name__ == '__main__':
    cmd, args = sys.argv[1], sys.argv[2:]
    if cmd == 'source-hash' and len(args) == 3:
        source_hash(*args)
    elif cmd == 'build' and len(args) == 5:
        build(*args)
    else:
        raise SystemExit(__doc__)
