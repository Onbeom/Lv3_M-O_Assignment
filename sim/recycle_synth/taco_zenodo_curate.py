"""TACO (Zenodo record 3587843, CC BY 4.0, v1.0) candidate crops for can/pet/pack/other.

Reads only the verified TACO.zip (no code from the archive is executed, members are never extracted
to disk as-is). Writes crops + manifest + contact sheets into a NEW folder. No training / model use.
Run: python3 -I sim/recycle_synth/taco_zenodo_curate.py <TACO.zip> <out_dir>
"""
import hashlib, io, json, math, os, random, sys, zipfile
from collections import Counter, defaultdict
from PIL import Image, ImageDraw, ImageOps

MD5 = 'e9149407d883e21a8d224feef8210920'
RECORD = dict(zenodo_record=3587843, doi='10.5281/zenodo.3587843', license='CC-BY-4.0', version='v1.0',
              title='TACO: Trash Annotations in Context Dataset', attribution='Proença & Simões, TACO (Zenodo 3587843)')
TARGET = {'Drink can': 'can', 'Clear plastic bottle': 'pet', 'Drink carton': 'pack'}
OTHER = {'Other plastic bottle', 'Food Can', 'Glass bottle', 'Other carton', 'Corrugated carton', 'Egg carton',
         'Plastic bottle cap', 'Aluminium foil', 'Disposable plastic cup', 'Paper cup'}
MIN_SIDE, PAD, OTHER_MAX, SEED = 48, 0.10, 120, 20261204
MAX_MEMBER, MAX_PIXELS = 40 << 20, 40_000_000


def md5(path):
    h = hashlib.md5()
    with open(path, 'rb') as f:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
    return h.hexdigest()


def safe_members(z):
    names = {}
    for i in z.infolist():
        n = i.filename
        if n.startswith('/') or '..' in n.split('/') or '\\' in n:
            raise ValueError('unsafe member ' + n)
        if (i.external_attr >> 16) & 0o170000 == 0o120000:
            raise ValueError('symlink member ' + n)
        if n in names:
            raise ValueError('duplicate member ' + n)
        names[n] = i
    return names


def role_for(group):
    v = int(hashlib.sha256(f'{SEED}:{group}'.encode()).hexdigest(), 16) % 10
    return 'holdout' if v == 0 else 'dev' if v == 1 else 'train'


def main(zpath, out):
    if md5(zpath) != MD5:
        raise SystemExit('md5 mismatch')
    os.makedirs(out, exist_ok=False)
    os.makedirs(f'{out}/crops')
    z = zipfile.ZipFile(zpath)
    names = safe_members(z)
    # The archive holds the merged official file data/annotations.json plus per-batch copies; use only the merged one.
    cands = [n for n in names if n.endswith('annotations.json') and 'unofficial' not in n]
    ann_name = [n for n in cands if n.split('/')[-2:] == ['data', 'annotations.json']]
    if len(ann_name) != 1:
        raise SystemExit(f'merged data/annotations.json not unique: {ann_name} (all: {cands})')
    if names[ann_name[0]].file_size > MAX_MEMBER:
        raise SystemExit('annotations member too large')
    ann = json.loads(z.read(ann_name[0]))
    root = ann_name[0].rsplit('/', 1)[0] + '/' if '/' in ann_name[0] else ''
    cats = {c['id']: c['name'] for c in ann['categories']}
    imgs = {i['id']: i for i in ann['images']}
    by_img = defaultdict(list)
    for a in ann['annotations']:
        name = cats[a['category_id']]
        lab = TARGET.get(name) or ('other' if name in OTHER else None)
        if lab and not a.get('iscrowd') and min(a['bbox'][2], a['bbox'][3]) >= MIN_SIDE:
            by_img[a['image_id']].append((a, name, lab))
    rng = random.Random(SEED)
    other_ids = sorted(a['id'] for v in by_img.values() for a, _, l in v if l == 'other')
    keep_other = set(rng.sample(other_ids, min(OTHER_MAX, len(other_ids))))
    rows, stats, missing = [], Counter(), []
    for iid in sorted(by_img):
        im = imgs[iid]
        member = root + im['file_name']
        info = names.get(member)
        if info is None:
            missing.append(member); continue
        if info.file_size > MAX_MEMBER:
            missing.append(member + ' (too large)'); continue
        data = z.read(member)
        img = Image.open(io.BytesIO(data))
        exif_orientation = img.getexif().get(0x0112)
        if img.width * img.height > MAX_PIXELS:
            missing.append(member + ' (pixels)'); continue
        # TACO annotations follow the EXIF-corrected image (official TACO loader applies orientation);
        # use that first, fall back to stored pixels only when the stored size matches instead.
        rot = ImageOps.exif_transpose(img).convert('RGB')
        if (rot.width, rot.height) == (im['width'], im['height']):
            img, frame = rot, 'exif_transposed'
        elif (img.width, img.height) == (im['width'], im['height']):
            img, frame = img.convert('RGB'), 'stored'
        else:
            missing.append(member + ' (size mismatch)'); continue
        src_sha = hashlib.sha256(data).hexdigest()
        group = f'taco:{im["file_name"]}'
        role = role_for(group)
        for a, name, lab in by_img[iid]:
            if lab == 'other' and a['id'] not in keep_other:
                continue
            x, y, w, h = a['bbox']
            px, py = w * PAD, h * PAD
            box = (max(0, math.floor(x - px)), max(0, math.floor(y - py)),
                   min(img.width, math.ceil(x + w + px)), min(img.height, math.ceil(y + h + py)))
            crop = img.crop(box)
            fn = f'crops/taco_{a["id"]:05d}_{lab}.jpg'
            crop.save(f'{out}/{fn}', quality=92)
            rows.append(dict(path=fn, label=lab, source_category=name, source='taco_zenodo_3587843',
                             source_member=member, source_sha256=src_sha, annotation_id=a['id'], image_id=iid,
                             bbox_xywh=a['bbox'], crop_box=box, split_group=group, role=role,
                             crop_sha256=hashlib.sha256(open(f'{out}/{fn}', 'rb').read()).hexdigest(),
                             crop_wh=crop.size, exif_orientation=exif_orientation, pixel_frame=frame,
                             needs_review=exif_orientation not in (None, 1),
                             dhash=dhash(crop), review_status='unreviewed', training_eligible=False,
                             depth=None, intrinsics=None, pose=None, action=None, **{'license': RECORD['license']}))
            stats[(lab, role)] += 1
    with open(f'{out}/manifest.jsonl', 'w') as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    sheets = {}
    for lab in ('can', 'pet', 'pack', 'other'):
        sel = [r for r in rows if r['label'] == lab]
        sheets[lab] = contact_sheet(out, sel, f'{out}/sheet_{lab}.jpg')
    leaks = cross_role_near_duplicates(rows)
    summary = dict(record=RECORD, zip_md5=MD5, annotations_member=ann_name[0],
                   annotations_sha256=hashlib.sha256(z.read(ann_name[0])).hexdigest(),
                   n_images=len(imgs), n_annotations=len(ann['annotations']), min_side_px=MIN_SIDE, pad=PAD,
                   seed=SEED, counts={f'{l}/{r}': n for (l, r), n in sorted(stats.items())},
                   totals=dict(Counter(r['label'] for r in rows)), missing=missing, sheets=sheets,
                   exif_needs_review=sum(r['needs_review'] for r in rows),
                   cross_role_near_duplicates=leaks,
                   split_note=('image-level groups; TACO may contain several photos of the same object/scene. '
                               'Before training_eligible=true: resolve cross_role_near_duplicates (dHash<=6) or regroup by batch folder.'),
                   note='Candidates only: unreviewed, training_eligible=false. Outdoor litter photos; not our products/viewpoint.')
    json.dump(summary, open(f'{out}/summary.json', 'w'), ensure_ascii=False, indent=1)
    print(json.dumps(summary, ensure_ascii=False, indent=1))


def dhash(im, size=8):
    g = im.convert('L').resize((size + 1, size), Image.BILINEAR)
    px = list(g.getdata())
    bits = 0
    for y in range(size):
        for x in range(size):
            bits = (bits << 1) | (px[y * (size + 1) + x] > px[y * (size + 1) + x + 1])
    return f'{bits:016x}'


def cross_role_near_duplicates(rows, thr=6):
    out = []
    for i, a in enumerate(rows):
        for b in rows[i + 1:]:
            if a['role'] != b['role'] and a['split_group'] != b['split_group']:
                d = bin(int(a['dhash'], 16) ^ int(b['dhash'], 16)).count('1')
                if d <= thr:
                    out.append(dict(a=a['annotation_id'], b=b['annotation_id'], roles=[a['role'], b['role']], hamming=d))
    return out


def contact_sheet(out, rows, path, cell=128, cols=16):
    pages = []
    for p in range(0, len(rows), cols * 12):
        chunk = rows[p:p + cols * 12]
        rws = math.ceil(len(chunk) / cols)
        sheet = Image.new('RGB', (cols * cell, rws * (cell + 14)), 'white')
        d = ImageDraw.Draw(sheet)
        for k, r in enumerate(chunk):
            im = Image.open(f'{out}/{r["path"]}'); im.thumbnail((cell, cell))
            cx, cy = (k % cols) * cell, (k // cols) * (cell + 14)
            sheet.paste(im, (cx, cy)); d.text((cx + 2, cy + cell), str(r['annotation_id']), fill='black')
        fn = path.replace('.jpg', f'_{p // (cols * 12)}.jpg')
        sheet.save(fn, quality=85); pages.append(os.path.basename(fn))
    return pages


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
