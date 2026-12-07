#!/usr/bin/env python3
"""TACO crop visual-review sheets + decision-record checker (Lv3 L3-13, R1~R5). No model, no training.

  sheets <index_v3 manifest.jsonl> <TACO.zip> <out_dir>
      S1 all TACO crops (192px cells, <=48 per sheet, original w x h in caption)
      S2 pack crops 320px next to the EXIF-corrected source with the bbox drawn
      S3 EXIF-flagged crops next to their source (transposed frame) with the bbox drawn
      S4 merge / cross-dataset pairs (sources side by side)
      Z  zoom sheets (320px) for small crops (short side < ZOOM_SIDE): candidates only, never auto-decided
      Writes sheets_index.json {sheet: {sha256, kind, aids}}. The zip is read in memory only.
  zoom <index_v3 manifest.jsonl> <out_dir> <name> <aid> [<aid> ...]
      Extra 320px sheet for crops found ambiguous during review; appended to sheets_index.json.
  check <index_v3 manifest.jsonl> <out_dir> <decisions.json>
      Every TACO annotation exactly once, every view cites an existing sheet whose SHA matches and that contains
      the aid, final = strictest of its views (any reject -> reject), required S2/S3 views present, no accept
      while a zoom request is unanswered. Writes nothing.
Decisions are made by looking at the sheets; heuristics here only choose what goes on a zoom sheet.
"""
import hashlib, io, json, math, sys, zipfile
from pathlib import Path

CELL, PER_S1, ZOOM, ZOOM_SIDE = 192, 48, 320, 96
REVIEWER = 'Claude 시트 육안(사용자 검토 아님)'
DECISIONS = ('accept', 'reject')


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def taco_rows(manifest):
    rows = [json.loads(l) for l in Path(manifest).read_text().splitlines()]
    rows = [r for r in rows if r['dataset'] == 'TACO']
    rows.sort(key=lambda r: (r['label'], r['role'], r['annotation_id']))
    return rows


def _font(size):
    from PIL import ImageFont
    for p in ('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def _fit(im, w, h):
    im = im.copy()
    im.thumbnail((w, h))
    return im


def _grid(panels, cols, pw, ph, cap_h, path):
    """panels: list of (list_of_images_side_by_side, caption)."""
    from PIL import Image, ImageDraw
    n_img = max(len(p[0]) for p in panels)
    cw = pw * n_img + 8
    rows = math.ceil(len(panels) / cols)
    sheet = Image.new('RGB', (cols * cw, rows * (ph + cap_h + 6)), (40, 40, 40))
    d = ImageDraw.Draw(sheet)
    f = _font(12 if pw < 220 else 14 if pw < 300 else 18)
    for k, (ims, cap) in enumerate(panels):
        x0, y0 = (k % cols) * cw, (k // cols) * (ph + cap_h + 6)
        for j, im in enumerate(ims):
            t = _fit(im, pw - 4, ph - 4)
            sheet.paste(t, (x0 + j * pw + (pw - t.width) // 2, y0 + (ph - t.height) // 2))
        d.rectangle([x0, y0 + ph, x0 + cw - 8, y0 + ph + cap_h], fill=(0, 0, 0))
        d.text((x0 + 4, y0 + ph + 2), cap, fill=(255, 255, 0), font=f)
    sheet.save(path, quality=90)


def _crop(root, r):
    from PIL import Image
    return Image.open(r['image']).convert('RGB')


def _source(z, r, cache):
    from PIL import Image, ImageOps, ImageDraw
    Image.MAX_IMAGE_PIXELS = 40_000_000
    m = r['source_member']
    if m not in cache:
        data = z.read(m)
        if hashlib.sha256(data).hexdigest() != r['source_sha256']:
            raise SystemExit('source sha mismatch ' + m)
        im = Image.open(io.BytesIO(data))
        cache.clear()
        cache[m] = ImageOps.exif_transpose(im).convert('RGB') if r['pixel_frame'] == 'exif_transposed' else im.convert('RGB')
    im = cache[m].copy()
    x, y, w, h = r['bbox_xywh']
    lw = max(4, im.width // 150)
    ImageDraw.Draw(im).rectangle([x, y, x + w, y + h], outline=(255, 0, 0), width=lw)
    return im


def _cap(k, r):
    w, h = r['crop_wh']
    return f"{k:02d} a{r['annotation_id']} {r['label']}/{r['role'][0]} {w}x{h}"


def _write_index(out, entries):
    p = out / 'sheets_index.json'
    idx = json.loads(p.read_text()) if p.exists() else {}
    for name, kind, aids in entries:
        if name in idx:
            raise SystemExit('sheet already indexed ' + name)
        idx[name] = dict(sha256=sha(out / name), kind=kind, aids=aids)
    p.write_text(json.dumps(idx, indent=1))


def make_sheets(manifest, zpath, out):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    rows = taco_rows(manifest)
    root = None
    for r in rows:
        if sha(r['image']) != r['crop_sha256']:
            raise SystemExit('crop sha mismatch ' + r['path'])
    z = zipfile.ZipFile(zpath)
    entries, cache = [], {}
    for i in range(0, len(rows), PER_S1):
        part = rows[i:i + PER_S1]
        name = f'S1_{i // PER_S1:02d}.jpg'
        _grid([([_crop(root, r)], _cap(k, r)) for k, r in enumerate(part)], 8, CELL, CELL, 22, out / name)
        entries.append((name, 'S1', [r['annotation_id'] for r in part]))

    def pairs(sel, kind, per, pw):
        for i in range(0, len(sel), per):
            part = sorted(sel[i:i + per], key=lambda r: r['source_member'])
            name = f'{kind}_{i // per:02d}.jpg'
            panels = [([_crop(root, r), _source(z, r, cache)], _cap(k, r)) for k, r in enumerate(part)]
            _grid(panels, 2, pw, pw, 26, out / name)
            entries.append((name, kind, [r['annotation_id'] for r in part]))
    pairs([r for r in rows if r['label'] == 'pack'], 'S2', 8, 320)
    pairs([r for r in rows if r['needs_review']], 'S3', 12, 260)
    small = [r for r in rows if min(r['crop_wh']) < ZOOM_SIDE]
    for i in range(0, len(small), 12):
        part = small[i:i + 12]
        name = f'Z_{i // 12:02d}.jpg'
        _grid([([_crop(root, r)], _cap(k, r)) for k, r in enumerate(part)], 4, ZOOM, ZOOM, 26, out / name)
        entries.append((name, 'Z', [r['annotation_id'] for r in part]))
    _write_index(out, entries)
    return entries


def s4_sheet(manifest, zpath, out, groups, extra_images=()):
    """groups: list of lists of source members (TACO/data/...) shown side by side, plus optional (caption, path)."""
    from PIL import Image, ImageOps
    out = Path(out)
    z = zipfile.ZipFile(zpath)
    rows = taco_rows(manifest)
    by_src = {}
    for r in rows:
        by_src.setdefault(r['source_member'], []).append(r['annotation_id'])
    panels, aids = [], []
    for g in groups:
        ims = [ImageOps.exif_transpose(Image.open(io.BytesIO(z.read(m)))).convert('RGB') for m in g]
        panels.append((ims, ' | '.join(m.split('data/')[1] + ' a' + ','.join(map(str, by_src[m])) for m in g)))
        aids += [a for m in g for a in by_src[m]]
    for cap, paths in extra_images:
        panels.append(([Image.open(p).convert('RGB') for p in paths], cap))
    _grid(panels, 1, 420, 420, 26, out / 'S4_00.jpg')
    _write_index(out, [('S4_00.jpg', 'S4', sorted(set(aids)))])


def zoom_sheet(manifest, out, name, aids):
    out = Path(out)
    rows = {r['annotation_id']: r for r in taco_rows(manifest)}
    root = None
    part = [rows[a] for a in aids]
    _grid([([_crop(root, r)], _cap(k, r)) for k, r in enumerate(part)], 4, ZOOM, ZOOM, 26, out / name)
    _write_index(out, [(name, 'Z', aids)])


def _no_dup_keys(pairs):
    d = {}
    for k, v in pairs:
        if k in d:
            raise ValueError('duplicate key in decisions: ' + k)
        d[k] = v
    return d


def check(manifest, out, decisions_json):
    """Return summary; raise ValueError on any incompleteness (R2)."""
    out = Path(out)
    rows = {r['annotation_id']: r for r in taco_rows(manifest)}
    idx = json.loads((out / 'sheets_index.json').read_text())
    for name, e in idx.items():
        if sha(out / name) != e['sha256']:
            raise ValueError('sheet SHA mismatch ' + name)
    doc = json.loads(Path(decisions_json).read_text(), object_pairs_hook=_no_dup_keys)
    if doc.get('reviewer') != REVIEWER or doc.get('product_identity_verified') is not False:
        raise ValueError('reviewer/product_identity_verified fields wrong')
    # views: one per sheet looked at; every aid on that sheet is either accept, reject(reason) or zoom (re-look)
    views = {}
    for v in doc['views']:
        name = v['sheet']
        if name not in idx or v['sha256'] != idx[name]['sha256']:
            raise ValueError('view cites unknown sheet or wrong SHA ' + name)
        on = set(idx[name]['aids'])
        rej = {int(k): s for k, s in v.get('reject', {}).items()}
        zoom = set(v.get('zoom', []))
        if any(not s for s in rej.values()):
            raise ValueError('reject without reason on ' + name)
        if (set(rej) | zoom) - on:
            raise ValueError('decision for aid not on sheet ' + name)
        if set(rej) & zoom:
            raise ValueError('aid both rejected and zoomed on ' + name)
        for a in on:
            views.setdefault(a, []).append((name, idx[name]['kind'], 'reject' if a in rej else 'zoom' if a in zoom else 'accept',
                                           rej.get(a)))
    final = {int(k): v for k, v in doc['final'].items()}
    if set(final) != set(rows):
        raise ValueError(f'final does not cover TACO exactly: missing {sorted(set(rows) - set(final))[:10]}, extra {sorted(set(final) - set(rows))[:10]}')
    for a, f in final.items():
        vs = views.get(a, [])
        kinds = {k for _, k, _, _ in vs}
        if 'S1' not in kinds:
            raise ValueError(f'a{a}: no S1 view')
        if rows[a]['label'] == 'pack' and 'S2' not in kinds:
            raise ValueError(f'a{a}: pack without S2 view')
        if rows[a]['needs_review'] and 'S3' not in kinds:
            raise ValueError(f'a{a}: EXIF crop without S3 view')
        if min(rows[a]['crop_wh']) < ZOOM_SIDE and 'Z' not in kinds:
            raise ValueError(f'a{a}: small crop without zoom view')
        decided = [d for _, _, d, _ in vs if d != 'zoom']
        if any(d == 'zoom' for _, _, d, _ in vs) and not any(k == 'Z' and d != 'zoom' for _, k, d, _ in vs):
            raise ValueError(f'a{a}: zoom requested but never answered on a Z sheet')
        want = 'reject' if 'reject' in decided else 'accept'
        if f['decision'] not in DECISIONS or f['decision'] != want:
            raise ValueError(f'a{a}: final {f["decision"]} is not the strictest view ({want})')
        if want == 'reject' and not f.get('reason'):
            raise ValueError(f'a{a}: reject without reason')
        if sorted(f['sheets']) != sorted({n for n, _, _, _ in vs}):
            raise ValueError(f'a{a}: final sheets do not list every view')
    return dict(n=len(final), accept=sum(f['decision'] == 'accept' for f in final.values()))


def finalize(manifest, out, decisions_json):
    """Fill 'final' from views (strictest wins, reason = first reject reason) then run check()."""
    out = Path(out)
    idx = json.loads((out / 'sheets_index.json').read_text())
    doc = json.loads(Path(decisions_json).read_text(), object_pairs_hook=_no_dup_keys)
    rows = taco_rows(manifest)
    final = {}
    for r in rows:
        a = r['annotation_id']
        sheets, reasons = [], []
        for v in doc['views']:
            if a in idx[v['sheet']]['aids']:
                sheets.append(v['sheet'])
                s = v.get('reject', {}).get(str(a))
                if s:
                    reasons.append(s)
        final[str(a)] = dict(decision='reject' if reasons else 'accept', reason='; '.join(dict.fromkeys(reasons)) or None,
                             sheets=sheets, label=r['label'], role=r['role'])
    doc['final'] = final
    Path(decisions_json).write_text(json.dumps(doc, indent=1, ensure_ascii=False))
    return check(manifest, out, decisions_json)


if __name__ == '__main__':
    cmd, a = sys.argv[1], sys.argv[2:]
    if cmd == 'sheets' and len(a) == 3:
        print(len(make_sheets(*a)), 'sheets')
    elif cmd == 'zoom' and len(a) >= 4:
        zoom_sheet(a[0], a[1], a[2], [int(x) for x in a[3:]])
    elif cmd == 'check' and len(a) == 3:
        print(check(*a))
    elif cmd == 'finalize' and len(a) == 3:
        print(finalize(*a))
    else:
        raise SystemExit(__doc__)
