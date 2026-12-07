#!/usr/bin/env python3
"""index_v3 + TACO visual-review decisions -> index_v4 (metadata only, no training). Lv3 L3-19 C1~C4.

  regroup-list <index_v3 manifest.jsonl> <out.json>
      Writes the batch_6 white-desk regroup list (aid, source_member, role/group from -> to, reason) computed
      from the approved photo set DESK_PHOTOS. Review it, then pass it to build.
  build <index_v3 dir> <taco_review dir> <regroup.json> <cross_dataset_visual_check.json> <out_dir>
      Stops before creating out_dir unless: decisions.json SHA == DECISIONS_SHA, taco_review_sheets.check passes,
      and regroup.json equals the list recomputed from index_v3 (C1). Then:
        accept -> review_status=accepted_visual, eval_included=True
        reject -> review_status=excluded_visual, excluded=True, eval_included=False, reason + reason_code (C2, C3)
        label never changes; every TACO row keeps training_eligible=False and training_candidate=False.
        desk set -> one group taco:batch_6/white_desk_set, role train, role_changes with the reason (C4).
      WaRP rows are copied byte-identical (same JSON object). Inputs are never modified.
"""
import json, sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from external_dataset_v3 import ROLES, check_visual, sha, validate   # noqa: E402
from taco_review_r5 import bucket                                    # noqa: E402
from taco_review_sheets import check as review_check                 # noqa: E402

DECISIONS_SHA = '8702e42a0278b2e232bd797d8f44aacfd37a87ba33df473de3e564e000387f25'   # approved in L3-19
DESK_GROUP = 'taco:batch_6/white_desk_set'
DESK_PHOTOS = tuple(f'TACO/data/batch_6/{n:06d}.JPG' for n in (10, 15, 17, 21, 22, 39, 56, 58, 59, 60, 76, 85, 104))
DESK_REASON = 'same physical objects (white-desk set); object-level leak; not caught by dHash (L3-19 Q3/C4)'
# C3: pet rejects whose reason is the bottle's appearance (kept separate so a labelled-product decision can
# revisit them later; never usable as negatives).
PET_SLEEVE = {2370, 1339, 1742, 2376, 2637, 2688, 3874, 3875, 3987, 4672}
PET_OPAQUE = {178, 4298, 73, 2274}
LIMIT_V4 = ('dHash photo-level merging does not catch the same object shot with a different composition. Object-level '
            'leakage was checked visually only for the batch_6 white-desk set; other batches were not checked.')


def reason_code(aid, label, reason):
    if aid in PET_SLEEVE:
        return 'pet_full_sleeve'
    if aid in PET_OPAQUE:
        return 'pet_opaque_body'
    b = bucket(reason)
    if b == 'sleeved_or_opaque_not_clear_pet':
        raise ValueError(f'a{aid}: sleeve/opaque reason not in the reviewed C3 lists')
    return b


def desk_regroup(rows):
    """Approved desk photos plus every row sharing a v3 group with them (closure). Fails if the closure adds photos."""
    taco = [r for r in rows if r['dataset'] == 'TACO']
    groups = {r['source_group'] for r in taco if r['source_member'] in DESK_PHOTOS}
    members = [r for r in taco if r['source_group'] in groups or r['source_member'] in DESK_PHOTOS]
    extra = {r['source_member'] for r in members} - set(DESK_PHOTOS)
    if extra:
        raise ValueError(f'desk groups pull in unapproved photos {sorted(extra)}')
    if {r['source_member'] for r in members} != set(DESK_PHOTOS):
        raise ValueError('approved desk photo missing from index')
    return sorted((dict(annotation_id=r['annotation_id'], source_member=r['source_member'], label=r['label'],
                        role_from=r['role'], role_to='train', group_from=r['source_group'], group_to=DESK_GROUP,
                        reason=DESK_REASON) for r in members), key=lambda e: e['annotation_id'])


def load_rows(path):
    return [json.loads(l) for l in Path(path).read_text().splitlines()]


def apply_review(r, f):
    if f['label'] != r['label'] or f['role'] != r['role']:
        raise ValueError(f"a{r['annotation_id']}: decision label/role differs from index_v3")
    v = dict(r, training_eligible=False, training_candidate=False, review_approval_pending=False,
             review_sheets=f['sheets'], reviewer='Claude 시트 육안(사용자 검토 아님)', product_identity_verified=False)
    if f['decision'] == 'accept':
        v.update(review_status='accepted_visual', excluded=False, eval_included=True)
    elif f['decision'] == 'reject':
        v.update(review_status='excluded_visual', excluded=True, eval_included=False, reject_reason=f['reason'],
                 reason_code=reason_code(r['annotation_id'], r['label'], f['reason']), usable_as_negative=False)
    else:
        raise ValueError('unknown decision')
    return v


def build(v3_dir, review_dir, regroup_json, visual_json, out, decisions_sha=None):
    v3_dir, review_dir, out = Path(v3_dir), Path(review_dir), Path(out)
    if out.exists():
        raise FileExistsError(str(out))
    manifest, decisions = v3_dir / 'manifest.jsonl', review_dir / 'decisions.json'
    if sha(decisions) != (decisions_sha or DECISIONS_SHA):
        raise ValueError('decisions.json SHA differs from the approved one')
    review_check(manifest, review_dir, decisions)
    rows = load_rows(manifest)
    want = desk_regroup(rows)
    if json.loads(Path(regroup_json).read_text()) != want:
        raise ValueError('regroup list differs from the approved desk set')
    final = {int(k): v for k, v in json.loads(decisions.read_text())['final'].items()}
    taco_ids = {r['annotation_id'] for r in rows if r['dataset'] == 'TACO'}
    if set(final) != taco_ids:
        raise ValueError('decisions do not cover TACO rows exactly')
    move = {e['annotation_id']: e for e in want}
    new = []
    for r in rows:
        if r['dataset'] != 'TACO':
            new.append(r)
            continue
        v = apply_review(r, final[r['annotation_id']])
        e = move.get(r['annotation_id'])
        if e:
            v.update(role=e['role_to'], source_group=e['group_to'], merged_group=e['group_to'])
        new.append(v)
    result = validate(new)
    result['cross_dataset_visual_checked'] = check_visual(result['cross_dataset_dhash_pairs_need_visual_check'], visual_json)
    taco = [r for r in new if r['dataset'] == 'TACO']
    labels, roles = ('can', 'pet', 'pack', 'other'), ('train', 'dev', 'holdout')
    accepted = {lab: {ro: sum(r['label'] == lab and r['role'] == ro and r['eval_included'] for r in taco) for ro in roles}
                for lab in labels}
    role_changes = [e for e in want if e['role_from'] != e['role_to']]
    out.mkdir(parents=True, exist_ok=False)
    for role in ROLES:
        (out / f'{role}.jsonl').write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in new if r['role'] == role))
    (out / 'manifest.jsonl').write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in new))
    (out / 'taco_regroup_v4.json').write_text(json.dumps(dict(desk_set=want, role_changes=role_changes), indent=1,
                                                         ensure_ascii=False))
    result.update(status='taco_visually_reviewed_not_training_approved',
                  taco_review=dict(accept=sum(r['eval_included'] for r in taco), reject=sum(r['excluded'] for r in taco),
                                   reason_codes=dict(Counter(r['reason_code'] for r in taco if r['excluded']).most_common())),
                  taco_accepted_label_role=accepted, taco_role_changes_v4=len(role_changes),
                  taco_desk_set_rows=len(want), training_candidates=dict(result['training_candidates']),
                  input_sha256={str(p): sha(p) for p in (manifest, decisions, review_dir / 'sheets_index.json',
                                                         Path(regroup_json), Path(visual_json))},
                  model_selection_allowed=False, training_executed=False, holdout_predictions=0,
                  limitations=('TACO crops were reviewed only by Claude looking at sheets (not the user); '
                               'product_identity_verified=false; training_candidate stays false until a separate '
                               'approval. Outdoor litter, not our products or wrist-camera view. No relabel: rejected '
                               'crops are excluded, never negatives; pet_full_sleeve rejects may be revisited only by a '
                               'separate decision for the labelled product. EXIF crops: bbox/crop matched on all 250 '
                               'S3 views. WaRP reference_val33 stays reference only. dHash grouping only catches '
                               'near-identical re-shots, so TACO holdout independence is photo-level + near-reshot '
                               'merge + the visually found batch_6 desk set; all TACO holdout/dev batches also occur '
                               'in train (L3-12 C3). ' + LIMIT_V4 + ' TACO dev/holdout numbers are not a sole go/stop '
                               'criterion; report them beside WaRP and our own real-object results (L3-13).'))
    (out / 'registry.json').write_text(json.dumps(result, indent=2, ensure_ascii=False))
    print(json.dumps({k: v for k, v in result.items() if k not in ('input_sha256', 'dataset_role_label')}, indent=1,
                     ensure_ascii=False))
    return result


if __name__ == '__main__':
    cmd, a = sys.argv[1], sys.argv[2:]
    if cmd == 'regroup-list' and len(a) == 2:
        if Path(a[1]).exists():
            raise FileExistsError(a[1])
        Path(a[1]).write_text(json.dumps(desk_regroup(load_rows(a[0])), indent=1, ensure_ascii=False))
    elif cmd == 'build' and len(a) == 5:
        build(*a)
    else:
        raise SystemExit(__doc__)
