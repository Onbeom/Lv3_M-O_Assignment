import json, tempfile, unittest
from pathlib import Path
from external_dataset_v3 import build, check_visual, normalize_taco, regroup_taco, role_for, validate


def find_groups(role, n, start=0):
    out, i = [], start
    while len(out) < n:
        g = f'taco:batch_1/{i:06d}.jpg'
        if role_for(g) == role:
            out.append(g)
        i += 1
    return out


def taco_row(group, aid, dh='0000000000000000', label='pet'):
    return dict(path=f'crops/taco_{aid:05d}_{label}.jpg', label=label, source='taco_zenodo_3587843', license='CC-BY-4.0',
                source_member='TACO/data/' + group.split(':', 1)[1], split_group=group, role=role_for(group),
                annotation_id=aid, crop_sha256=f'sha{aid}', dhash=dh, review_status='unreviewed', training_eligible=False,
                depth=None, intrinsics=None, pose=None, action=None)


def warp_row(id, role, dh='ffffffffffffffff', group=None):
    return dict(id=id, dataset='WaRP-C', license='CC0-1.0', role=role, label='can', sha256='w' + id, dhash=dh,
                source_group=group or 'warp:' + id, training_candidate=role == 'train')


class RegroupTests(unittest.TestCase):
    def test_cross_role_crop_duplicate_merged_into_one_role(self):
        tr, = find_groups('train', 1)
        ho, = find_groups('holdout', 1)
        rows, rec = regroup_taco([taco_row(tr, 1), taco_row(ho, 2, '0000000000000003')], {})
        self.assertEqual(len({r['role'] for r in rows}), 1)
        self.assertEqual(rows[0]['role'], role_for(min(tr, ho)))
        self.assertEqual(len(rec['role_changes']), 1)

    def test_source_photo_similarity_merges_groups(self):
        tr, = find_groups('train', 1)
        dv, = find_groups('dev', 1)
        a, b = taco_row(tr, 1, '00000000ffffffff'), taco_row(dv, 2, 'ffffffff00000000')
        src = {a['source_member']: dict(dh16='0' * 64), b['source_member']: dict(dh16='0' * 63 + 'f')}
        rows, rec = regroup_taco([a, b], src)
        self.assertEqual(rows[0]['merged_group'], rows[1]['merged_group'])
        self.assertEqual(rows[0]['role'], rows[1]['role'])
        far = {a['source_member']: dict(dh16='0' * 64), b['source_member']: dict(dh16='f' * 64)}
        rows, rec = regroup_taco([a, b], far)
        self.assertEqual([r['role'] for r in rows], ['train', 'dev'])
        self.assertEqual(rec['role_changes'], [])

    def test_unmerged_groups_keep_role_and_bad_seed_rejected(self):
        gs = find_groups('train', 2) + find_groups('holdout', 1)
        rows = [taco_row(g, i, f'{(1 << (i * 20)) - 1:016x}') for i, g in enumerate(gs, 1)]
        out, rec = regroup_taco(rows, {})
        self.assertEqual([r['role'] for r in out], [r['role'] for r in rows])
        bad = dict(rows[0], role='holdout')
        with self.assertRaises(ValueError):
            regroup_taco([bad], {})


class ValidateTests(unittest.TestCase):
    def taco(self, role):
        g, = find_groups(role, 1)
        r, _ = regroup_taco([taco_row(g, 7)], {})
        return normalize_taco(r[0])

    def test_taco_never_training_candidate(self):
        t = self.taco('train')
        self.assertFalse(t['training_candidate'])
        self.assertEqual(validate([t, warp_row('a', 'train')])['training_candidates'], {'WaRP-C': 1})
        t['training_candidate'] = True
        with self.assertRaises(ValueError):
            validate([t])
        r = taco_row(find_groups('train', 1)[0], 9)
        r.update(training_eligible=True, merged_group=r['split_group'])
        with self.assertRaises(ValueError):
            normalize_taco(r)

    def test_cross_dataset_near_hash_listed_for_visual_check(self):
        t = self.taco('train')
        res = validate([t, warp_row('h', 'holdout', dh='0000000000000001')])
        self.assertEqual(len(res['cross_dataset_dhash_pairs_need_visual_check']), 1)
        self.assertEqual(validate([t, warp_row('h', 'train', dh='0000000000000001')])['cross_dataset_dhash_pairs_need_visual_check'], [])
        w = warp_row('h', 'holdout', dh='ffffffffffffffff')
        w['sha256'] = t['sha256']
        with self.assertRaises(ValueError):
            validate([t, w])

    def test_taco_internal_near_duplicate_across_roles_fails(self):
        a, b = self.taco('train'), self.taco('holdout')
        b.update(id='taco:other', sha256='other')
        with self.assertRaises(ValueError):
            validate([a, b])

    def test_exact_sha_and_group_across_roles_fail(self):
        a, b = warp_row('a', 'train'), warp_row('b', 'holdout', dh='0000000000000000')
        b['sha256'] = a['sha256']
        with self.assertRaises(ValueError):
            validate([a, b])
        b = warp_row('b', 'holdout', dh='0000000000000000', group=a['source_group'])
        with self.assertRaises(ValueError):
            validate([a, b])

    def test_warp_internal_legacy_near_dup_reported_not_failed(self):
        a, b = warp_row('a', 'train'), warp_row('b', 'reference_val')
        self.assertEqual(validate([a, b])['warp_internal_near_dup_cross_role'], [['a', 'b']])


class VisualCheckTests(unittest.TestCase):
    P = [dict(a='warp_expand:x', b='taco:a1', roles=['train', 'holdout'], d=6)]

    def write(self, d, pairs):
        p = Path(d) / 'v.json'
        p.write_text(json.dumps(dict(pairs=pairs)))
        return p

    def test_exact_match_passes_any_order(self):
        with tempfile.TemporaryDirectory() as d:
            v = self.write(d, [dict(a='taco:a1', b='warp_expand:x', dhash=6, decision='different_objects')])
            self.assertEqual(check_visual(self.P, v), 1)
            self.assertEqual(check_visual([], self.write(d, [])), 0)

    def test_unrecorded_extra_or_same_object_fails(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):          # pair without record
                check_visual(self.P, self.write(d, []))
            with self.assertRaises(ValueError):          # stale record (pair gone / distance changed)
                check_visual(self.P, self.write(d, [dict(a='taco:a1', b='warp_expand:x', dhash=5, decision='different_objects')]))
            with self.assertRaises(ValueError):          # same_object has no role-alignment path
                check_visual(self.P, self.write(d, [dict(a='taco:a1', b='warp_expand:x', dhash=6, decision='same_object')]))
            rec = dict(a='taco:a1', b='warp_expand:x', dhash=6, decision='different_objects')
            with self.assertRaises(ValueError):          # duplicate record
                check_visual(self.P, self.write(d, [rec, rec]))


class BuildTests(unittest.TestCase):
    def test_build_refuses_existing_stale_hash_and_unrecorded_pair(self):
        with tempfile.TemporaryDirectory() as d:
            d = Path(d)
            g, = find_groups('train', 1)
            (d / 'taco.jsonl').write_text(json.dumps(taco_row(g, 1)) + '\n')
            (d / 'warp.jsonl').write_text(json.dumps(warp_row('a', 'train')) + '\n')
            (d / 'v.json').write_text(json.dumps(dict(pairs=[])))
            (d / 'sh.json').write_text(json.dumps(dict(taco_manifest_sha256='stale', sources={})))
            with self.assertRaises(ValueError):
                build(d / 'warp.jsonl', d / 'taco.jsonl', d / 'sh.json', d / 'v.json', d / 'out1')
            import external_dataset_v3 as m
            (d / 'sh.json').write_text(json.dumps(dict(taco_manifest_sha256=m.sha(d / 'taco.jsonl'), sources={})))
            res = build(d / 'warp.jsonl', d / 'taco.jsonl', d / 'sh.json', d / 'v.json', d / 'out2')
            self.assertEqual(res['total'], 2)
            self.assertEqual(res['training_candidates'], {'WaRP-C': 1})
            self.assertIn(str(d / 'v.json'), res['input_sha256'])
            with self.assertRaises(FileExistsError):
                build(d / 'warp.jsonl', d / 'taco.jsonl', d / 'sh.json', d / 'v.json', d / 'out2')
            # a cross-dataset near-hash pair with no visual record -> nothing written
            (d / 'warp.jsonl').write_text(json.dumps(warp_row('h', 'holdout', dh='0000000000000001')) + '\n')
            with self.assertRaises(ValueError):
                build(d / 'warp.jsonl', d / 'taco.jsonl', d / 'sh.json', d / 'v.json', d / 'out3')
            self.assertFalse((d / 'out3').exists())


if __name__ == '__main__':
    unittest.main()
