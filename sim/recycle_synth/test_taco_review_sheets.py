import json, tempfile, unittest
from pathlib import Path
import taco_review_sheets as m


def row(aid, label='can', role='train', wh=(200, 200), exif=False):
    return dict(dataset='TACO', annotation_id=aid, label=label, role=role, crop_wh=list(wh), needs_review=exif)


class CheckTests(unittest.TestCase):
    def setUp(self):
        self.t = tempfile.TemporaryDirectory()
        d = self.d = Path(self.t.name)
        rows = [row(1), row(2, 'pack'), row(3, exif=True), row(4, wh=(60, 200))]
        (d / 'm.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
        sheets = {'S1_00.jpg': ('S1', [1, 2, 3, 4]), 'S2_00.jpg': ('S2', [2]), 'S3_00.jpg': ('S3', [3]), 'Z_00.jpg': ('Z', [4])}
        idx = {}
        for n, (k, aids) in sheets.items():
            (d / n).write_bytes(n.encode())
            idx[n] = dict(sha256=m.sha(d / n), kind=k, aids=aids)
        (d / 'sheets_index.json').write_text(json.dumps(idx))
        self.idx = idx

    def tearDown(self):
        self.t.cleanup()

    def view(self, n, **kw):
        return dict(sheet=n, sha256=self.idx[n]['sha256'], **kw)

    def doc(self, views):
        p = self.d / 'dec.json'
        p.write_text(json.dumps(dict(reviewer=m.REVIEWER, product_identity_verified=False, views=views)))
        return p

    def good_views(self):
        return [self.view('S1_00.jpg', zoom=[4]), self.view('S2_00.jpg', reject={'2': 'plastic wrap, not carton'}),
                self.view('S3_00.jpg'), self.view('Z_00.jpg')]

    def test_finalize_strictest_and_pass(self):
        p = self.doc(self.good_views())
        res = m.finalize(self.d / 'm.jsonl', self.d, p)
        self.assertEqual(res, dict(n=4, accept=3))
        f = json.loads(p.read_text())['final']
        self.assertEqual(f['2']['decision'], 'reject')
        self.assertEqual(sorted(f['2']['sheets']), ['S1_00.jpg', 'S2_00.jpg'])

    def test_missing_required_views_fail(self):
        for drop in ('S2_00.jpg', 'S3_00.jpg', 'Z_00.jpg'):
            p = self.doc([v for v in self.good_views() if v['sheet'] != drop])
            with self.assertRaises(ValueError, msg=drop):
                m.finalize(self.d / 'm.jsonl', self.d, p)

    def test_unanswered_zoom_fails(self):
        vs = self.good_views()
        vs[3] = self.view('Z_00.jpg', zoom=[4])
        with self.assertRaises(ValueError):
            m.finalize(self.d / 'm.jsonl', self.d, self.doc(vs))

    def test_sheet_sha_mismatch_and_wrong_cited_sha_fail(self):
        vs = self.good_views()
        vs[0]['sha256'] = '0' * 64
        with self.assertRaises(ValueError):
            m.finalize(self.d / 'm.jsonl', self.d, self.doc(vs))
        (self.d / 'S3_00.jpg').write_bytes(b'changed')
        with self.assertRaises(ValueError):
            m.check(self.d / 'm.jsonl', self.d, self.doc(self.good_views()))

    def test_missing_extra_duplicate_and_lenient_final_fail(self):
        p = self.doc(self.good_views())
        m.finalize(self.d / 'm.jsonl', self.d, p)
        good = json.loads(p.read_text())
        bad = dict(good, final={k: v for k, v in good['final'].items() if k != '1'})
        p.write_text(json.dumps(bad))
        with self.assertRaises(ValueError):          # missing aid
            m.check(self.d / 'm.jsonl', self.d, p)
        bad = dict(good, final=dict(good['final'], **{'9': good['final']['1']}))
        p.write_text(json.dumps(bad))
        with self.assertRaises(ValueError):          # extra aid
            m.check(self.d / 'm.jsonl', self.d, p)
        bad = json.loads(json.dumps(good))
        bad['final']['2']['decision'] = 'accept'
        p.write_text(json.dumps(bad))
        with self.assertRaises(ValueError):          # S2 reject overridden
            m.check(self.d / 'm.jsonl', self.d, p)
        txt = json.dumps(good)
        p.write_text(txt.replace('"final": {', '"final": {"1": {"decision": "accept"}, ', 1))
        with self.assertRaises(ValueError):          # duplicate key
            m.check(self.d / 'm.jsonl', self.d, p)

    def test_reject_needs_reason_and_aid_must_be_on_sheet(self):
        vs = self.good_views()
        vs[1] = self.view('S2_00.jpg', reject={'2': ''})
        with self.assertRaises(ValueError):
            m.finalize(self.d / 'm.jsonl', self.d, self.doc(vs))
        vs = self.good_views()
        vs[2] = self.view('S3_00.jpg', reject={'1': 'not on this sheet'})
        with self.assertRaises(ValueError):
            m.finalize(self.d / 'm.jsonl', self.d, self.doc(vs))

    def test_reviewer_label_required(self):
        p = self.doc(self.good_views())
        d = json.loads(p.read_text())
        d['product_identity_verified'] = True
        p.write_text(json.dumps(d))
        with self.assertRaises(ValueError):
            m.finalize(self.d / 'm.jsonl', self.d, p)


if __name__ == '__main__':
    unittest.main()
