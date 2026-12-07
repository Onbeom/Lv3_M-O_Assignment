import json
from pathlib import Path
import tempfile
import unittest
import recycle_reject_calib as c

PATH=dict(freeze_sha256='f'*64,preprocessing_spec_sha256='p'*64,model_revision='4cde9d20')
GRID=[2.0,1.5,1.0,0.5,0.0]


def frame(uid,truth,raw,i=0):
    return dict(id=f'{uid}/{i}',role='calibration',source_group='run:'+uid,sha256=f'{uid}-{i}',unit_id=uid,truth=truth,raw_scores=raw)


def fixture(n_non=80,non_peak=0.9,n_tgt=30,frames=3):
    rows=[]
    for u in range(n_non):  # non-target predicted as can with modest score
        rows+=[frame(f'n{u}','distractor',[non_peak,0,0,0.5],i) for i in range(frames)]
    for u in range(n_tgt):
        rows+=[frame(f't{u}','pet',[0,1.8,0,0],i) for i in range(frames)]
    return rows


class RejectCalibTests(unittest.TestCase):
    def test_threshold_by_fixed_sequence(self):
        r=c.calibrate(fixture(),[],'top1',GRID,PATH,{})
        # non-target top1=.9 -> falsely accepted from threshold .5 downward: 2.0,1.5,1.0 pass, .5 fails
        self.assertEqual(r['status'],'calibrated');self.assertEqual(r['threshold'],1.0)
        self.assertEqual([s['threshold'] for s in r['steps']],[2.0,1.5,1.0,0.5])  # stopped at first failure
        self.assertFalse(r['approved']);self.assertFalse(r['secondary_rule_record_only']['used_by_gate'])

    def test_insufficient_units_hold(self):
        r=c.calibrate(fixture(n_non=58),[],'top1',GRID,PATH,{})
        self.assertEqual(r['status'],'insufficient_calibration');self.assertIsNone(r['threshold'])
        self.assertEqual(c.calibrate(fixture(n_non=59),[],'top1',GRID,PATH,{})['status'],'calibrated')

    def test_frames_are_not_independent_units(self):
        rows=[frame('n0','other',[0.1,0,0,1],i) for i in range(100)]+[frame('t0','can',[2,0,0,0])]
        e=c.evaluate(rows,'top1',1.0);self.assertEqual(e['nontarget_units'],1)
        rows[5]['raw_scores']=[1.5,0,0,0]  # one frame of the run accepted -> whole unit is a false accept
        self.assertEqual(c.evaluate(rows,'top1',1.0)['nontarget_unit_false_accepts'],1)

    def test_grid_order_and_no_search_past_failure(self):
        for bad in ([1.0,2.0,0.5],[1.0,1.0],[]):
            with self.assertRaises(ValueError):c.calibrate(fixture(),[],'top1',bad,PATH,{})
        # monotone counts: once a value fails, every looser value fails too; steps never go past it
        r=c.calibrate(fixture(non_peak=2.5),[],'top1',GRID,PATH,{})
        self.assertEqual(r['status'],'insufficient_calibration');self.assertEqual(len(r['steps']),1)

    def test_role_overlap_rejected(self):
        rows=fixture()
        for key,val in (('id','n0/0'),('source_group','run:n0'),('sha256','n0-0')):
            with self.assertRaisesRegex(ValueError,'overlaps'):c.calibrate(rows,[{key:val}],'top1',GRID,PATH,{})
        rows[0]['role']='train'
        with self.assertRaisesRegex(ValueError,'calibration role'):c.calibrate(rows,[],'top1',GRID,PATH,{})
        with self.assertRaises(ValueError):c.calibrate(fixture(),[],'auto',GRID,PATH,{})

    def test_target_confusion_recorded(self):
        rows=fixture();rows[-1]['raw_scores']=[1.9,1.8,0,0]  # pet frame accepted as can
        r=c.calibrate(rows,[],'top1',GRID,PATH,{})
        self.assertEqual(r['steps'][0]['target_units_with_cross_target_confusion'],0)
        self.assertEqual(r['steps'][-1]['target_units_with_cross_target_confusion'],1)

    def test_gate_requires_approval_and_matching_score_path(self):
        with tempfile.TemporaryDirectory() as d:
            d=Path(d);cal=d/'calibration.json';cal.write_text(json.dumps(c.calibrate(fixture(),[],'top1',GRID,PATH,{})))
            app=d/'approval.json'
            hold=lambda raw,path=PATH:c.calibrated_gate(raw,cal,app,path)
            self.assertEqual(hold([2,0,0,0])['decision'],'hold')                  # no approval file
            app.write_text(json.dumps(dict(approved=False,calibration_sha256=c.digest(cal))))
            self.assertEqual(hold([2,0,0,0])['reason'],'calibration_not_approved')
            app.write_text(json.dumps(dict(approved=True,calibration_sha256='0'*64)))
            self.assertEqual(hold([2,0,0,0])['reason'],'calibration_not_approved')
            app.write_text(json.dumps(dict(approved=True,calibration_sha256=c.digest(cal))))
            self.assertEqual(hold([2,0,0,0],dict(PATH,model_revision='other'))['reason'],'score_path_changed')
            self.assertEqual(hold([2,0,0,0],dict(PATH,preprocessing_spec_sha256='x'))['reason'],'score_path_changed')
            self.assertEqual(hold([float('nan'),0,0,0])['decision'],'hold')
            self.assertEqual(hold([0,0,0,3])['decision'],'reject')
            self.assertEqual(hold([1.0,0,0,0])['decision'],'accept')               # tie at threshold accepts
            self.assertEqual(hold([0.99,0,0,0])['decision'],'reobserve')
            # primary is top1: a small margin does not matter to the gate
            self.assertEqual(hold([1.2,1.19,0,0])['decision'],'accept')

    def test_insufficient_calibration_never_decides(self):
        with tempfile.TemporaryDirectory() as d:
            d=Path(d);cal=d/'calibration.json';cal.write_text(json.dumps(c.calibrate(fixture(n_non=20),[],'top1',GRID,PATH,{})))
            app=d/'approval.json';app.write_text(json.dumps(dict(approved=True,calibration_sha256=c.digest(cal))))
            self.assertEqual(c.calibrated_gate([5,0,0,0],cal,app,PATH)['reason'],'insufficient_calibration')

if __name__=='__main__':unittest.main()
