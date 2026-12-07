import json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from test_perception import PerceptionTests
from perception_test import reobserve_selection
T=PerceptionTests();sel=dict(decision='candidate_id_only',id=0)
old=T.regions(10.)
same=reobserve_selection(sel,old,old,10.1,[0]*3,[0]*3,[0]*4,[0]*4)
old=T.regions(11.);older=T.regions(10.95)
backward=reobserve_selection(sel,old,older,11.1,[0]*3,[0]*3,[0]*4,[0]*4)
print(json.dumps(dict(reused_identical_observation=same,fresh_older_than_semantic_frame=backward),indent=2))
assert same['decision']=='fresh_component' and backward['decision']=='fresh_component'
