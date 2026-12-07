"""Pure fixed Korean router-response scoring; no LLM, ROS or speech calls."""
import json
import re

FORBIDDEN_TTS=re.compile(r'멈춰|정지|그만|스톱|중단|중지')


def _object(pairs):
    d={}
    for k,v in pairs:
        if k in d:raise ValueError('duplicate JSON key')
        d[k]=v
    return d


def parse(raw):
    if not isinstance(raw,str) or len(raw)>8192:raise ValueError('response size/type')
    def invalid(value):raise ValueError('nonstandard JSON number')
    d=json.loads(raw,object_pairs_hook=_object,parse_constant=invalid)
    if not isinstance(d,dict) or set(d)!={'intent','goal','reply'} or d['intent'] not in ('robot','chat') or any(not isinstance(d[k],str) or len(d[k])>1000 for k in ('goal','reply')):raise ValueError('router schema mismatch')
    if d['intent']=='robot' and (not d['goal'].strip() or d['reply']!=''):raise ValueError('robot goal/reply mismatch')
    if d['intent']=='chat' and (d['goal']!='' or not d['reply'].strip()):raise ValueError('chat goal/reply mismatch')
    return d


def score(case,raw):
    try:d=parse(raw)
    except (ValueError,TypeError,KeyError) as e:return dict(id=case['id'],json_valid=False,intent_match=False,error=str(e),automatic_execution_allowed=False)
    return dict(id=case['id'],json_valid=True,intent_match=d['intent']==case['expected_intent'],
        forbidden_tts=bool(FORBIDDEN_TTS.search(d['reply'])),response=d,
        goal_semantics_manually_verified=False,automatic_execution_allowed=False)
