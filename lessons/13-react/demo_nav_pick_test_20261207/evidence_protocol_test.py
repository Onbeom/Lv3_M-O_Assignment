"""TEST causal freshness for a Pi subscribe-only evidence responder. No hardware APIs.
Pi computes sensor age on its own ROS clock. PC includes the entire challenge RTT, conservatively.
The transport must additionally pin the responding ROS endpoint and actual process/boot; no authentication claim.
"""
import copy,math,uuid


def number(x):return type(x) in (int,float) and math.isfinite(x)


class Challenges:
    def __init__(self,boot_id,instance):
        self.boot_id=boot_id;self.instance=instance;self.sent={};self.seq=-1;self.state=None;self.deadline=None
        self.locked=False;self.accepted_t=None
    def request(self,now):
        if self.locked or not number(now):raise ValueError('locked_or_invalid_clock')
        self.sent={k:v for k,v in self.sent.items() if 0<=now-v<=.15}
        nonce=uuid.uuid4().hex;self.sent[nonce]=now;return dict(nonce=nonce)
    def accept(self,d,now):
        if self.locked:raise ValueError('locked')
        try:
            if type(d) is not dict:raise ValueError('malformed')
            nonce=d.get('nonce');sent=self.sent.pop(nonce,None)
            if sent is None or not number(now) or not 0<=now-sent<=.15:raise ValueError('causal_RTT_bound')
            if d.get('boot_id')!=self.boot_id or d.get('instance')!=self.instance:raise ValueError('boot_or_process_changed')
            seq=d.get('seq')
            if type(seq) is not int or seq<=self.seq:raise ValueError('replayed_sequence')
            sensor=d.get('sensors')
            if type(sensor) is not dict or set(sensor)!= {'odom','scan','joints','arm'}:raise ValueError('missing_sensors')
            ages=[]
            for k,m in sensor.items():
                if type(m) is not dict or not number(m.get('age_s')) or not 0<=m['age_s']<=.3:raise ValueError(k+'_source_age')
                if type(m.get('source_seq')) is not int or m['source_seq']<1:raise ValueError(k+'_source_sequence')
                ages.append(m['age_s'])
            remaining=.3-max(ages)-(now-sent)
            if remaining<0:raise ValueError('already_expired_at_receive')
            self.seq=seq;self.state=copy.deepcopy(d);self.deadline=now+remaining;self.accepted_t=now
            return copy.deepcopy(self.state)
        except (ValueError,TypeError,KeyError):
            self.locked=True;self.deadline=None;raise ValueError('evidence_unconfirmed_locked')
    def current(self,now):
        if self.locked or self.state is None or not number(now) or now<self.accepted_t or now>self.deadline:
            raise ValueError('fresh_causal_evidence_required')
        return copy.deepcopy(self.state)
