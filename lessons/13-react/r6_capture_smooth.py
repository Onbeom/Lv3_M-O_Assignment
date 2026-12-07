"""Smooth unfold: preserve joint order/path, use the motor profile for each full monotonic segment."""
import sys
import r6_capture_move as Base


def coalesce(start, waypoints):
    result=[];prev=list(start);joint=None;direction=0;first=0
    for i,w in enumerate(waypoints):
        moved=[j for j in range(4) if w[j]!=prev[j]]
        if len(moved)!=1:raise ValueError('smooth unfold requires single-joint path segments')
        j=moved[0];d=1 if w[j]>prev[j] else -1
        if j!=joint or d!=direction:
            if joint is not None:result.append((first,i-1,list(prev)))
            first=i;joint=j;direction=d
        prev=list(w)
    if joint is not None:result.append((first,len(waypoints)-1,list(prev)))
    return result


class SmoothMover(Base.Mover):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        if self.plan['kind']!='unfold' or not self.operator_watch:
            raise ValueError('smooth mode requires unfold --operator-watch')

    def preflight(self):
        super().preflight()
        original=self.plan['waypoints'];exp=self.plan['expected_current_ma']
        segments=coalesce(self.plan['start_ticks'],original)
        self.plan['waypoints']=[w for _,_,w in segments]
        self.plan['expected_current_ma']=[exp[0]]+[[max(row[j] for row in exp[a:b+2]) for j in range(4)] for a,b,_ in segments]
        self.ev('smooth_unfold',original_waypoints=len(original),continuous_segments=len(segments),
                motor_velocity=Base.PROFILE_VEL,motor_acceleration=Base.PROFILE_ACC,
                note='same joint order and monotonic path; settle only at joint/direction changes')


def main():
    if '--operator-watch' not in sys.argv:
        raise SystemExit('smooth unfold requires --operator-watch')
    Base.Mover=SmoothMover
    return Base.main()

if __name__=='__main__':raise SystemExit(main())
