"""Pure continuous sampled-zero window, with separate receive and source clocks."""
import math


class ZeroWindow:
    def __init__(self,start_receive,start_source,max_gap=.2,hold=.3):
        self.start_receive,self.start_source=start_receive,start_source
        self.max_gap,self.hold=max_gap,hold
        self.last_receive=self.last_source=self.last_sequence=None
        self.zero_receive=self.zero_source=None
        self.reason='empty'

    def add(self,receive_t,source_t,sequence,source_now,is_zero):
        finite=all(isinstance(v,(float,int)) and not isinstance(v,bool) and math.isfinite(v)
                   for v in (receive_t,source_t,source_now))
        if not finite or type(sequence) is not int or sequence<0 or type(is_zero) is not bool:
            self.zero_receive=self.zero_source=None;self.reason='invalid_observation_type_or_value'
            return
        fresh=finite and 0<=source_now-source_t<=self.max_gap
        forward=(self.last_receive is None or receive_t>self.last_receive) and (
            self.last_source is None or source_t>self.last_source) and (
            self.last_sequence is None or type(sequence) is int and sequence>self.last_sequence)
        gap=bool(self.last_receive is not None and receive_t-self.last_receive>self.max_gap) or bool(
            self.last_source is not None and source_t-self.last_source>self.max_gap)
        valid=(fresh and forward and type(sequence) is int and is_zero is True
               and receive_t>self.start_receive and source_t>self.start_source)
        if not valid or gap:
            self.zero_receive=self.zero_source=None
            self.reason='gap_or_invalid_or_nonzero'
        if finite and type(sequence) is int:
            self.last_receive=max(receive_t,self.last_receive if self.last_receive is not None else receive_t)
            self.last_source=max(source_t,self.last_source if self.last_source is not None else source_t)
            self.last_sequence=max(sequence,self.last_sequence if self.last_sequence is not None else sequence)
        if valid and self.zero_receive is None:
            self.zero_receive,self.zero_source=receive_t,source_t
            self.reason='new_zero_window'

    def ready(self,receive_now,source_now):
        if not all(type(v) in (float,int) and math.isfinite(v) for v in (receive_now,source_now)):return False
        return (self.zero_receive is not None and self.zero_source is not None
                and 0<=receive_now-self.last_receive<=self.max_gap
                and 0<=source_now-self.last_source<=self.max_gap
                and self.last_receive-self.zero_receive>=self.hold-1e-9
                and self.last_source-self.zero_source>=self.hold-1e-9)
