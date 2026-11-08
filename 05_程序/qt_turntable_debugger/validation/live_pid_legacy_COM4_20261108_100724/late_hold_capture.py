"""D5 observer for delayed arrival dropouts; no actuator/parameter requests."""
import sys
import time
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import PositionCapture


class LateHoldCapture(PositionCapture):
    def __init__(self,*args):
        super().__init__(*args)
        self.arrived_once=False
        self.crossed_once=False
        self.arrival_tick=None
        self.arrival_basic_time=None

    def trigger(self,run,reason,now,delay=.8):
        # Keep the ring rolling through a normal first landing. Freeze on a
        # subsequent departure, a >2 arcsec initial excursion, or hold end.
        if reason in ('target_crossing','in_position','motion_end_without_trigger'):
            return
        super().trigger(run,reason,now,delay)

    def step(self,run,now=None,finish=False):
        now=time.monotonic() if now is None else now
        d=run.d[0]
        matching=abs((d['target']-self.target+180)%360-180)<1e-5
        if self.state=='recording' and matching:
            error=(self.target-d['angle']+180)%360-180
            observations=[('D0',error)]
            basic=getattr(run,'basic',None)
            basic_time=getattr(run,'basic_time',0)
            # D0 is slower than the 100Hz basic reply. A short holding spike
            # can reset the 50ms arrival timer without appearing in D0 at all.
            basic_valid=(basic is not None and 'angle0' in basic and
                basic_time>getattr(self,'arm_host',0) and 0<=now-basic_time<.2 and
                basic.get('status0',0)&0x2f==0x20)
            if basic_valid:
                observations.append(('basic',(self.target-basic['angle0']+180)%360-180))
            arrived=d['in_position'] or (basic_valid and not d['busy'] and basic['status0']&64)
            if arrived and not self.arrived_once:
                self.arrived_once=True
                self.arrival_tick=d['tick']
                self.arrival_basic_time=basic_time
                run.event('late_hold_observer_first_arrival',capture_id=self.capture_id)
            if any(-self.direction*e>0 for _,e in observations):
                self.crossed_once=True
            if self.trigger_reason is None:
                for source,e in observations:
                    reason=None
                    if self.crossed_once and -self.direction*e>2/3600:
                        reason='excursion_above_2arcsec'
                    elif (self.arrived_once and abs(e)>1/3600 and
                          # A basic arrival must not turn an older cached D0
                          # approach sample into a false post-arrival dropout.
                          ((source=='D0' and (self.arrival_tick is None or
                            0<((d['tick']-self.arrival_tick)&0xffffffff)<0x80000000)) or
                           (source=='basic' and (self.arrival_basic_time is None or
                            basic_time>self.arrival_basic_time)))):
                        reason='arrival_departure_above_1arcsec'
                    if reason:
                        run.event('late_hold_error_observed',source=source,error_arcsec=e*3600)
                        self.trigger(run,('basic_' if source=='basic' else '')+reason,now)
                        break
                if self.trigger_reason is None and finish:
                    self.trigger(run,'hold_end_without_excursion',now,delay=0)
        super().step(run,now=now,finish=finish)
