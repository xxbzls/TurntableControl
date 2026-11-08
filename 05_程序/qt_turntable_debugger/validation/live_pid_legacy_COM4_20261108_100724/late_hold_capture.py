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
            if d['in_position'] and not self.arrived_once:
                self.arrived_once=True
                run.event('late_hold_observer_first_arrival',capture_id=self.capture_id)
            if -self.direction*error>0:
                self.crossed_once=True
            if self.trigger_reason is None:
                if self.crossed_once and -self.direction*error>2/3600:
                    self.trigger(run,'excursion_above_2arcsec',now)
                elif self.arrived_once and abs(error)>1/3600:
                    self.trigger(run,'arrival_departure_above_1arcsec',now)
                elif finish:
                    self.trigger(run,'hold_end_without_excursion',now,delay=0)
        super().step(run,now=now,finish=finish)
