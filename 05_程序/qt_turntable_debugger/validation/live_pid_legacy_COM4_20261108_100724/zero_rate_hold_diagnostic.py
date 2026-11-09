"""Bounded CH0 velocity-to-zero diagnostic; no position-loop or PID changes."""
from pathlib import Path
import argparse
import copy
import json
import sys
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import TuningRun,Port,control,query,capture_command,wrap


class ZeroRateHold(TuningRun):
    def guard(self):
        super().guard()
        if not self.armed or getattr(self,'hold_anchor',None) is None:
            return
        if self.basic['status0']&15!=1:
            raise RuntimeError('Unexpected mode during zero-rate observation')
        drift=wrap(self.d[0]['angle']-self.hold_anchor)
        basic_drift=wrap(self.basic['angle0']-self.hold_anchor)
        if max(abs(drift),abs(basic_drift))>.05:
            raise RuntimeError('Zero-rate drift exceeded planned0.05deg bound')
        now=time.monotonic()
        if self.freeze_due is None and max(abs(drift),abs(basic_drift))>1/3600:
            self.freeze_due=now+.8
            self.event('zero_hold_capture_trigger',drift_arcsec=basic_drift*3600,capture_id=self.ident)
        if self.freeze_due is not None and not self.freeze_sent and now>=self.freeze_due:
            self.freeze_sent=True
            self.send(capture_command(1,self.ident),'Freeze CH0 zero-hold diagnostic only')

    def execute(self,direction,nominal_stop_angle=None,test_speed=1):
        result={}
        self.ignore_ch2_position=True
        self.hold_anchor=None
        self.freeze_due=None
        self.freeze_sent=False
        self.ident=None
        self.port=Port()
        try:
            self.pump(1.3)
            self.require()
            if not (self.d[0]['enabled'] and self.basic['status2']&32 and
                    abs(self.d[0]['velocity'])<.1 and abs(self.d[0]['command'])<.01):
                raise RuntimeError('Quiet CH0 with both enabled required')
            for key,value in dict(velocity_kp=.4,velocity_ki=25.2,velocity_kd=0,
                                  position_kp=8,position_kd=0,lpf=.5,shape=1,
                                  velocity_acc=10,velocity_jerk=10).items():
                if abs(self.p[0][key]-value)>1e-5:
                    raise RuntimeError('Unexpected '+key)
            result['initial']=copy.deepcopy(dict(debug=self.d,parameters=self.p,basic=self.basic))
            self.initial=dict(angle0=self.d[0]['angle'],angle2=self.basic['angle2'],enabled2=True)
            if test_speed not in (.02,1):raise RuntimeError('Unplanned diagnostic speed')
            duration=60.8 if test_speed==.02 else 10.8
            if nominal_stop_angle is not None:
                delta=wrap(nominal_stop_angle-self.d[0]['angle'])
                if direction*delta<(1 if test_speed==.02 else 2) or abs(delta)>120:
                    raise RuntimeError('Nominal rate stop outside planned2..120deg direction')
                duration=abs(delta)/test_speed
                if test_speed==.02 and duration>100:raise RuntimeError('Low-rate duration above plan')
            self.displacement_bound=duration*test_speed+4.2
            self.armed=True
            self.zero()
            self.event('rate_diagnostic_start',direction=direction,
                       nominal_command_seconds=duration,nominal_stop_angle=nominal_stop_angle,speed=direction*test_speed)
            self.send(control(0x69,direction*test_speed,10),'CH0 '+str(test_speed)+'deg/s before zero-rate diagnostic')
            # Nominal S-ramp acceleration/deceleration displacements cancel.
            # This is a timed velocity diagnostic, not a position-accuracy leg.
            # Include the0.8s capture-arm/query interval in the planned travel.
            self.pump(5,True)
            self.event('rate_measurement_start',speed=direction*test_speed)
            self.pump(duration-5-.8,True)
            old=self.p[0]['capture_id']
            self.send(capture_command(0),'Arm CH0 rolling1kHz before rate-to-zero')
            self.pump(.3,True)
            self.send(query(),'Confirm diagnostic capture')
            self.pump(.5,True)
            self.ident=self.p[0]['capture_id']
            if self.ident==old or self.p[0]['capture_state']!=1:
                raise RuntimeError('Diagnostic capture not armed')
            self.event('rate_measurement_end',speed=direction*test_speed)
            self.event('zero_command_start',capture_id=self.ident)
            self.zero()
            self.hold_anchor=self.d[0]['angle']
            self.event('zero_hold_start',anchor_angle=self.hold_anchor,direction=direction)
            self.pump(45,True)
            self.event('zero_hold_end',anchor_angle=self.hold_anchor)
            if not self.freeze_sent:
                self.freeze_sent=True
                self.send(capture_command(1,self.ident),'Freeze end of CH0 zero-rate observation')
            self.pump(.7,True)
            self.send(query(),'Read final zero-rate diagnostic state')
            self.pump(.6,True)
            self.require()
            if self.p[0]['capture_state']!=3:
                raise RuntimeError('Diagnostic capture freeze not confirmed')
            result['status']='completed'
        except BaseException as error:
            result.update(status='failed',error=repr(error))
            if self.armed:
                try:
                    self.send(control(0x62),'Diagnostic guard: stop CH0 only')
                    if self.ident is not None:
                        self.send(capture_command(1,self.ident),'Freeze pre-guard diagnostic')
                    self.pump(.3)
                except Exception as stop:
                    result['stop_error']=repr(stop)
        finally:
            result.update(debug=self.d,parameters=self.p,basic=self.basic,events=self.events,tx=self.tx)
            self.raw.close()
            self.port.close()
            self.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
            print('RESULT',json.dumps({k:result.get(k) for k in ('status','error','stop_error')}),flush=True)
        return result.get('status')=='completed'


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--direction',type=int,choices=[-1,1],required=True)
    ap.add_argument('--tag',required=True)
    ap.add_argument('--nominal-stop-angle',type=float,choices=[10,100])
    ap.add_argument('--test-speed',type=float,choices=[.02,1],default=1)
    args=ap.parse_args()
    sys.exit(0 if ZeroRateHold(Path(__file__).resolve().parent,args.tag).execute(
        args.direction,args.nominal_stop_angle,args.test_speed) else 1)
