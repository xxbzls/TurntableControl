"""Matched-angle CH0 voltage/speed identification; fixed PID, no Flash writes."""
from pathlib import Path
import argparse
import copy
import json
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import TuningRun,Port,control,query,wrap
from verify_I1080 import debug_rate


class MatchedSweep(TuningRun):
    def guard(self):
        super().guard()
        if self.armed and getattr(self,'zero_anchor',None) is not None:
            if max(abs(wrap(self.d[0]['angle']-self.zero_anchor)),
                   abs(wrap(self.basic['angle0']-self.zero_anchor)))>.05:
                raise RuntimeError('Zero-rate drift exceeds planned0.05deg')

    def execute(self,speed):
        assert speed in (.5,1)
        result={};self.ignore_ch2_position=True;self.zero_anchor=None
        self.port=Port()
        try:
            self.pump(1.4);self.require()
            if not(self.d[0]['enabled'] and self.basic['status2']&32 and
                   abs(self.d[0]['velocity'])<.1 and abs(self.d[0]['command'])<.01):
                raise RuntimeError('Quiet CH0 and both enabled required')
            for key,value in dict(velocity_kp=.4,velocity_ki=25.2,velocity_kd=0,
                    position_kp=8,position_kd=0,position_acc=10,position_dec=10,
                    position_jerk=10,velocity_acc=10,velocity_jerk=10,lpf=.5,shape=1).items():
                if abs(self.p[0][key]-value)>1e-5:raise RuntimeError('Unexpected '+key)
            result['initial']=copy.deepcopy(dict(debug=self.d,parameters=self.p,basic=self.basic))
            start=10-5*speed;delta=wrap(start-self.d[0]['angle'])
            if abs(delta)>6:raise RuntimeError('Setup outside planned6deg')
            self.initial=dict(angle0=self.d[0]['angle'],angle2=self.basic['angle2'],enabled2=True)
            self.motion_delta=delta;self.displacement_bound=abs(delta)+.5;self.armed=True
            self.event('setup_position',target=start,vmax=1)
            self.send(control(0x61,start,1),'CH0 calibration setup only; not position acceptance')
            self.motion_time=time.monotonic();self.pump(abs(delta)+12,True);self.require()
            if abs(wrap(self.d[0]['angle']-start))>.002:raise RuntimeError('Setup angle not reached')
            self.motion_delta=None;self.motion_time=None
            self.initial=dict(angle0=self.d[0]['angle'],angle2=self.basic['angle2'],enabled2=True)
            self.displacement_bound=10*speed+5
            self.send(debug_rate(30),'Identification D0 30Hz; protection limits unchanged');self.pump(.3,True)
            self.zero();duration=4/speed
            for direction,label in [(1,'positive'),(-1,'negative')]:
                self.event(label+'_command',speed=direction*speed)
                self.send(control(0x69,direction*speed,10),'CH0 matched-angle '+label+' speed')
                self.pump(5,True)
                self.event(label+'_measurement_start',speed=direction*speed)
                self.pump(duration,True)
                self.event(label+'_measurement_end',speed=direction*speed)
                if direction==1:self.pump(5,True) # reverse warm-up then reaches same angle band
                self.zero()
                if direction==1:self.pump(1,True)
            self.zero_anchor=self.d[0]['angle']
            self.event('zero_hold_start',anchor_angle=self.zero_anchor,direction=-1)
            self.pump(30,True);self.event('zero_hold_end')
            self.require();result['status']='completed'
        except BaseException as error:
            result.update(status='failed',error=repr(error))
            if self.armed:
                try:self.send(control(0x62),'Identification guard: CH0 stop only');self.pump(.3)
                except Exception as stop:result['stop_error']=repr(stop)
        finally:
            try:self.send(debug_rate(10),'Restore D0 10Hz');self.send(query(),'Final read-only query');self.pump(.7)
            except Exception as error:result['restore_error']=repr(error)
            result.update(debug=self.d,parameters=self.p,basic=self.basic,events=self.events,tx=self.tx,test_speed=speed)
            self.raw.close();self.port.close()
            self.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
            print('RESULT',json.dumps({k:result.get(k) for k in ('status','error','stop_error','restore_error')}),flush=True)
        return result.get('status')=='completed'


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--speed',type=float,choices=[.5,1],required=True);ap.add_argument('--tag',required=True)
    args=ap.parse_args();sys.exit(0 if MatchedSweep(Path(__file__).resolve().parent,args.tag).execute(args.speed) else 1)
