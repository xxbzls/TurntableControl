"""CH0 fixed-target D comparison. No target, rate or enable commands; no Flash."""
from pathlib import Path
import copy,json,sys,time,datetime
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import TuningRun,Port,query,fine_pid,control,wrap
from verify_I1080 import debug_rate

class HoldComparison(TuningRun):
    def guard(self):
        super().guard()
        if not self.armed:return
        d=self.d[0]
        if abs(wrap(d['target']-66))>1e-5 or d['busy'] or self.basic['status0']&15!=0:
            raise RuntimeError('Hold target/mode changed')
        if abs(wrap(d['angle']-66))>.005:
            raise RuntimeError('Hold error exceeds planned18arcsec bound')
    def check(self,kd):
        for key,value in dict(velocity_kp=.35,velocity_ki=25.2,velocity_kd=0,
                position_kp=9,position_ki_reserved=0,position_kd=kd,lpf=.5,
                position_vmax=20,position_acc=10,position_dec=10,position_jerk=10).items():
            if abs(self.p[0][key]-value)>1e-5:raise RuntimeError('Unexpected readback '+key)
    def execute(self):
        result={};self.ignore_ch2_position=True;changed=False
        try:
            self.port=Port();self.send(query(),'Read actual user PID; no motion or enable');self.pump(1.4);self.require()
            self.check(35)
            if not(self.d[0]['enabled'] and self.basic['status2']&32 and
                   not self.basic['status0']&15 and abs(self.d[0]['velocity'])<.1 and
                   abs(wrap(self.d[0]['target']-66))<1e-5 and abs(wrap(self.d[0]['angle']-66))<.002):
                raise RuntimeError('Expected quiet CH0 hold at66deg with both enabled')
            result['initial']=copy.deepcopy(dict(debug=self.d,parameters=self.p,basic=self.basic))
            self.initial=dict(angle0=self.d[0]['angle'],angle2=self.basic['angle2'],enabled2=True)
            self.displacement_bound=.005;self.armed=True
            self.send(debug_rate(30),'D0 30Hz for hold comparison; same100Hz basic feedback');self.pump(.5,True)
            for name,kd in [('D35_before',35),('D20',20),('D0',0),('D35_after',35)]:
                if name!='D35_before':
                    changed=True;self.send(fine_pid(1,(9,0,kd)),'CH0 positionD RAM only '+str(kd))
                    self.send(query(),'Verify positionD only; other gains retained');self.pump(.8,True);self.check(kd)
                self.event('D_stage_settle_start',stage=name,kd=kd);self.pump(10,True)
                self.check(kd);self.event('D_measurement_start',stage=name,kd=kd)
                end=time.monotonic()+60
                while time.monotonic()<end:
                    self.pump(min(1,end-time.monotonic()),True)
                    self.send(query(),'Read actual parameters during '+name)
                    self.check(kd)
                self.event('D_measurement_end',stage=name,kd=kd)
            result['status']='completed'
        except BaseException as error:
            result.update(status='failed',error=str(error))
            if self.armed:
                try:self.send(control(0x62),'D comparison guard: stopCH0 only,CH2 unchanged');self.armed=False;self.pump(.3)
                except Exception as stop:result['stop_error']=str(stop)
        finally:
            if self.port:
                try:
                    if changed:self.send(fine_pid(1,(9,0,35)),'Restore user positionD35 inRAM; no enable or target')
                    self.send(debug_rate(10),'Restore original D0 10Hz');self.send(query(),'Final actualPID query');self.pump(.8,self.armed)
                    result['D35_restored']=abs(self.p[0]['position_kd']-35)<1e-5
                except Exception as error:
                    result['restore_error']=str(error)
                    if self.armed:
                        try:self.send(control(0x62),'Final guard: stopCH0 only');self.armed=False;self.pump(.3)
                        except Exception as stop:result['stop_error']=str(stop)
                self.port.close()
            result.update(debug=self.d,parameters=self.p,basic=self.basic,events=self.events,tx=self.tx)
            self.raw.close();self.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
            print('RESULT',json.dumps({k:result.get(k) for k in ('status','error','D35_restored','restore_error','stop_error')}),flush=True)
        return result.get('status')=='completed'
if __name__=='__main__':
    tag='position_D_hold66_'+datetime.datetime.now().strftime('%H%M%S')
    print('TAG',tag,flush=True)
    sys.exit(0 if HoldComparison(Path(__file__).resolve().parent,tag).execute() else 1)
