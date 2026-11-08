from pathlib import Path
import sys,json,copy,time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'position-tools-20261106'))
from live_ch0_tuning import TuningRun,Port,control,query,capture_command
from live_ch0_position import Run
def arm_auto():
 b=bytearray(capture_command(0));b[14]=1;b[-1]=sum(b[2:-1])%256;return bytes(b)
class Trial(TuningRun):
 def execute(self):
  result={};self.port=Port();self.ignore_ch2_position=True
  try:
   self.pump(1.3);self.require()
   for key,value in dict(velocity_kp=.4,velocity_ki=.66,velocity_kd=0,lpf=.5,velocity_acc=10,velocity_jerk=10,shape=1).items():
    if abs(self.p[0][key]-value)>1e-5:raise RuntimeError('Unexpected '+key)
   if self.d[0]['zone']==3 or abs(self.d[0]['velocity'])>.1 or abs(self.d[0]['command'])>.01:raise RuntimeError('CH0 not quiet/cascaded')
   result['initial']=copy.deepcopy(dict(debug=self.d,parameters=self.p,basic=self.basic))
   self.initial=dict(angle0=self.d[0]['angle'],angle2=self.basic['angle2'],enabled2=bool(self.basic['status2']&32));self.displacement_bound=18
   if not self.initial['enabled2']:
    self.send(control(0x64,axis=2),'Restore previously authorized CH2 enable only; no CH2 motion')
    self.pump(.6)
    if not self.basic['status2']&32:raise RuntimeError('CH2 enable not confirmed')
    self.initial['enabled2']=True
   self.armed=True
   if not self.d[0]['enabled']:
    self.send(control(0x64),'CH0 enable only')
    deadline=time.monotonic()+1
    while time.monotonic()<deadline:
     self.pump(.03);Run.guard(self)
     if self.d[0]['enabled'] and self.basic['status0']&32:break
    else:raise RuntimeError('CH0 enable not confirmed')
   self.pump(.5,True);self.zero()
   self.event('negative_command',speed=-1)
   self.send(control(0x69,-1,10),'CH0 -1deg/s, acceleration 10; PID unchanged')
   self.pump(3,True);self.event('steady_start');self.pump(10,True);self.event('steady_end')
   previous=self.p[0]['capture_id']
   self.send(arm_auto(),'Arm CH0 1kHz deceleration capture, auto-trigger on ramp completion')
   self.pump(.2,True);self.send(query(),'Read capture ID');self.pump(.5,True)
   ident=self.p[0]['capture_id']
   if ident==previous or self.p[0]['capture_state']!=1:raise RuntimeError('Capture arm not confirmed')
   self.event('deceleration_command',capture_id=ident,angle=self.d[0]['angle'])
   self.send(control(0x69,0,10),'CH0 jerk-limited zero speed; keep both enabled')
   self.pump(10,True);self.send(query(),'Read frozen capture and quiet final state');self.pump(.6,True)
   if self.p[0]['capture_state']!=3 or abs(self.d[0]['command'])>.0001 or abs(self.d[0]['velocity'])>.1:raise RuntimeError('Deceleration/capture did not finish quietly')
   self.event('zero_hold_end',angle=self.d[0]['angle'],capture_id=ident)
   result['status']='completed'
  except BaseException as e:
   result.update(status='failed',error=repr(e))
   if self.armed:
    try:self.send(control(0x62),'GUARD stop CH0 only; CH2 unchanged');self.pump(.4)
    except Exception as stop:result['stop_error']=repr(stop)
  finally:
   result.update(debug=self.d,parameters=self.p,basic=self.basic,events=self.events,tx=self.tx)
   self.raw.close();self.port.close();self.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
   print('RESULT',json.dumps({k:v for k,v in result.items() if k not in ['initial','debug','parameters','basic','events','tx']}),flush=True)
   print('FINAL',json.dumps(self.d.get(0,{})),flush=True)
if __name__=='__main__':Trial(Path(__file__).resolve().parent,'negative_deceleration_auto').execute()
