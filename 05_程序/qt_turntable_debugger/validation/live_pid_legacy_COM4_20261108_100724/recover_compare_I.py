from pathlib import Path
import sys,json,copy,time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'position-tools-20261106'))
from live_ch0_tuning import TuningRun,Port,control,query,fine_pid,capture_command
def debug_rate(rate):
 b=bytearray(12);b[:8]=bytes([165,165,210,1,12,0,1,rate]);b[-1]=sum(b[2:-1])%256;return bytes(b)
class Compare(TuningRun):
 def execute(self):
  self.port=Port();self.ignore_ch2_position=True;result={};ident=None
  try:
   self.pump(1.3);self.require()
   assert not self.d[0]['enabled'] and self.basic['status2']&32 and abs(self.d[0]['velocity'])<.1
   for k,x in dict(velocity_kp=.4,velocity_ki=.66,velocity_kd=0,lpf=.5,shape=1,velocity_acc=10,velocity_jerk=10).items():assert abs(self.p[0][k]-x)<1e-5,k
   self.send(control(0x64),'User-approved recovery: enable CH0 only at baseline PID');self.pump(.8);self.require()
   assert self.d[0]['enabled'] and self.basic['status2']&32 and abs(self.d[0]['command'])<1e-4
   for k,x in dict(velocity_kp=.4,velocity_ki=.66,velocity_kd=0,lpf=.5,shape=1,velocity_acc=10,velocity_jerk=10).items():assert abs(self.p[0][k]-x)<1e-5,k
   result['initial']=copy.deepcopy(dict(debug=self.d,parameters=self.p,basic=self.basic))
   self.initial=dict(angle0=self.d[0]['angle'],angle2=self.basic['angle2'],enabled2=True);self.displacement_bound=28;self.armed=True;self.send(debug_rate(30),'D0 rate30 per axis for faster guard/measurement; D7 off');self.pump(.5,True);self.zero()
   for stage,p,ki in [('P040_I096',.40,.96),('P040_I120',.40,1.20)]:
    self.send(fine_pid(2,(p,ki,0)),'CH0 speed PID RAM only '+stage)
    self.send(query(),'Verify CH0 PID');self.pump(.7,True)
    for key,value in [('velocity_kp',p),('velocity_ki',ki),('velocity_kd',0)]:assert abs(self.p[0][key]-value)<1e-5,key
    self.event('stage_start',stage=stage,p=p,ki=ki)
    for direction,label in [(1,'positive'),(-1,'negative')]:
     old=self.p[0]['capture_id'];ident=None
     self.send(capture_command(0),'Arm CH0 rolling 1kHz before motion; preserve any guard event')
     self.pump(.3,True);self.send(query(),'Read capture ID');self.pump(.5,True)
     ident=self.p[0]['capture_id'];assert ident!=old and self.p[0]['capture_state']==1
     self.event('capture_armed',capture_id=ident,direction=direction,stage=stage)
     tag=stage+'_'+label;self.event(tag+'_command',speed=direction)
     self.send(control(0x69,direction,10),'CH0 '+tag+' at 1deg/s, acc10')
     self.pump(5,True);self.event(tag+'_measurement_start');self.pump(15,True);self.event(tag+'_measurement_end')
     self.send(capture_command(1,ident),'Freeze steady-speed data');self.pump(.3,True)
     self.event('steady_capture_frozen',capture_id=ident,direction=direction,stage=stage)
     self.zero();self.pump(2,True)
    self.event('stage_end',stage=stage)
   result['status']='completed'
  except BaseException as e:
   result.update(status='failed',error=repr(e))
   if self.armed:
    try:
     self.send(control(0x62),'GUARD stop CH0 only')
     if ident is not None:self.send(capture_command(1,ident),'Freeze pre-guard CH0 record after stop submitted')
     self.pump(.4)
    except Exception as stop:result['stop_error']=repr(stop)
  finally:
   try:
    self.send(debug_rate(10),'Restore D0 default rate10');self.send(fine_pid(2,(.4,.66,0)),'Restore original PID; no enable or Flash changes');self.send(query(),'Final parameter readback');self.pump(.7)
   except Exception as e:result['restore_error']=repr(e)
   result.update(debug=self.d,parameters=self.p,basic=self.basic,events=self.events,tx=self.tx)
   self.raw.close();self.port.close();self.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
   print('RESULT',json.dumps(dict(status=result.get('status'),error=result.get('error'),debug=self.d.get(0))),flush=True)
if __name__=='__main__':Compare(Path(__file__).resolve().parent,'P040_I096_120_comparison').execute()
