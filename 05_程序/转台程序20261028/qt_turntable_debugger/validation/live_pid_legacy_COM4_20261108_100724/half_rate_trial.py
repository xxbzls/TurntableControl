from pathlib import Path
import sys,json,copy
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'position-tools-20261106'))
from live_ch0_tuning import TuningRun,Port,control
class LowRate(TuningRun):
 def execute(self):
  result={};self.port=Port();self.ignore_ch2_position=True
  try:
   self.pump(1.3);self.require()
   assert self.d[0]['enabled'] and self.basic['status2']&32
   for k,v in dict(velocity_kp=.4,velocity_ki=.66,velocity_kd=0,lpf=.5,shape=1,velocity_acc=10,velocity_jerk=10).items():
    assert abs(self.p[0][k]-v)<1e-5,k
   result['initial']=copy.deepcopy(dict(debug=self.d,parameters=self.p,basic=self.basic))
   self.initial=dict(angle0=self.d[0]['angle'],angle2=self.basic['angle2'],enabled2=True);self.displacement_bound=12;self.armed=True
   self.zero();self.leg(.5,10,'positive_half');self.leg(-.5,10,'negative_half');self.pump(3,True)
   result['status']='completed'
  except BaseException as e:
   result.update(status='failed',error=repr(e))
   if self.armed:
    try:self.send(control(0x62),'GUARD CH0 stop only');self.pump(.4)
    except Exception as stop:result['stop_error']=repr(stop)
  finally:
   result.update(debug=self.d,parameters=self.p,basic=self.basic,events=self.events,tx=self.tx)
   self.raw.close();self.port.close();self.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
   print('RESULT',json.dumps(dict(status=result.get('status'),error=result.get('error'),final=self.d.get(0))),flush=True)
if __name__=='__main__':LowRate(Path(__file__).resolve().parent,'half_rate_pair').execute()
