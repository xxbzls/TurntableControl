"""Restore CH0 speed PID after the position comparison; retain target/enables."""
from pathlib import Path
import json
import sys
import argparse

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import TuningRun, Port, fine_pid, query, control

folder=Path(__file__).resolve().parent
ap=argparse.ArgumentParser()
ap.add_argument('--ki',type=float,choices=[18.0,19.8,21.6,25.2],required=True)
args=ap.parse_args()
run=TuningRun(folder,'restore_I1080_after_position_speed005_I'+str(round(args.ki*100)))
run.ignore_ch2_position=True
run.port=Port()
result={}
try:
    run.pump(1.3)
    run.require()
    if not (run.d[0]['enabled'] and run.basic['status2']&32 and
            abs(run.d[0]['velocity'])<.1 and abs(run.d[0]['command'])<.01):
        raise RuntimeError('Quiet CH0 with both enabled required')
    for key,value in dict(velocity_kp=.4,velocity_ki=args.ki,velocity_kd=0,
                          position_kp=8,position_kd=0,lpf=.5).items():
        if abs(run.p[0][key]-value)>1e-5:
            raise RuntimeError('Unexpected '+key)
    run.initial=dict(angle0=run.d[0]['angle'],angle2=run.basic['angle2'],enabled2=True)
    run.displacement_bound=.15
    run.armed=True
    run.send(fine_pid(2,(.4,10.8,0)),'Restore verified baseline speed PID; retain position target and both enables')
    run.send(query(),'Read actual restored PID')
    run.pump(1,True)
    if abs(run.p[0]['velocity_ki']-10.8)>1e-5:
        raise RuntimeError('Restoration not confirmed')
    result['status']='baseline_PID_restored'
except BaseException as error:
    result.update(status='failed',error=repr(error))
    if run.armed:
        try:
            run.send(control(0x62),'Restore guard: stop CH0 only')
            run.pump(.3)
        except Exception as stop:
            result['stop_error']=repr(stop)
finally:
    result.update(debug=run.d,parameters=run.p,basic=run.basic,tx=run.tx)
    run.raw.close()
    run.port.close()
    run.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print('RESULT',json.dumps({k:result.get(k) for k in ('status','error','stop_error')}),flush=True)
sys.exit(0 if result.get('status')=='baseline_PID_restored' else 1)
