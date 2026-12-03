"""Complete authorized enable restoration at current CH0 angle; no return move."""
from pathlib import Path
import json
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261103'))
from live_ch0_position import Run, Port, control, query


folder=Path(__file__).resolve().parent
if (folder/'post_export_current_hold.rx.bin').exists():
    raise RuntimeError('Refusing to overwrite restore record')
run=Run(folder,'post_export_current_hold')
result={}
try:
    run.port=Port()
    run.pump(1.3)
    run.require()
    if run.d[0]['enabled'] or not run.basic['status2']&32 or abs(run.d[0]['velocity'])>.1:
        raise RuntimeError('Expected quiet, disabled CH0 and enabled CH2')
    for key,value in dict(velocity_kp=.4,velocity_ki=10.8,velocity_kd=0,position_kp=8,position_kd=0,lpf=.5).items():
        if abs(run.p[0][key]-value)>1e-5:
            raise RuntimeError('Unexpected '+key)
    target=round(run.d[0]['angle'],5)
    run.initial=dict(angle0=run.d[0]['angle'],angle2=run.basic['angle2'],enabled2=True)
    run.displacement_bound=.15
    run.ignore_ch2_position=True
    run.send(control(0x64),'Complete authorized export restoration: CH0 enable only')
    run.armed=True
    run.pump(.4,True)
    if not (run.d[0]['enabled'] and run.basic['status2']&32):
        raise RuntimeError('Enable restoration not confirmed')
    run.send(control(0x61,target,1),'Hold pre-enable CH0 angle; no return to previous 10deg target')
    run.pump(8,True)
    if abs(run.d[0]['target']-target)>1e-5 or (run.basic['status0']&15)!=0:
        raise RuntimeError('Current-angle position hold not confirmed')
    result.update(status='holding_current_angle',target=target)
except Exception as error:
    result.update(status='failed',error=repr(error))
    if run.armed:
        try:
            run.send(control(0x62),'Restoration guard: stop CH0 only')
            run.pump(.3)
        except Exception as stop:
            result['stop_error']=repr(stop)
finally:
    result.update(debug=run.d,parameters=run.p,basic=run.basic,tx=run.tx)
    if run.port is not None:
        run.port.close()
    run.raw.close()
    run.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps({key:result.get(key) for key in ['status','target','error','stop_error']})+
          '\n'+json.dumps(run.d.get(0)),flush=True)
