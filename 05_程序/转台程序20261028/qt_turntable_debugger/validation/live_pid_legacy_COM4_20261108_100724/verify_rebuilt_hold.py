"""Verify HOLD_ENABLE=0 at the nearby 100deg start, before a long motion test."""
from pathlib import Path
import json
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261103'))
from live_ch0_position import Run,Port,control,query
from decode_position_capture import decode,wrap

folder=Path(__file__).resolve().parent
if (folder/'continuousI_rebuild_stationary_check.rx.bin').exists():
    raise RuntimeError('Refusing to overwrite static check')
run=Run(folder,'continuousI_rebuild_stationary_check');result={}
try:
    run.port=Port();run.send(query(),'Fresh parameter verification');run.pump(1.3);run.require()
    if not (run.d[0]['enabled'] and run.basic['status2']&32 and abs(run.d[0]['velocity'])<.1):
        raise RuntimeError('Both enabled and quiet CH0 required')
    for key,value in dict(velocity_kp=.4,velocity_ki=10.8,velocity_kd=0,position_kp=8,position_kd=0,lpf=.5).items():
        if abs(run.p[0][key]-value)>1e-5:raise RuntimeError('Unexpected '+key)
    if abs(wrap(100-run.d[0]['angle']))>.15:
        raise RuntimeError('100deg starting point is outside this bounded return')
    run.initial=dict(angle0=run.d[0]['angle'],angle2=run.basic['angle2'],enabled2=True)
    run.displacement_bound=.15;run.ignore_ch2_position=True;run.armed=True
    run.send(control(0x61,100,1),'Restore nearby 100deg starting hold for static configuration check')
    run.pump(8,True)
    run.raw.flush();rows=decode(run.path.read_bytes())[0]
    ready=[r for r in rows if r['axis']==0 and r['target']==100 and not r['busy'] and r['in_position']]
    if len(ready)<5:
        run.pump(8,True);run.raw.flush();rows=decode(run.path.read_bytes())[0]
        ready=[r for r in rows if r['axis']==0 and r['target']==100 and not r['busy'] and r['in_position']]
    if len(ready)<5:raise RuntimeError('Insufficient stationary arrival samples')
    result['observed_arrived_zones']=sorted(set(r['zone'] for r in ready))
    result['arrived_samples']=len(ready)
    if any(r['zone']!=0 for r in ready):
        result['status']='configuration_not_effective'
    else:
        result['status']='continuous_PI_hold_confirmed'
except Exception as error:
    result.update(status='failed',error=repr(error))
    if run.armed:
        try:run.send(control(0x62),'Static check guard: stop CH0 only');run.pump(.3)
        except Exception as stop:result['stop_error']=repr(stop)
finally:
    result.update(debug=run.d,parameters=run.p,basic=run.basic,tx=run.tx)
    if run.port is not None:run.port.close()
    run.raw.close();run.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps({k:result.get(k) for k in ['status','observed_arrived_zones','arrived_samples','error']}),flush=True)
sys.exit(0 if result.get('status')=='continuous_PI_hold_confirmed' else 1)
