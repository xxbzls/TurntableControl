"""Read-only runtime confirmation of enabled CH0 terminal I holding."""
from pathlib import Path
import json
import sys
import argparse

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import TuningRun,Port,query,decode

folder=Path(__file__).resolve().parent
ap=argparse.ArgumentParser()
ap.add_argument('--tag',default='holdon_I2520_stationary_check')
ap.add_argument('--warmup-prep-tag')
args=ap.parse_args()
prep_rows=[]
command_tick=None
if args.warmup_prep_tag:
    prep_raw=folder/(args.warmup_prep_tag+'.rx.bin')
    prep=json.loads(prep_raw.with_suffix('.outcome.json').read_text(encoding='utf-8'))
    if prep.get('status')!='configured':
        raise RuntimeError('Successful bounded starting hold required')
    command_tick=next(t['last_ch0_tick'] for t in reversed(prep['tx'])
        if len(bytes.fromhex(t['hex']))==32 and bytes.fromhex(t['hex'])[2]==0x61)
    prep_rows=decode(prep_raw.read_bytes())[0]
run=TuningRun(folder,args.tag)
run.ignore_ch2_position=True
result={}
try:
    run.port=Port()
    run.send(query(),'Read-only hold-enable runtime verification')
    run.pump(1.3)
    run.require()
    if not (run.d[0]['enabled'] and run.basic['status2']&32 and run.d[0]['target']==10 and
            abs(run.d[0]['velocity'])<.1):
        raise RuntimeError('Quiet CH0 at10deg with both enabled required')
    for key,value in dict(velocity_kp=.4,velocity_ki=25.2,velocity_kd=0,
                          position_kp=8,position_kd=0,lpf=.5).items():
        if abs(run.p[0][key]-value)>1e-5:
            raise RuntimeError('Unexpected '+key)
    run.pump(5)
    run.raw.flush()
    rows=prep_rows+decode(run.path.read_bytes())[0]
    if command_tick is not None:
        rows=[x for x in rows if 0<((x['tick']-command_tick)&0xffffffff)<0x80000000]
    arrived=[x for x in rows if x['axis']==0 and x['target']==10 and not x['busy'] and x['in_position']]
    held=[x for x in arrived if x['zone']==2]
    result.update(arrived_samples=len(arrived),held_samples=len(held),observed_zones=sorted({x['zone'] for x in arrived}))
    result['status']='terminal_I_hold_confirmed' if len(held)>=3 else 'hold_runtime_not_confirmed'
    if command_tick is not None:
        ready=[x for x in rows if x['axis']==0 and x['target']==10 and not x['busy']]
        delay=((held[0]['tick']-ready[0]['tick'])&0xffffffff) if held and ready else None
        result['first_hold_after_reference_end_ms']=delay
        # D0 is sampled every100ms; the first reference-ended sample can lag
        # the actual end. Require the8s gate within that known sampling skew.
        if delay is None or delay<7900:
            result['status']='warmup_runtime_not_confirmed'
except Exception as error:
    result.update(status='failed',error=repr(error))
finally:
    result.update(debug=run.d,parameters=run.p,basic=run.basic,tx=run.tx)
    if run.port is not None:run.port.close()
    run.raw.close()
    run.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print('RESULT',json.dumps({k:result.get(k) for k in ('status','arrived_samples','held_samples','observed_zones','first_hold_after_reference_end_ms','error')}),flush=True)
sys.exit(0 if result.get('status')=='terminal_I_hold_confirmed' else 1)
