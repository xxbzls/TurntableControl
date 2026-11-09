"""Restore the authorized both-enable arrangement; no CH2 motion or Flash writes."""
from pathlib import Path
import json
import sys

from export_rate_capture import relay_frame
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261103'))
from live_ch0_position import Run, Port, query, control

folder=Path(__file__).resolve().parent
tag=sys.argv[1] if len(sys.argv)>1 else 'holdfix_restore_enables'
if tag not in ('holdfix_restore_enables','continuousI_restore_enables',
               'continuousI_rebuild_restore_enables','holdon_I2520_restore_enables',
               'warmhold_I2520_restore_enables','ideadband_I2520_restore_enables',
               'iunwind_I2520_restore_enables','iarea_I2520_restore_enables',
               'bandrelease_I2520_restore_enables','bandrelease_I2520_restore_enables_checked'):
    raise RuntimeError('Unknown restore phase')
if (folder/(tag+'.rx.bin')).exists():
    raise RuntimeError('Refusing to overwrite restore data')
run=Run(folder,tag)
result={}
enable_submitted=False
try:
    run.port=Port()
    run.send(query(),'Fresh post-flash CH0 parameter query')
    run.pump(1.3)
    run.require()
    if run.d[0]['enabled'] or run.basic['status2']&32 or abs(run.d[0]['velocity'])>.1:
        raise RuntimeError('Expected both axes disabled and CH0 quiet after flash')
    expected_ki=25.2 if tag=='bandrelease_I2520_restore_enables_checked' else 10.8
    for key,value in dict(velocity_kp=.4,velocity_ki=expected_ki,velocity_kd=0,position_kp=8,
                          position_kd=0,position_acc=10,position_dec=10,position_jerk=10,lpf=.5,shape=1).items():
        if abs(run.p[0][key]-value)>1e-5:
            raise RuntimeError('Unexpected boot parameter '+key)
    run.send(relay_frame(0x64),'Restore both authorized enables; no CH2 motion command')
    enable_submitted=True
    run.pump(.7)
    if not (run.d[0]['enabled'] and run.d[2]['enabled'] and run.basic['status0']&32 and run.basic['status2']&32):
        raise RuntimeError('Both enables not confirmed')
    run.initial=dict(angle0=run.d[0]['angle'],angle2=run.basic['angle2'],enabled2=True)
    run.displacement_bound=.15
    run.ignore_ch2_position=True
    run.armed=True
    run.pump(1.2,True)
    result['status']='both_enables_restored'
except Exception as error:
    result.update(status='failed',error=repr(error))
    if enable_submitted:
        try:
            run.send(control(0x62),'Restoration guard: stop CH0 only')
            run.pump(.3)
        except Exception as stop:
            result['stop_error']=repr(stop)
finally:
    result.update(debug=run.d,parameters=run.p,basic=run.basic,tx=run.tx)
    if run.port is not None:run.port.close()
    run.raw.close()
    run.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps({key:result.get(key) for key in ['status','error']}),flush=True)
sys.exit(0 if result.get('status')=='both_enables_restored' else 1)
