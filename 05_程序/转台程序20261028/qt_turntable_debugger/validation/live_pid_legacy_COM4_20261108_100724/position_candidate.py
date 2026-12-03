"""CH0 position comparison using a separately verified speed PID; no Flash."""
from pathlib import Path
import argparse
import json
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import TuningRun, Port, fine_pid, query, control, wrap


def configure(folder, ki):
    run = TuningRun(folder, 'prepare_position_I1080')
    result = {}
    run.port = Port()
    run.ignore_ch2_position = True
    try:
        run.pump(1.3)
        run.require()
        if not (run.d[0]['enabled'] and run.basic['status2']&32 and
                abs(run.d[0]['command'])<.0001 and abs(run.d[0]['velocity'])<.1):
            raise RuntimeError('Both enabled, quiet zero-rate CH0 required')
        for key,value in dict(velocity_kp=.4,velocity_ki=.66,velocity_kd=0,
                              position_kp=8,position_kd=0,position_acc=10,
                              position_dec=10,position_jerk=10,lpf=.5).items():
            if abs(run.p[0][key]-value)>1e-5:
                raise RuntimeError('Unexpected initial '+key)
        run.send(fine_pid(2,(.4,ki,0)), 'CH0 candidate speed PID in RAM; no motion')
        run.send(query(), 'Read actual candidate parameters')
        run.pump(1)
        for key,value in [('velocity_kp',.4),('velocity_ki',ki),('velocity_kd',0)]:
            if abs(run.p[0][key]-value)>1e-5:
                raise RuntimeError('Candidate readback mismatch '+key)
        result['status'] = 'configured'
    except Exception as error:
        result.update(status='failed',error=repr(error))
    finally:
        result.update(debug=run.d,parameters=run.p,basic=run.basic,tx=run.tx)
        run.raw.close()
        run.port.close()
        run.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(dict(status=result['status'],error=result.get('error'))),flush=True)
    return result['status']=='configured'


def prepare_speed005_position(folder, ki, start_target=100, tag=None):
    # Only use the new inner-loop gain after both independent speed pairs pass.
    stem = 'speed005_P040_I'+str(round(ki*100))
    full = folder/(stem+'_fullstroke_pair90_metrics.json')
    evidence = [full] if full.exists() else [folder/(stem+s+'_metrics.json') for s in ('_pair30','_repeat_pair30')]
    for path in evidence:
        m = json.loads(path.read_text(encoding='utf-8'))
        if (m['status']!='completed' or len(m['segments'])!=2 or
                {x['direction'] for x in m['segments']}!={-1,1} or
                any(x['firmware_1s_error']['peak_absolute']>.005 or
                    x['duration_s']<(89 if path==full else 29) or
                    abs(x['ki']-ki)>1e-5 or abs(x['p']-.4)>1e-5 for x in m['segments'])):
            raise RuntimeError('Completed speed evidence must meet +/-0.005 deg/s in both directions')
    run = TuningRun(folder,tag or ('prepare_position_I'+str(round(ki*100))+'_speed005_start'+str(start_target)))
    run.ignore_ch2_position = True
    result = {}
    run.port = Port()
    try:
        run.pump(1.3)
        run.require()
        if not (run.d[0]['enabled'] and run.basic['status2']&32 and
                abs(run.d[0]['velocity'])<.1 and abs(run.d[0]['command'])<.01):
            raise RuntimeError('Quiet CH0 with both enabled required')
        initial_ki = run.p[0]['velocity_ki']
        if min(abs(initial_ki-10.8),abs(initial_ki-ki))>1e-5:
            raise RuntimeError('Unexpected starting speed I')
        for key,value in dict(velocity_kp=.4,velocity_ki=initial_ki,velocity_kd=0,
                              position_kp=8,position_kd=0,lpf=.5,position_acc=10,
                              position_dec=10,position_jerk=10).items():
            if abs(run.p[0][key]-value)>1e-5:
                raise RuntimeError('Unexpected baseline '+key)
        if abs(wrap(start_target-run.d[0]['angle']))>.5:
            raise RuntimeError('Outside bounded starting-position setup')
        run.initial=dict(angle0=run.d[0]['angle'],angle2=run.basic['angle2'],enabled2=True)
        run.displacement_bound=.5
        run.armed=True
        run.send(control(0x61,start_target,1),'Restore nearby starting angle; setup only, not a performance leg')
        run.pump(12,True)
        if not run.d[0]['in_position']:
            run.pump(8,True)
        if (not run.d[0]['in_position'] or abs(wrap(run.d[0]['angle']-start_target))>1/3600 or
                abs(run.d[0]['target']-start_target)>1e-5):
            raise RuntimeError('Starting position hold not confirmed')
        run.send(fine_pid(2,(.4,ki,0)),'CH0 verified speed005 gain for position comparison; RAM only')
        run.send(query(),'Verify CH0 speed gain before position trial')
        run.pump(1,True)
        if abs(run.p[0]['velocity_ki']-ki)>1e-5:
            raise RuntimeError('Candidate speed I not confirmed')
        result['status']='configured'
    except BaseException as error:
        result.update(status='failed',error=repr(error))
        if run.armed:
            try:
                run.send(control(0x62),'Setup guard: stop CH0 only')
                run.send(fine_pid(2,(.4,10.8,0)),'Restore CH0 baseline PID after failed setup')
                run.pump(.5)
            except Exception as stop:
                result['stop_error']=repr(stop)
    finally:
        result.update(debug=run.d,parameters=run.p,basic=run.basic,tx=run.tx)
        run.raw.close()
        run.port.close()
        run.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
        print('RESULT',json.dumps({k:result.get(k) for k in ('status','error','stop_error')}),flush=True)
    return result.get('status')=='configured'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('action',choices=['configure','prepare_speed005_position','position'])
    ap.add_argument('--ki',type=float,choices=[10.8,18.0,19.8,21.6,25.2],default=10.8)
    ap.add_argument('--target',type=float,choices=[10,100])
    ap.add_argument('--tag')
    ap.add_argument('--capture',action='store_true')
    ap.add_argument('--capture-late-hold',action='store_true')
    ap.add_argument('--hold-seconds',type=int,choices=[60,90,120],default=90)
    args = ap.parse_args()
    folder = Path(__file__).resolve().parent
    if args.action=='prepare_speed005_position':
        if args.ki==10.8:
            ap.error('Choose a separately verified tighter-speed candidate')
        return prepare_speed005_position(folder,args.ki,args.target if args.target is not None else 100,args.tag)
    if args.action=='configure':
        if args.ki!=10.8:
            ap.error('Original configure action supports only I10.8')
        return configure(folder,args.ki)
    if args.target is None or not args.tag:
        ap.error('Position needs --target and a unique --tag')
    run = TuningRun(folder,args.tag)
    run.ignore_ch2_position = True
    run.capture_position_requested = args.capture
    if args.capture_late_hold:
        from late_hold_capture import LateHoldCapture
        run.capture_position_requested = True
        run.position_capture_factory = LateHoldCapture
    return run.execute_tuning('position_scan',.4,15,ki=args.ki,
                              target=args.target,jerk=10,duration=args.hold_seconds)


if __name__=='__main__':
    sys.exit(0 if main() else 1)
