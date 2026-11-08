"""CH0 position comparison using a separately verified speed PID; no Flash."""
from pathlib import Path
import argparse
import json
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import TuningRun, Port, fine_pid, query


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('action',choices=['configure','position'])
    ap.add_argument('--ki',type=float,choices=[10.8],default=10.8)
    ap.add_argument('--target',type=float,choices=[10,100])
    ap.add_argument('--tag')
    ap.add_argument('--capture',action='store_true')
    ap.add_argument('--capture-late-hold',action='store_true')
    ap.add_argument('--hold-seconds',type=int,choices=[60,90,120],default=90)
    args = ap.parse_args()
    folder = Path(__file__).resolve().parent
    if args.action=='configure':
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
