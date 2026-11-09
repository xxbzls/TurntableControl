"""One guarded CH0 speed-I comparison; restore the verified RAM baseline."""
from pathlib import Path
import argparse
import copy
import json
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'position-tools-20261106'))
from live_ch0_tuning import TuningRun, Port, control, query, fine_pid, capture_command
from verify_I1080 import debug_rate


class SpeedComparison(TuningRun):
    def execute(self, ki, seconds=30, baseline_ki=10.8, test_speed=1):
        result, ident = {}, None
        self.ignore_ch2_position = True
        self.port = Port()
        changed = False
        try:
            self.pump(1.3)
            self.require()
            d = self.d[0]
            if not (d['enabled'] and self.basic['status2'] & 32 and
                    abs(d['velocity']) < .1 and abs(d['command']) < .01):
                raise RuntimeError('Quiet CH0 and both enabled required')
            for key, value in dict(velocity_kp=.4, velocity_ki=baseline_ki, velocity_kd=0,
                                   position_kp=8, position_kd=0, lpf=.5, shape=1,
                                   velocity_acc=10, velocity_jerk=10).items():
                if abs(self.p[0][key] - value) > 1e-5:
                    raise RuntimeError('Unexpected baseline ' + key)
            result['initial'] = copy.deepcopy(dict(debug=self.d, parameters=self.p, basic=self.basic))
            result['acceptance'] = dict(one_second_speed_error_dps=.005,
                                        steady_seconds_per_direction=seconds)
            result['test_speed']=test_speed
            self.initial = dict(angle0=d['angle'], angle2=self.basic['angle2'], enabled2=True)
            # Planned measurement travel plus 5s settling and bounded ramp
            # travel; retain the original speed and DA protection thresholds.
            self.displacement_bound = (seconds+5)*test_speed+4
            self.armed = True
            self.send(debug_rate(30), 'D0 30Hz per axis; guards unchanged')
            self.pump(.5, True)
            self.zero()
            changed = True
            self.send(fine_pid(2, (.4, ki, 0)), 'CH0 speed I RAM comparison; P=.4 D=0')
            self.send(query(), 'Check actual PID')
            self.pump(.8, True)
            for key, value in [('velocity_kp', .4), ('velocity_ki', ki), ('velocity_kd', 0)]:
                if abs(self.p[0][key] - value) > 1e-5:
                    raise RuntimeError('Readback mismatch ' + key)
            stage = 'P040_I' + str(round(ki * 100))
            self.event('stage_start', stage=stage, p=.4, ki=ki)
            for direction, label in [(1, 'positive'), (-1, 'negative')]:
                old = self.p[0]['capture_id']
                self.send(capture_command(0), 'Arm CH0 1kHz; no enable changes')
                self.pump(.3, True)
                self.send(query(), 'Check rolling capture')
                self.pump(.5, True)
                ident = self.p[0]['capture_id']
                if ident == old or self.p[0]['capture_state'] != 1:
                    raise RuntimeError('Capture arm not confirmed')
                self.event('capture_armed', capture_id=ident, direction=direction, stage=stage)
                stem = stage + '_' + label
                self.event(stem + '_command', speed=direction*test_speed)
                self.send(control(0x69, direction*test_speed, 10),
                          'CH0 ' + stem + ' '+str(test_speed)+'deg/s acc10')
                self.pump(5, True)
                self.event(stem + '_measurement_start')
                self.pump(seconds, True)
                self.event(stem + '_measurement_end')
                self.send(capture_command(1, ident), 'Freeze CH0 steady-speed record')
                self.pump(.3, True)
                self.event('steady_capture_frozen', capture_id=ident, direction=direction, stage=stage)
                self.zero()
                self.pump(2, True)
            self.event('stage_end', stage=stage)
            result['status'] = 'completed'
        except BaseException as error:
            result.update(status='failed', error=repr(error))
            if self.armed:
                try:
                    self.send(control(0x62), 'GUARD stop CH0 only; keep CH2 unchanged')
                    if ident is not None:
                        self.send(capture_command(1, ident), 'Freeze pre-guard CH0 capture')
                    self.pump(.4)
                except Exception as stop:
                    result['stop_error'] = repr(stop)
        finally:
            try:
                self.send(debug_rate(10), 'Restore D0 10Hz per axis')
                if changed:
                    self.send(fine_pid(2, (.4, baseline_ki, 0)), 'Restore verified CH0 PID; no Flash or enable changes')
                self.send(query(), 'Final actual parameter readback')
                self.pump(.8)
                result['baseline_PID_restored'] = all(abs(self.p[0][key] - value) < 1e-5
                    for key, value in [('velocity_kp', .4), ('velocity_ki', baseline_ki), ('velocity_kd', 0)])
            except Exception as error:
                result['restore_error'] = repr(error)
            result.update(debug=self.d, parameters=self.p, basic=self.basic, events=self.events, tx=self.tx)
            self.raw.close()
            self.port.close()
            self.path.with_suffix('.outcome.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
            print('RESULT', json.dumps({key: result.get(key) for key in
                  ('status', 'error', 'stop_error', 'restore_error', 'baseline_PID_restored')}), flush=True)
        return result.get('status') == 'completed' and result.get('baseline_PID_restored')


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--ki', type=float, choices=[10.8, 12.6, 14.4, 16.2, 18.0, 19.8, 21.6, 25.2], required=True)
    ap.add_argument('--seconds', type=int, choices=[30,90], default=30)
    ap.add_argument('--tag', required=True)
    ap.add_argument('--baseline-ki',type=float,choices=[10.8,25.2],default=10.8)
    ap.add_argument('--test-speed',type=float,choices=[.1,1],default=1)
    args = ap.parse_args()
    sys.exit(0 if SpeedComparison(Path(__file__).resolve().parent, args.tag).execute(
        args.ki,args.seconds,args.baseline_ki,args.test_speed) else 1)
