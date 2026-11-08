"""Bounded COM4 tests. Only CH0 motion/PID; no Flash writes or CH2 commands.

Uses the already exercised Win32 serial transport and feedback parser. Every
speed run ends with a jerk-limited zero-rate command, retaining both enables.
An abnormal run disables CH0 via 0x62; it never changes CH2 enable.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import statistics
import struct
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'position-tools-20261103'))
from live_ch0_position import Port, Run, capture_command, control, fine_pid, query
from decode_position_capture import decode, wrap


def storage_query(axis, token):
    assert axis in (0, 2)
    b = bytearray(20)
    b[:8] = bytes([0xa5, 0xa5, 0xd6, 1, 20, 0, axis + 1, 0])
    struct.pack_into('<I', b, 8, token)
    b[-1] = sum(b[2:-1]) % 256
    return bytes(b)


def position_jerk_parameter(value):
    assert value in (8,10)
    b=bytearray(24)
    b[:8]=bytes([0xa5,0xa5,0xd1,1,24,0,1,4])
    struct.pack_into('<f',b,8,value)
    b[-1]=sum(b[2:-1])%256
    return bytes(b)


def storage_frames(data):
    result = []
    for pos in range(max(0, len(data) - 63)):
        b = data[pos:pos + 64]
        if b[:6] != bytes([0xa5, 0xa5, 0xd6, 2, 64, 0]):
            continue
        if sum(b[2:-1]) % 256 != b[-1]:
            continue
        result.append(dict(axis=b[6], result=b[7], token=struct.unpack_from('<I', b, 8)[0],
                           generation=struct.unpack_from('<I', b, 12)[0], saved_mask=b[16],
                           loaded_mask=b[17], busy=b[18], health=b[19], slot=b[20],
                           operation=b[21], pid=list(struct.unpack_from('<6f', b, 24)),
                           boot_generation=struct.unpack_from('<I', b, 48)[0],
                           hal_error=struct.unpack_from('<I', b, 52)[0],
                           revision=struct.unpack_from('<I', b, 56)[0], bad_slots=b[60]))
    return result


class PositionCapture:
    """Optional D5-only observer; it never changes an actuator or a parameter."""
    def __init__(self, target, initial_angle, previous_target, command_tick):
        self.target = target
        self.direction = 1 if wrap(target - initial_angle) >= 0 else -1
        self.previous_target = previous_target
        self.command_tick = command_tick
        self.state = 'waiting_target'
        self.capture_id = None
        self.trigger_reason = None
        self.trigger_tick = None

    def trigger(self, run, reason, now, delay=.7):
        if self.trigger_reason is None:
            self.trigger_reason = reason
            self.trigger_tick = run.d[0]['tick']
            self.freeze_due = now + delay
            run.event('position_capture_trigger', reason=reason,
                      trigger_tick=self.trigger_tick, capture_id=self.capture_id,
                      direction=self.direction)

    def step(self, run, now=None, finish=False):
        now = time.monotonic() if now is None else now
        d, p = run.d[0], run.p.get(0, {})
        if self.state == 'waiting_target':
            # A repeated target does not prove that the new command was accepted.
            changed = abs(wrap(self.target - self.previous_target)) > 1e-5
            newer = 0 < ((d['tick'] - self.command_tick) & 0xffffffff) < 0x80000000
            if not (changed and newer and abs(wrap(d['target'] - self.target)) <= 1e-5):
                return
            self.previous_id = p.get('capture_id')
            self.arm_d4_time = run.pt.get(0, 0)
            self.arm_host = now
            self.arm_tick = d['tick']
            # Save state before sending, so even a partial-write error is diagnostic.
            self.state = 'recording'
            run.send(capture_command(0), 'CH0 position rolling 1kHz capture arm; enables unchanged')
            run.event('position_capture_armed', capture_id=None, previous_id=self.previous_id,
                      arm_tick=self.arm_tick, target=self.target, direction=self.direction)
        if self.state == 'recording':
            # D4 can lag D0 by many pump iterations. Never freeze a cached old ID.
            fresh = run.pt.get(0, 0) > max(self.arm_d4_time, self.arm_host)
            if (self.capture_id is None and fresh and p.get('axis') == 0 and
                    p.get('capture_axis') == 0 and p.get('capture_id') is not None and
                    p['capture_id'] != self.previous_id):
                self.capture_id = p['capture_id']
                run.event('position_capture_id_confirmed', capture_id=self.capture_id,
                          arm_tick=self.arm_tick, trigger_tick=self.trigger_tick)
            if self.trigger_reason is None:
                if self.direction * wrap(d['angle'] - self.target) > 0:
                    self.trigger(run, 'target_crossing', now)
                elif d['in_position']:
                    self.trigger(run, 'in_position', now)
                elif finish:
                    self.trigger(run, 'motion_end_without_trigger', now, delay=0)
            if (self.capture_id is not None and self.trigger_reason is not None and
                    now >= self.freeze_due):
                self.state = 'freezing'
                self.freeze_host = now
                self.freeze_d4_time = run.pt.get(0, 0)
                run.send(capture_command(1, self.capture_id),
                         'Freeze CH0 position capture; enables and target unchanged')
                run.event('position_capture_freeze_requested', capture_id=self.capture_id,
                          reason=self.trigger_reason, trigger_tick=self.trigger_tick)
        if self.state == 'freezing':
            fresh = run.pt.get(0, 0) > max(self.freeze_d4_time, self.freeze_host)
            if (fresh and p.get('axis') == 0 and p.get('capture_axis') == 0 and
                    p.get('capture_id') == self.capture_id and p.get('capture_state') == 3):
                self.state = 'frozen'
                run.event('position_capture_frozen', capture_id=self.capture_id,
                          reason=self.trigger_reason, trigger_tick=self.trigger_tick)


class TuningRun(Run):
    def __init__(self, folder, tag):
        if (folder / (tag + '.rx.bin')).exists():
            raise RuntimeError('Refusing to overwrite an existing capture')
        super().__init__(folder, tag)
        self.events = []
        self.zero_since = None
        self.capture_requested = False
        self.capture_position_requested = False
        self.position_capture = None

    def event(self, name, **extra):
        row = dict(name=name, host_s=time.monotonic() - self.start,
                   device_tick=self.d.get(0, {}).get('tick'), **extra)
        self.events.append(row)
        print('EVENT', json.dumps(row), flush=True)
        return row

    def guard(self):
        super().guard()
        if not self.armed:
            return
        if not self.d[0]['enabled'] or not self.basic['status0'] & 32:
            raise RuntimeError('GUARD CH0 enable lost')
        if self.d[0]['last_error']:
            raise RuntimeError('GUARD command rejected: ' + str(self.d[0]['last_error']))
        self.position_capture_hook()

    def position_capture_hook(self, finish=False):
        capture = getattr(self, 'position_capture', None)
        if capture is not None:
            try:
                capture.step(self, finish=finish)
            except (OSError, RuntimeError) as error:
                # Diagnostic recording failure alone must not issue a hard stop.
                self.event('position_capture_error', error=str(error),
                           capture_id=capture.capture_id, capture_state=capture.state)

    def finish_position_capture(self):
        capture = getattr(self, 'position_capture', None)
        if capture is None:
            return
        # Keep guard/observer running while delayed D4 arm/freeze replies arrive.
        deadline = time.monotonic() + 3
        queried_state = None
        while capture.state not in ('waiting_target', 'frozen') and time.monotonic() < deadline:
            self.position_capture_hook(finish=True)
            if capture.state != queried_state:
                try:
                    self.send(query(), 'Read-only CH0 position capture completion query')
                except (OSError, RuntimeError) as error:
                    self.event('position_capture_query_error', error=str(error))
                queried_state = capture.state
            self.pump(.05, True)
        if capture.state != 'frozen':
            self.event('position_capture_incomplete', capture_id=capture.capture_id,
                       capture_state=capture.state, reason=capture.trigger_reason,
                       trigger_tick=capture.trigger_tick)

    def require_position_end(self):
        try:
            self.require()
        except RuntimeError as error:
            capture = getattr(self, 'position_capture', None)
            d, p = self.d.get(0, {}), self.p.get(0, {})
            # Retain every base require fault/busy/freshness check. Only our own
            # optional recording's unconfirmed stop must not disable a quiet axis.
            capture_only = (capture is not None and capture.state in ('recording', 'freezing') and
                            str(error) == 'preflight busy/fault/capture active' and
                            p.get('axis') == 0 and p.get('capture_axis') == 0 and
                            (capture.capture_id is None or p.get('capture_id') == capture.capture_id) and
                            p.get('capture_state') in (1, 2) and not d['watchdog'] and
                            not d['encoder_errors'] and not self.basic['status0'] & 128 and
                            not d['busy'])
            if not capture_only:
                raise
            self.event('position_capture_active_without_motion_fault',
                       capture_id=capture.capture_id, capture_state=p['capture_state'])

    def zero(self):
        self.send(control(0x69, 0, 10), 'CH0 jerk-limited zero speed, enables retained')
        deadline = time.monotonic() + 10
        quiet_since = None
        while time.monotonic() < deadline:
            self.pump(.05, True)
            d = self.d[0]
            quiet = (self.basic['status0'] & 15) == 1 and abs(d['command']) < .0001 and abs(d['velocity']) < .1
            if quiet:
                quiet_since = quiet_since or time.monotonic()
                if time.monotonic() - quiet_since >= 1:
                    self.event('zero_speed_confirmed')
                    return
            else:
                quiet_since = None
        raise RuntimeError('Zero-speed handover did not settle')

    def leg(self, speed, seconds, label):
        assert abs(speed) in (.5, 1) and 10 <= seconds <= 35
        self.event(label + '_command', speed=speed)
        self.send(control(0x69, speed, 10), 'CH0 bounded speed leg ' + label)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            self.pump(.05, True)
            if abs(self.d[0]['command'] - speed) < .0001:
                break
        else:
            raise RuntimeError('Speed command ramp did not reach the requested speed')
        self.event(label + '_ramp_complete', speed=speed)
        self.pump(2, True)
        self.event(label + '_measurement_start', speed=speed)
        if label == 'positive' and self.capture_requested:
            previous = self.p[0]['capture_id']
            self.send(capture_command(0), 'CH0 manual 1kHz recording, no enable change')
            self.pump(2.2, True)
            ident = self.p[0]['capture_id']
            if ident == previous or self.p[0]['capture_axis'] != 0:
                raise RuntimeError('Capture arm was not confirmed')
            self.send(capture_command(1, ident), 'Freeze CH0 1kHz recording, enables retained')
            self.pump(.5, True)
            if self.p[0]['capture_state'] != 3:
                raise RuntimeError('Capture freeze was not confirmed')
            self.event('capture_frozen', capture_id=ident)
            self.pump(seconds-2.7, True)
        else:
            self.pump(seconds, True)
        self.event(label + '_measurement_end', speed=speed)
        self.zero()

    def execute_tuning(self, action, p, seconds, ki=.66, test_speed=1, target=None, jerk=10, duration=90):
        result = dict(action=action, velocity_p=p, velocity_i=ki, test_speed=test_speed, steady_seconds=seconds,
                      ignore_ch2_position=getattr(self,'ignore_ch2_position',False))
        self.port = Port()
        try:
            self.pump(1.3)
            self.require()
            result['preflight'] = copy.deepcopy(dict(debug=self.d, parameters=self.p, basic=self.basic))
            self.initial = dict(angle0=self.d[0]['angle'], angle2=self.basic['angle2'],
                                enabled2=bool(self.basic['status2'] & 32))
            if action == 'flash_status':
                for axis, token in [(0, 0x11060001), (2, 0x11060002)]:
                    self.send(storage_query(axis, token), 'Read-only Flash status CH' + str(axis))
                    self.pump(.5)
                self.raw.flush()
                result['storage'] = storage_frames(self.path.read_bytes())
                if len(result['storage']) != 2 or {r['axis'] for r in result['storage']} != {0, 2}:
                    raise RuntimeError('Missing Flash status reply')
            elif action=='restore_baseline':
                if not self.d[0]['enabled'] or abs(self.d[0]['velocity'])>.1 or abs(self.d[0]['command'])>.01:
                    raise RuntimeError('Baseline restore requires enabled, quiet CH0')
                self.armed=True
                self.send(fine_pid(2,(.4,.66,0)),'CH0 restore baseline velocity PID in RAM, no Flash write')
                self.send(position_jerk_parameter(10),'CH0 restore position jerk 10 in RAM')
                self.send(query(),'CH0 final actual parameter readback')
                self.pump(12,True)
                for key,wanted in dict(velocity_kp=.4,velocity_ki=.66,velocity_kd=0,position_kp=8,position_kd=0,position_jerk=10).items():
                    if abs(self.p[0][key]-wanted)>1e-5:
                        raise RuntimeError('Restore readback mismatch '+key)
                for axis,token in [(0,0x11060003),(2,0x11060004)]:
                    self.send(storage_query(axis,token),'Final read-only Flash status CH'+str(axis))
                    self.pump(.5,True)
                self.raw.flush()
                result['storage']=storage_frames(self.path.read_bytes())
                self.event('baseline_restored_enables_and_position_target_retained')
            elif action in ('position_trial','position_scan'):
                assert target is not None and 0<=target<360 and jerk in (8,10) and 60<=duration<=120
                self.motion_delta=wrap(target-self.initial['angle0'])
                distance_limit=170 if action=='position_scan' else 2
                if abs(self.motion_delta)>distance_limit or not self.d[0]['enabled']:
                    raise RuntimeError('Position trial outside planned distance or CH0 disabled')
                for key,wanted in dict(velocity_kp=p,velocity_ki=ki,velocity_kd=0,position_kp=8,position_kd=0,position_acc=10,position_dec=10).items():
                    if abs(self.p[0][key]-wanted)>1e-5:
                        raise RuntimeError('Unexpected position trial parameter '+key)
                self.displacement_bound=abs(self.motion_delta)+1.5
                self.armed=True
                self.send(position_jerk_parameter(jerk),'CH0 position jerk RAM only '+str(jerk))
                self.send(query(),'CH0 position parameter readback')
                self.pump(.7,True)
                if abs(self.p[0]['position_jerk']-jerk)>1e-5:
                    raise RuntimeError('Position jerk readback mismatch')
                self.event('position_command',target=target,vmax=1,jerk=jerk)
                self.send(control(0x61,target,1),'CH0 absolute position target')
                self.motion_time=time.monotonic()
                if self.capture_position_requested:
                    capture_factory = getattr(self, 'position_capture_factory', PositionCapture)
                    self.position_capture = capture_factory(
                        target, self.initial['angle0'], self.d[0]['target'], self.d[0]['tick'])
                motion_duration=abs(self.motion_delta)+duration if action=='position_scan' else duration
                self.pump(motion_duration,True)
                self.finish_position_capture()
                self.require_position_end()
                if abs(wrap(self.d[0]['target']-target))>1e-5 or self.basic['status0']&15!=0:
                    raise RuntimeError('Position target or mode not confirmed')
                self.event('position_hold_end')
            else:
                assert action == 'speed_pair' and p in (.36, .40, .44) and ki in (.60,.66) and test_speed in (.5,1) and 10 <= seconds <= 35
                cfg = self.p[0]
                expected = dict(velocity_kd=0, position_kp=8,
                                position_kd=0, velocity_acc=10, velocity_jerk=10, lpf=.5, shape=1)
                for key, wanted in expected.items():
                    if abs(cfg[key] - wanted) > 1e-5:
                        raise RuntimeError('Unexpected baseline ' + key)
                if not any(abs(cfg['velocity_ki']-allowed)<1e-5 for allowed in (.60,.66)):
                    raise RuntimeError('Unexpected initial I')
                if not .359 <= cfg['velocity_kp'] <= .441 or not self.d[0]['enabled']:
                    raise RuntimeError('Unexpected initial P or CH0 disabled')
                self.displacement_bound = seconds*test_speed + 12
                self.armed = True
                self.zero()
                self.send(fine_pid(2, (p, ki, 0)), 'CH0 velocity PID comparison in RAM: ' + str((p,ki,0)))
                self.send(query(), 'CH0 actual PID readback')
                self.pump(1.2, True)
                if abs(self.p[0]['velocity_kp'] - p) > 1e-5 or abs(self.p[0]['velocity_ki'] - ki) > 1e-5 or self.p[0]['velocity_kd'] != 0:
                    raise RuntimeError('PID readback mismatch')
                self.leg(test_speed, seconds, 'positive')
                self.pump(2, True)
                self.leg(-test_speed, seconds, 'negative')
                self.pump(3, True)
                self.event('run_ended_at_zero_speed')
                if abs(self.d[0]['command']) > .0001 or abs(self.d[0]['velocity']) >= .1:
                    raise RuntimeError('Run did not finish at zero speed')
            result['status'] = 'completed'
        except BaseException as ex:
            result.update(status='failed', error=str(ex))
            if self.armed:
                try:
                    self.send(control(0x62), 'GUARD disable CH0 only; CH2 unchanged')
                    self.pump(.3)
                except Exception as stop_error:
                    result['stop_error'] = str(stop_error)
        finally:
            result.update(last_debug=self.d, last_parameters=self.p, last_basic=self.basic,
                          tx=self.tx, events=self.events)
            self.raw.flush()
            self.raw.close()
            if self.port:
                self.port.close()
            self.path.with_suffix('.outcome.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        print('RESULT', json.dumps(result), flush=True)
        return result['status'] == 'completed'


def describe(values):
    if not values:
        return dict(n=0)
    return dict(n=len(values), mean=statistics.mean(values), std=statistics.pstdev(values),
                rms=math.sqrt(statistics.mean(x*x for x in values)),
                max_abs=max(map(abs, values)), peak_to_peak=max(values)-min(values))


def window_velocity_error(rows, target, interval_ms):
    # Angle displacement over an EXACT device-time window, not a filtered
    # instantaneous velocity. Overlapping windows are not independent trials.
    lookup = {d['tick']: d for d in rows}
    errors = []
    for row in rows:
        old = lookup.get((row['tick']-interval_ms) & 0xffffffff)
        if old:
            errors.append(target-wrap(row['angle']-old['angle'])/(interval_ms*.001))
    return describe(errors)


def summarize(raw):
    outcome = json.loads(raw.with_suffix('.outcome.json').read_text(encoding='utf-8'))
    debug, basic, params, parser = decode(raw.read_bytes())
    rows = [d for d in debug if d['axis'] == 0]
    result = dict(file=raw.name, status=outcome['status'], parser=parser)
    if not rows:
        return result
    if outcome.get('action') == 'speed_pair':
        result['velocity_p'] = outcome['velocity_p']
        result['velocity_i'] = outcome.get('velocity_i',.66)
        result['test_speed'] = outcome.get('test_speed',1)
        for name, speed in [('positive', result['test_speed']), ('negative', -result['test_speed'])]:
            start = next((e for e in outcome['events'] if e['name'] == name + '_measurement_start'), None)
            end = next((e for e in outcome['events'] if e['name'] == name + '_measurement_end'), None)
            if start and end:
                part = [d for d in rows if 0 < ((d['tick']-start['device_tick']) & 0xffffffff) <= ((end['device_tick']-start['device_tick']) & 0xffffffff)]
                result[name] = dict(error_dps=describe([speed-d['velocity'] for d in part]),
                                    output_V=describe([d['output'] for d in part]),
                                    displacement_error_100ms_dps=window_velocity_error(part, speed, 100),
                                    displacement_error_1s_dps=window_velocity_error(part, speed, 1000),
                                    duration_s=((end['device_tick']-start['device_tick']) & 0xffffffff)*.001)
    else:
        commands = [t for t in outcome.get('tx', []) if len(bytes.fromhex(t['hex'])) == 32 and bytes.fromhex(t['hex'])[2] == 0x61]
        if commands:
            command = commands[-1]
            tick = command['last_ch0_tick']
            target = struct.unpack_from('>i', bytes.fromhex(command['hex']), 3)[0]/1e5
            start_angle = outcome['preflight']['debug']['0']['angle']
            direction = 1 if wrap(target-start_angle) >= 0 else -1
            part = [d for d in rows if ((d['tick']-tick)&0xffffffff) < 0x80000000 and abs(wrap(d['target']-target)) < 1e-5]
            if part:
                tail = [d for d in part if ((part[-1]['tick']-d['tick'])&0xffffffff) <= 60000]
                arrived = next((d for d in part if d['in_position']), None)
                reference_end = next((d for d in part if not d['busy']), None)
                trailing=[]
                for d in reversed(part):
                    if not d['in_position'] or abs(wrap(target-d['angle']))>1/3600:
                        break
                    trailing.append(d)
                result.update(target=target, overshoot_arcsec=max(0, max(direction*wrap(d['angle']-target)*3600 for d in part)),
                              first_arrival_s=((arrived['tick']-tick)&0xffffffff)*.001 if arrived else None,
                              reference_end_s=((reference_end['tick']-tick)&0xffffffff)*.001 if reference_end else None,
                              trailing_arrived_s=((part[-1]['tick']-trailing[-1]['tick'])&0xffffffff)*.001 if trailing else 0,
                              arrival_dropouts=sum(bool(a['in_position']) and not b['in_position'] for a,b in zip(part,part[1:])),
                              tail60=dict(error_arcsec=describe([wrap(target-d['angle'])*3600 for d in tail]),
                                          arrived=sum(bool(d['in_position']) for d in tail), samples=len(tail),
                                          duration_s=((tail[-1]['tick']-tail[0]['tick'])&0xffffffff)*.001,
                                          passed=bool(tail) and ((tail[-1]['tick']-tail[0]['tick'])&0xffffffff)>=59000 and all(d['in_position'] and abs(wrap(target-d['angle']))<=1/3600 for d in tail)),
                              max_DA=max(abs(d['output']) for d in part))
                # Basic feedback is nominally 100Hz, but has no device tick.
                # The preflight starts on the approach side of each bounded
                # move. Report its sampled maximum separately from D0 timing.
                if basic:
                    result['basic_100Hz_overshoot_arcsec']=max(0,max(direction*wrap(b['angle0']-target)*3600 for b in basic))
                    result['maximum_sampled_overshoot_arcsec']=max(result['overshoot_arcsec'],result['basic_100Hz_overshoot_arcsec'])
                crossed=next((d for d in part if direction*wrap(d['angle']-target)>0),None)
                result['first_crossing_D0_s']=((crossed['tick']-tick)&0xffffffff)*.001 if crossed else None
    initial = outcome.get('initial', outcome.get('preflight', {}).get('basic', {}))
    if basic and 'angle2' in initial:
        result['max_CH2_delta_deg'] = max(abs(wrap(b['angle2']-initial['angle2'])) for b in basic)
    raw.with_suffix('.metrics.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result), flush=True)
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--action', choices=['flash_status', 'restore_baseline', 'speed_pair', 'position_trial', 'position_scan', 'summarize'], required=True)
    ap.add_argument('--folder', type=Path, required=True)
    ap.add_argument('--tag')
    ap.add_argument('--p', type=float, choices=[.36, .40, .44], default=.4)
    ap.add_argument('--i', type=float, choices=[.60,.66], default=.66)
    ap.add_argument('--speed', type=float, choices=[.5,1], default=1)
    ap.add_argument('--target', type=float)
    ap.add_argument('--jerk', type=float, choices=[8,10], default=10)
    ap.add_argument('--duration', type=float, default=90)
    ap.add_argument('--seconds', type=float, default=25)
    ap.add_argument('--capture', action='store_true')
    ap.add_argument('--capture-position', action='store_true',
                    help='Position trial/scan only: rolling D5 capture, freeze 0.7s after crossing/arrival')
    ap.add_argument('--ignore-ch2-position', action='store_true', help='Only after onsite operator confirms CH2 fixed; record feedback without displacement abort')
    args = ap.parse_args()
    if args.action == 'summarize':
        for path in sorted(args.folder.glob('*.rx.bin')):
            if path.with_suffix('.outcome.json').exists():
                summarize(path)
    else:
        if not args.tag:
            ap.error('--tag is required for live actions')
        run = TuningRun(args.folder, args.tag)
        run.capture_requested = args.capture
        run.capture_position_requested = args.capture_position
        run.ignore_ch2_position = args.ignore_ch2_position
        if not run.execute_tuning(args.action, args.p, args.seconds, args.i, args.speed,args.target,args.jerk,args.duration):
            sys.exit(1)


if __name__ == '__main__':
    main()
