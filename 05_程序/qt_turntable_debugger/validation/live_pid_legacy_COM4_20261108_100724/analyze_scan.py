"""Offline comparisons using device ticks; never opens a serial port."""
from pathlib import Path
import json
import math
import statistics
import struct
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'position-tools-20261103'))
from decode_position_capture import decode, wrap


def timed_basic(data):
    """Associate 1s device speed replies with preceding CH0 D0 tick (<=40ms).

    Timing is used only for excluding stage boundaries. The speed itself is
    the firmware's sum of raw encoder increments across 1000 control ticks.
    """
    pos, tick, result = 0, None, []
    while pos+3 <= len(data):
        if data[pos:pos+2] != b'\xa5\xa5':
            pos += 1
            continue
        typ = data[pos+2]
        if typ in (0,1):
            size = 44
        elif typ == 0xba:
            size = 75
        elif typ in (0xd0,0xd4,0xd5,0xd6,0xd7):
            if pos+6 > len(data):
                break
            size = struct.unpack_from('<H',data,pos+4)[0]
            if not 12 <= size <= 297:
                pos += 1
                continue
        else:
            pos += 1
            continue
        if pos+size > len(data):
            break
        b = data[pos:pos+size]
        start = 2 if typ >= 0xd0 else 0
        if sum(b[start:-1])%256 != b[-1]:
            pos += 1
            continue
        pos += size
        if typ == 0xd0 and size == 89 and b[87] == 0:
            tick = struct.unpack_from('<I',b,6)[0]
        if typ in (0,1) and tick is not None:
            result.append(dict(tick=tick,velocity=struct.unpack_from('>i',b,19)[0]/1e5,
                               angle=struct.unpack_from('>i',b,7)[0]/1e5,status=b[4],
                               output=struct.unpack_from('>i',b,31)[0]/1e5))
    return result


def stats(values):
    return dict(n=len(values), mean=statistics.mean(values),
                rms=math.sqrt(statistics.mean(x*x for x in values)),
                std=statistics.pstdev(values), minimum=min(values),
                maximum=max(values), peak_absolute=max(map(abs, values)))


def main():
    folder = Path(__file__).resolve().parent
    tag = sys.argv[1]
    raw = folder / (tag + '.rx.bin')
    outcome = json.loads(raw.with_suffix('.outcome.json').read_text())
    rows, _, _, parser = decode(raw.read_bytes())
    rows = [r for r in rows if r['axis'] == 0]
    basic = timed_basic(raw.read_bytes())
    events = outcome['events']
    speed_limit = outcome.get('acceptance', {}).get('one_second_speed_error_dps', .01)
    test_speed=outcome.get('test_speed',1)
    result = dict(status=outcome['status'], parser=parser, segments=[], incomplete_segments=[],
                  one_second_speed_error_limit_dps=speed_limit)
    for event in events:
        if not event['name'].endswith('_measurement_start'):
            continue
        stem = event['name'][:-len('_measurement_start')]
        end = next((e for e in events if e['name'] == stem+'_measurement_end'), None)
        if end is None:
            result['incomplete_segments'].append(stem)
            continue
        part = [r for r in rows if event['device_tick'] <= r['tick'] <= end['device_tick']]
        direction = 1 if stem.endswith('_positive') else -1
        target_speed=direction*test_speed
        stage = next(e for e in reversed(events[:events.index(event)]) if e['name']=='stage_start')
        window_errors, durations = [], []
        window_rows = [r for r in rows
                       if event['device_tick']-1040 <= r['tick'] <= end['device_tick']]
        j = 0
        for i, row in enumerate(window_rows):
            while j+1 < i and row['tick']-window_rows[j+1]['tick'] >= 1000:
                j += 1
            dt = (row['tick']-window_rows[j]['tick'])*.001
            if dt >= 1 and event['device_tick']+100 <= row['tick'] <= end['device_tick']-100:
                window_errors.append(wrap(row['angle']-window_rows[j]['angle'])/dt-target_speed)
                durations.append(dt)
        duration = (part[-1]['tick']-part[0]['tick'])*.001
        # A 100ms edge exclusion covers D0/basic serialization skew; no filter
        # is applied to the 1s velocity values used for acceptance.
        measured = [r['velocity']-target_speed for r in basic
                    if event['device_tick']+100 <= r['tick'] <= end['device_tick']-100]
        result['segments'].append(dict(stage=stage['stage'], p=stage['p'], ki=stage.get('ki',.66),target_speed_dps=target_speed,
            direction=direction, duration_s=duration,
            sampled_realtime_error=stats([r['velocity']-target_speed for r in part]),
            net_speed=wrap(part[-1]['angle']-part[0]['angle'])/duration,
            max_abs_da=max(abs(r['output']) for r in part),
            firmware_1s_error=stats(measured),
            firmware_1s_within_001_count=sum(abs(x)<=.01 for x in measured),
            firmware_1s_within_limit_count=sum(abs(x)<=speed_limit for x in measured),
            firmware_1s_all_received_windows_pass=all(abs(x)<=speed_limit for x in measured),
            encoder_window_error=stats(window_errors),
            window_duration_range_s=[min(durations), max(durations)]))
    (folder/(tag+'_metrics.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
