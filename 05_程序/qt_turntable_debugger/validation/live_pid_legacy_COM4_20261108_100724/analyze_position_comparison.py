"""Offline position/cruise acceptance using preserved raw feedback and D5 CSV."""
from pathlib import Path
import contextlib
import csv
import io
import json
import sys

from analyze_scan import decode, stats, timed_basic, wrap
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'position-tools-20261106'))
from live_ch0_tuning import summarize


def analyze(folder, tag):
    raw_path = folder/(tag+'.rx.bin')
    with contextlib.redirect_stdout(io.StringIO()):
        result = summarize(raw_path)
    outcome = json.loads(raw_path.with_suffix('.outcome.json').read_text(encoding='utf-8'))
    target = result['target']
    start = outcome['preflight']['debug']['0']['angle']
    direction = 1 if wrap(target-start)>0 else -1
    data = raw_path.read_bytes()
    debug, _, _, _ = decode(data)
    debug = [x for x in debug if x['axis']==0 and abs(wrap(x['target']-target))<1e-5]
    basic = timed_basic(data)
    cruise = [x for x in debug if abs(x['command']-direction)<1e-5 and
              abs(x['reference_velocity']-direction)<1e-5]
    if cruise:
        errors = [x['velocity']-direction for x in basic
                  if cruise[0]['tick']+3000<=x['tick']<=cruise[-1]['tick']-100]
        if errors:
            result['cruise_1s_speed_error'] = stats(errors)
            result['cruise_speed_005_sampled_pass'] = max(map(abs,errors))<=.005
    tail = [x for x in basic if debug[-1]['tick']-60000<=x['tick']<=debug[-1]['tick']]
    if tail:
        result['tail60_basic'] = dict(error_arcsec=stats([wrap(target-x['angle'])*3600 for x in tail]),
            not_arrived_samples=sum(not bool(x['status']&64) for x in tail),
            arrival_dropouts=sum(bool(a['status']&64) and not bool(b['status']&64)
                                 for a,b in zip(tail,tail[1:])),
            duration_s=(tail[-1]['tick']-tail[0]['tick'])*.001)
        result['tail60_basic']['passed'] = (result['tail60_basic']['duration_s']>=59 and
            all(x['status']&64 and abs(wrap(target-x['angle']))<=1/3600 for x in tail))
    capture = folder/(tag+'_capture_1khz.csv')
    if capture.exists():
        with capture.open(newline='',encoding='utf-8') as stream:
            records = list(csv.DictReader(stream))
        peak = max(0,max(direction*wrap(float(x['angle'])-target)*3600 for x in records))
        result['captured_1khz_peak_overshoot_arcsec'] = peak
        result['maximum_sampled_overshoot_arcsec'] = max(result['maximum_sampled_overshoot_arcsec'],peak)
        result['capture_samples'] = len(records)
    result['position_2arcsec_sampled_pass'] = result['maximum_sampled_overshoot_arcsec']<=2
    result['velocity_PID'] = [outcome['preflight']['parameters']['0'][key]
                             for key in ('velocity_kp','velocity_ki','velocity_kd')]
    result['position_PID'] = [outcome['preflight']['parameters']['0'][key]
                             for key in ('position_kp','position_ki_reserved','position_kd')]
    (folder/(tag+'_validated_metrics.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(dict(tag=tag,maximum_sampled_overshoot_arcsec=result['maximum_sampled_overshoot_arcsec'],
        captured_1khz_peak=result.get('captured_1khz_peak_overshoot_arcsec'),
        tail60_basic=result.get('tail60_basic'),cruise_1s_speed_error=result.get('cruise_1s_speed_error'))))
    return result


if __name__=='__main__':
    for tag in sys.argv[1:]:
        analyze(Path(__file__).resolve().parent,tag)
