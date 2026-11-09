"""Offline position/cruise acceptance using preserved raw feedback and D5 CSV."""
from pathlib import Path
import contextlib
import csv
import ctypes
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
        marked=[x for x in records if int(x['flags'])&2048 and not int(x['flags'])&128]
        result['terminal_integral_marked_samples']=len(marked)
        result['terminal_early_unwind_marked_samples']=sum(
            bool(int(x['flags'])&4096) and not bool(int(x['flags'])&128) for x in records)
        result['terminal_band_release_samples']=sum(bool(int(x['flags'])&32768) and not bool(int(x['flags'])&128) for x in records)
        release_errors=[]
        width=outcome['preflight']['parameters']['0']['position_kp']*.5/3600
        for before,now in zip(records,records[1:]):
            flags=int(now['flags'])
            if not flags&32768:continue
            # The position writer gates the next PID cycle using the preceding
            # snapshot. Never treat the capture's newer encoder sample as that gate.
            valid=(not flags&(4|128|1024) and flags&64 and flags&2048 and
                   not flags&4096 and int(now['tick'])-int(before['tick'])==1 and
                   abs(wrap(float(before['angle'])-target))*3600<=.500001 and
                   abs(float(before['velocity']))<=.100001 and
                   abs(float(now['command']))<=width+1e-8)
            if not valid:release_errors.append(int(now['tick']))
        result['terminal_band_release_gate_mismatch_rows']=release_errors
        result['displacement_integral_samples']=sum(bool(int(x['flags'])&8192) for x in records)
        result['displacement_reconciled_samples']=sum(bool(int(x['flags'])&16384) for x in records)
        areas={};marker_mismatches=0
        if result['displacement_integral_samples']:
            # Interpret the actual helper used by this candidate. Seed only
            # after a fresh snapshot, where a previous prediction debt is clear.
            sys.path.insert(0,str(folder.parent/'pid_core_ab_20261108'))
            from test_integral_feedback import C
            memory=None
            for index,row in enumerate(records):
                if not int(row['flags'])&8192:
                    memory=None
                    continue
                if memory is None:
                    if not index or int(row['seq'])==int(records[index-1]['seq']):continue
                    memory=C.memory()
                    C.call('TT_IntegralFeedbackStep',memory,int(row['raw']),int(row['seq']),float(row['velocity']),.5)
                    continue
                areas[index]=C.call('TT_IntegralFeedbackStep',memory,int(row['raw']),int(row['seq']),float(row['velocity']),.5)
                marker_mismatches+=int(bool(memory['corrected'].value)!=bool(int(row['flags'])&16384))
                if int(row['flags'])&8 or (int(row['flags'])&64 and float(row['i_candidate'])==0):
                    memory=None # ISR reset after saturation or bounded recovery reached zero
            result['displacement_marker_mismatch_rows']=marker_mismatches
        if marked:
            f32=lambda value: ctypes.c_float(value).value
            p=outcome['preflight']['parameters']['0']
            width=f32(p['position_kp']*.5*f32(1/3600))
            errors=[]
            for index,(before,now) in enumerate(zip(records,records[1:]),1):
                flags=int(now['flags'])
                # Early-unwind records identify their direction from the
                # consumed command. Older stalled hints lack that wire field.
                if (not flags&2048 or flags&(8|128|1024) or
                        (flags&64 and not flags&(4096|32768)) or not flags&16 or
                        int(now['tick'])-int(before['tick'])!=1):
                    continue
                old=float(before['i_candidate']);command=float(now['command'])
                if command*old>0:
                    command=f32(command-width) if command>width else f32(command+width) if command< -width else 0
                if flags&16384:
                    if index not in areas:continue
                    expected=f32(old+p['velocity_ki']*(command*.001-areas[index]))
                else:
                    increment=f32(f32(p['velocity_ki']*f32(command-float(now['velocity'])))*f32(.001))
                    expected=f32(old+increment)
                if flags&(4096|32768):
                    direction=(-1 if old>0 else 1) if flags&32768 else (1 if float(now['command'])>0 else -1)
                    expected=f32(expected+f32(f32(direction*f32(.02))*f32(.001)))
                    if expected*old<0:expected=0
                errors.append(abs(expected-float(now['i_candidate'])))
            result['terminal_integral_arithmetic_check']=dict(checked_rows=len(errors),
                max_error_volts=max(errors) if errors else None,
                matched=bool(errors) and max(errors)<1e-6 and not marker_mismatches)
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
