"""Offline steady speed and zero-rate drift; never opens COM4."""
from pathlib import Path
import json
import sys
import statistics
from analyze_scan import decode, timed_basic, stats, wrap


def analyze(folder,tag):
    raw=(folder/(tag+'.rx.bin')).read_bytes()
    outcome=json.loads((folder/(tag+'.rx.outcome.json')).read_text(encoding='utf-8'))
    events={x['name']:x for x in outcome['events']}
    debug,_,_,parser=decode(raw);debug=[x for x in debug if x['axis']==0]
    basic=timed_basic(raw)
    start,end=events['zero_hold_start'],events['zero_hold_end']
    zero=[x for x in basic if start['device_tick']<=x['tick']<=end['device_tick']]
    ds=[x for x in debug if start['device_tick']<=x['tick']<=end['device_tick']]
    p=outcome['initial']['parameters']['0']
    def bias(row):return row['output']-p['velocity_kp']*(row['command']-row['velocity'])
    first=[x for x in ds if x['tick']<=start['device_tick']+1000]
    last=[x for x in ds if x['tick']>=end['device_tick']-1000]
    angle_change=statistics.mean(x['angle'] for x in last)-statistics.mean(x['angle'] for x in first)
    i_change=statistics.mean(bias(x) for x in last)-statistics.mean(bias(x) for x in first)
    result=dict(status=outcome['status'],scope='Velocity-only zero-rate diagnostic; NOT position-loop acceptance',parser=parser,
        zero_drift_arcsec=stats([wrap(x['angle']-start['anchor_angle'])*3600 for x in zero]),
        zero_1s_velocity_dps=stats([x['velocity'] for x in zero]),
        first_second_mean_I_V=statistics.mean(bias(x) for x in first),
        last_second_mean_I_V=statistics.mean(bias(x) for x in last),
        zero_integral_vs_displacement=dict(measured_delta_I_V=i_change,
            predicted_minus_Ki_delta_angle_V=-p['velocity_ki']*angle_change,
            residual_V=i_change+p['velocity_ki']*angle_change,
            scope='I estimated from DA-P with D=0; IIR boundary terms, timing and quantization remain'))
    if 'rate_measurement_start' in events:
        a,b=events['rate_measurement_start'],events['rate_measurement_end'];target=a['speed']
        steady=[x for x in basic if a['device_tick']+100<=x['tick']<=b['device_tick']-100]
        sd=[x for x in debug if a['device_tick']<=x['tick']<=b['device_tick']]
        result['steady']=dict(target_dps=target,duration_s=(b['device_tick']-a['device_tick'])/1000,
            one_second_error_dps=stats([x['velocity']-target for x in steady]),
            mean_DA_V=statistics.mean(x['output'] for x in sd),
            angle_range_deg=[min(x['angle'] for x in sd),max(x['angle'] for x in sd)])
    (folder/(tag+'_metrics.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(dict(tag=tag,**result)))
    return result


if __name__=='__main__':
    for tag in sys.argv[1:]:analyze(Path(__file__).resolve().parent,tag)
