"""Offline fixed-target D comparison; raw telemetry, no display averaging."""
from pathlib import Path
import json,sys,statistics,math
from analyze_scan import decode,timed_basic,stats,wrap

def analyze(folder,tag,partial=False):
    raw=(folder/(tag+'.rx.bin')).read_bytes();ds,_,_,parser=decode(raw)
    ds=[d for d in ds if d['axis']==0];bs=timed_basic(raw)
    op=folder/(tag+'.rx.outcome.json')
    if not op.exists():
        latest=ds[-1]
        print(json.dumps({'partial':True,'latest':{k:latest[k] for k in ('tick','angle','target','velocity','output','in_position')}}));return
    out=json.loads(op.read_text(encoding='utf-8'));result=dict(status=out['status'],error=out.get('error'),target=66,parameters=out.get('initial',{}).get('parameters',{}),stages=[],parser=parser)
    for start in [e for e in out['events'] if e['name']=='D_measurement_start']:
        end=next((e for e in out['events'] if e['name']=='D_measurement_end' and e['stage']==start['stage']),None)
        if end is None:continue
        rows=[r for r in bs if start['device_tick']<r['tick']<=end['device_tick']]
        debug=[r for r in ds if start['device_tick']<r['tick']<=end['device_tick']]
        if not rows or not debug:continue
        errors=[wrap(66-r['angle'])*3600 for r in rows];raw_errors=[wrap(66-r['angle'])*3600 for r in debug]
        da=[r['output'] for r in rows]
        row=dict(stage=start['stage'],position_D=start['kd'],duration_s=(end['device_tick']-start['device_tick'])/1000,angle_error_arcsec_100Hz=stats(errors),raw_D0_angle_error_arcsec=stats(raw_errors),DA_V_100Hz=stats(da),velocity_D0_dps=stats([r['velocity'] for r in debug]),outside_1arcsec_samples=sum(abs(e)>1 for e in errors),not_arrived_samples=sum(not r['status']&64 for r in rows),arrival_dropouts=sum(bool(a['status']&64) and not bool(b['status']&64) for a,b in zip(rows,rows[1:])))
        row['angle_peak_to_peak_arcsec']=max(errors)-min(errors);row['DA_peak_to_peak_V']=max(da)-min(da)
        result['stages'].append(row)
    result['D35_restored']=out.get('D35_restored');result['final_debug']=out.get('debug')
    (folder/(tag+'_metrics.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps({'status':result['status'],'stages':[{'stage':r['stage'],'mean_arcsec':r['angle_error_arcsec_100Hz']['mean'],'std_arcsec':r['angle_error_arcsec_100Hz']['std'],'peak_abs_arcsec':r['angle_error_arcsec_100Hz']['peak_absolute'],'peak_to_peak_arcsec':r['angle_peak_to_peak_arcsec'],'outside1':r['outside_1arcsec_samples'],'arrival_dropouts':r['arrival_dropouts'],'DA_std_V':r['DA_V_100Hz']['std'],'DA_peak_V':r['DA_V_100Hz']['peak_absolute']} for r in result['stages']],'D35_restored':result['D35_restored']}))
    return result
if __name__=='__main__':analyze(Path(__file__).resolve().parent,sys.argv[1])
