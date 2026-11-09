"""Voltage-domain matched-angle steady-speed identification; no device writes."""
from pathlib import Path
import json,sys,statistics,math
from analyze_scan import decode,timed_basic,stats

def analyze(folder,tags):
    result={"scope":"DA voltage and encoder steady-speed relation only; no measured current, torque, inertia or transient stopping model", "runs":[]}
    speed_groups={}
    for tag in tags:
        outcome=json.loads((folder/(tag+'.rx.outcome.json')).read_text(encoding='utf-8'))
        if outcome['status']!='completed':raise RuntimeError('Incomplete sweep '+tag)
        speed=outcome['test_speed'];raw=(folder/(tag+'.rx.bin')).read_bytes()
        ds,_,_,_=decode(raw);ds=[x for x in ds if x['axis']==0];bs=timed_basic(raw)
        groups={};run={"tag":tag,"test_speed":speed,"directions":{}}
        for label,direction in [('positive',1),('negative',-1)]:
            start=next(e['device_tick'] for e in outcome['events'] if e['name']==label+'_measurement_start')
            end=next(e['device_tick'] for e in outcome['events'] if e['name']==label+'_measurement_end')
            rows=[x for x in ds if start<x['tick']<=end and 10.5<=x['angle']<13.5]
            if len(rows)<30:raise RuntimeError('Insufficient matched-angle coverage '+tag+label)
            if any(abs(x['command']-direction*speed)>1e-5 or not x['enabled'] or x['watchdog'] or x['encoder_errors'] for x in rows):raise RuntimeError('Invalid measurement status')
            bins={}
            for x in rows:bins.setdefault(math.floor(x['angle']*4)/4,[]).append(x['output'])
            groups[label]=bins
            errors=[x['velocity']-direction*speed for x in bs if start+1000<=x['tick']<=end]
            run['directions'][label]={"matched_angle_deg":[min(x['angle'] for x in rows),max(x['angle'] for x in rows)],"DA_V":stats([x['output'] for x in rows]),"one_second_speed_error_dps":stats(errors),"bins":{str(k):{"mean_DA_V":statistics.mean(v),"samples":len(v)} for k,v in bins.items()}}
        common=sorted(set(groups['positive'])&set(groups['negative']))
        if len(common)<8:raise RuntimeError('Insufficient bidirectional angle overlap')
        pos=statistics.mean(statistics.mean(groups['positive'][k]) for k in common)
        neg=statistics.mean(statistics.mean(groups['negative'][k]) for k in common)
        run['matched_bin_count']=len(common);run['positive_mean_DA_V']=pos;run['negative_mean_DA_V']=neg
        run['direction_symmetric_bias_V']=(pos+neg)/2;run['direction_odd_DA_V']=(pos-neg)/2
        speed_groups[speed]=run;result['runs'].append(run)
    if set(speed_groups)=={.5,1}:
        lo,hi=speed_groups[.5],speed_groups[1]
        slope=2*(hi['direction_odd_DA_V']-lo['direction_odd_DA_V'])
        coulomb=2*lo['direction_odd_DA_V']-hi['direction_odd_DA_V']
        offset=statistics.mean(x['direction_symmetric_bias_V'] for x in (lo,hi))
        result['constrained_constant_friction_fit']={"bias_V":offset,"direction_odd_V":statistics.mean(x['direction_odd_DA_V'] for x in (lo,hi)),"viscous_slope_applied":False,"reason":"The unconstrained tiny negative slope is not a validated physical viscous coefficient; do not apply it to a controller.","controller_applied":False}
        result['two_speed_candidate_fit']={"formula":"DA_V = bias_V + coulomb_V*sign(velocity_dps) + slope_V_per_dps*velocity_dps", "bias_V":offset,"coulomb_V":coulomb,"slope_V_per_dps":slope,"bias_change_between_speeds_V":hi['direction_symmetric_bias_V']-lo['direction_symmetric_bias_V'],"limitations":"Two speeds, one pair each, limited angle region; extrapolation toward zero speed and controller feedforward NOT validated; DA includes controller/driver bias and load, and is not measured current."}
    (folder/'bandrelease_matched_friction_metrics.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps({"runs":[{k:r[k] for k in ('tag','test_speed','positive_mean_DA_V','negative_mean_DA_V','direction_symmetric_bias_V','direction_odd_DA_V')} for r in result['runs']],"fit":result.get('two_speed_candidate_fit')}))
    return result
if __name__=='__main__':analyze(Path(__file__).resolve().parent,sys.argv[1:])
