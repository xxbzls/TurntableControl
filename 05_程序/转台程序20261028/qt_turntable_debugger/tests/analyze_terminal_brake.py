"""Offline reference audit / terminal-command replay. Never opens a serial port.

Inputs are laboratory D0 CSVs (axis,tick,angle,target,reference,
reference_velocity,velocity,command,busy) and optional D5 record CSVs.
Replay holds the recorded plant motion fixed: it CANNOT predict new overshoot.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path

COUNT_DEG = 360.0 / 33554432
TOLERANCE = 1.0 / 3600

def wrap(value):
    return (value + 180.0) % 360.0 - 180.0

def choose_brake(error, speed, governed, requested, vmax, *, finished=True,
                 enabled=True, axis=0, direct=False, micro=False, window=.010):
    """Arithmetic model of the C selector AND its caller's eligibility gates."""
    if not enabled or axis != 0 or direct or micro or not finished:
        return governed, False
    values = (error, speed, governed, requested, vmax, window)
    if not all(map(math.isfinite, values)) or vmax <= 0 or window <= 0:
        return governed, False
    if abs(error) > .01 or max(abs(speed), abs(governed), abs(requested)) > .1:
        return governed, False
    if abs(speed) * window <= COUNT_DEG:
        return governed, False
    if abs(error) <= TOLERANCE and abs(speed) * window <= TOLERANCE:
        return governed, False
    requested = min(vmax, max(-vmax, requested))
    if speed * (requested - speed) >= 0 or speed * (requested - governed) > 0:
        return governed, False
    return requested, True

class RestSCurve:
    """Independent scalar rest-to-rest seven-phase kinematic reference.

    Standard analytic ramp timing, independent of the firmware source/state.
    Comparing sampled logs does not execute or prove all cases of the C planner.
    """
    @staticmethod
    def ramp(speed, acceleration, jerk):
        tj = min(math.sqrt(speed / jerk), acceleration / jerk)
        flat = max(0.0, speed / acceleration - acceleration / jerk)
        return tj, flat

    def __init__(self, start, target, vmax, acc, dec, jerk):
        if not all(math.isfinite(x) for x in (start,target,vmax,acc,dec,jerk)) or min(vmax,acc,dec,jerk)<=0:
            raise ValueError('Finite positive motion limits required')
        self.start=start; self.target=target; distance=abs(target-start)
        direction=1 if target>=start else -1
        def distance_for(speed):
            u,uf=self.ramp(speed,acc,jerk);d,df=self.ramp(speed,dec,jerk)
            return speed*(2*u+uf+2*d+df)/2
        lo,hi=0.0,vmax
        for _ in range(80):
            mid=(lo+hi)/2
            if distance_for(mid)>distance:hi=mid
            else:lo=mid
        peak=(lo+hi)/2
        up,up_flat=self.ramp(peak,acc,jerk);down,down_flat=self.ramp(peak,dec,jerk)
        cruise=max(0.0,(distance-distance_for(peak))/peak) if peak else 0
        self.phases=list(zip([direction*jerk,0,-direction*jerk,0,-direction*jerk,0,direction*jerk],
                            [up,up_flat,up,cruise,down,down_flat,down]))
        self.duration=sum(t for _,t in self.phases)

    def state(self, when):
        t=max(0.0,when);x=self.start;v=a=0.0
        for jerk,duration in self.phases:
            step=min(t,duration)
            x+=v*step+a*step*step/2+jerk*step**3/6
            v+=a*step+jerk*step*step/2;a+=jerk*step;t-=step
            if t<=0:break
        return x,v,a

def audit_reference(rows, start, target, command_tick, vmax, acc, dec, jerk):
    distance=wrap(target-start)
    oracle=RestSCurve(start,start+distance,vmax,acc,dec,jerk)
    points=[r for r in rows if r['axis']==0 and abs(wrap(r['target']-target))<1e-5
            and ((int(r['tick'])-command_tick)&0xffffffff)<0x80000000]
    if not points:raise ValueError('No matching CH0 D0 rows')
    # A command's last received device tick precedes actual execution. Fit a
    # constant 0..100ms alignment, never an arbitrary per-sample time warping.
    best=None
    for delay_ms in range(101):
        errors=[];speed_errors=[]
        for r in points:
            elapsed=((int(r['tick'])-command_tick)&0xffffffff)*.001-delay_ms*.001
            x,v,_=oracle.state(elapsed)
            errors.append(wrap(r['reference']-x));speed_errors.append(r['reference_velocity']-v)
        score=sum(e*e for e in errors)/len(errors)
        if best is None or score<best['rms_position_error_deg']**2:
            best=dict(alignment_ms=delay_ms,rms_position_error_deg=math.sqrt(score),
                      max_position_error_deg=max(map(abs,errors)),max_velocity_error_dps=max(map(abs,speed_errors)))
    best.update(oracle_duration_s=oracle.duration,reference_overshoot_arcsec=max(0,max(
        (1 if distance>=0 else -1)*wrap(r['reference']-target)*3600 for r in points)),
        scope='Recorded D0 samples versus independent rest-to-rest kinematics; not full C or plant validation')
    return best

def measure_response(rows, start, target, command_tick):
    direction=1 if wrap(target-start)>=0 else -1
    rows=[r for r in rows if r['axis']==0 and abs(wrap(r['target']-target))<1e-5
          and ((int(r['tick'])-command_tick)&0xffffffff)<0x80000000]
    peak=max(direction*r['reference_velocity'] for r in rows)
    rises={}
    for key in ['reference_velocity','command','velocity']:
        rises[key]={str(level):next((((int(r['tick'])-command_tick)&0xffffffff)*.001
            for r in rows if peak>0 and direction*r[key]>=peak*level),None)
            for level in [.1,.5,.9]}
    end=next((r for r in rows if not r['busy']),None)
    return dict(reference_peak_dps=peak,first_level_crossing_s=rises,
        max_tracking_error_deg=max(abs(wrap(r['reference']-r['angle'])) for r in rows),
        actual_angle_at_reference_end=end['angle'] if end else None,
        actual_speed_at_reference_end=end['velocity'] if end else None,
        scope='Sampled D0 first-crossing timing, not a fitted motor model or settled-speed claim; D5 is needed for exact consumed-command alignment')

def replay(records, debug, target, kp, kd, window, direction):
    ticks=[int(r['tick']) for r in debug]
    if any(a>b for a,b in zip(ticks,ticks[1:])):
        raise ValueError('Use a single monotone device-tick segment for replay')
    selected=[];outputs=[];errors=[]
    for r in records:
        index=bisect.bisect_right(ticks,int(r['tick']))-1
        if index<0:raise ValueError('D0 does not cover D5 beginning')
        state=debug[index]
        if int(r['tick'])-int(state['tick'])>100:raise ValueError('D0 state too old for eligibility')
        error=wrap(target-r['angle'])
        requested=state['reference_velocity']+kp*wrap(state['reference']-r['angle'])-kd*(r['velocity']-state['reference_velocity'])
        requested=max(-state['vmax'],min(state['vmax'],requested))
        command,active=choose_brake(error,r['velocity'],r['command'],requested,state['vmax'],
                                   finished=not state['busy'],window=window)
        outputs.append(command);selected.append(active);errors.append(error)
    crossing=next((i for i,e in enumerate(errors) if direction*e<0),None)
    result=dict(records=len(records),selected_requests=sum(selected),
                scope='Command-selector replay on FIXED recorded motion, not a closed-loop simulation; no predicted overshoot')
    if crossing is not None:
        result.update(first_cross_tick=int(records[crossing]['tick']),
            recorded_command_at_cross=records[crossing]['command'],
            proposed_request_at_cross=outputs[crossing],
            proposed_consumption_delay_ms=1,
            recorded_nonpositive_command_delay_ms=next((int(r['tick'])-int(records[crossing]['tick'])
                for r in records[crossing:] if direction*r['command']<=0),None))
    return result

def read_csv(path):
    with Path(path).open(encoding='utf-8-sig',newline='') as f:
        return [{k:float(v) for k,v in row.items()} for row in csv.DictReader(f)]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--debug-csv',type=Path,required=True);p.add_argument('--capture-csv',type=Path)
    p.add_argument('--start',type=float,required=True);p.add_argument('--target',type=float,required=True)
    p.add_argument('--command-tick',type=int,required=True);p.add_argument('--vmax',type=float,default=1)
    p.add_argument('--acc',type=float,default=10);p.add_argument('--dec',type=float,default=10);p.add_argument('--jerk',type=float,default=10)
    p.add_argument('--kp',type=float,default=8);p.add_argument('--kd',type=float,default=0)
    p.add_argument('--window-ms',type=float,default=10);p.add_argument('--output',type=Path)
    a=p.parse_args();debug=[r for r in read_csv(a.debug_csv) if r['axis']==0]
    result={'reference_audit':audit_reference(debug,a.start,a.target,a.command_tick,a.vmax,a.acc,a.dec,a.jerk)}
    result['response_measurements']=measure_response(debug,a.start,a.target,a.command_tick)
    if a.capture_csv:result['terminal_replay']=replay(read_csv(a.capture_csv),debug,a.target,a.kp,a.kd,a.window_ms*.001,
                                                   1 if wrap(a.target-a.start)>=0 else -1)
    text=json.dumps(result,indent=2)
    if a.output:a.output.write_text(text+'\n',encoding='utf-8')
    print(text)

if __name__=='__main__':main()
