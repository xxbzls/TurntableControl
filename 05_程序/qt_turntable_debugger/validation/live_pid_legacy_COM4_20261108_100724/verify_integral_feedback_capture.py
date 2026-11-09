"""Verify the I update of a frozen velocity-mode D5 capture; read-only offline."""
from pathlib import Path
import collections
import csv
import ctypes
import json
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pid_core_ab_20261108'))
from test_integral_feedback import C


def verify(folder,tag):
    rows=list(csv.DictReader((folder/(tag+'_1khz.csv')).open(newline='',encoding='utf-8')))
    download=json.loads((folder/(tag+'_download.json')).read_text(encoding='utf-8'))
    assert download['status']=='downloaded' and download.get('restored')
    kp,ki,kd=download['capture_parameters'][:3]
    assert abs(kp-.4)<1e-5 and abs(ki-25.2)<1e-5 and kd==0
    assert all(int(r['flags'])&4 and not int(r['flags'])&(128|1024) for r in rows)
    f32=lambda x:ctypes.c_float(x).value
    memory=None;errors=[];marker_errors=[];corrected_checks=0
    for index,now in enumerate(rows):
        flags=int(now['flags'])
        if not flags&8192:
            memory=None
            continue
        if memory is None:
            if not index or int(now['seq'])==int(rows[index-1]['seq']):continue
            memory=C.memory()
            C.call('TT_IntegralFeedbackStep',memory,int(now['raw']),int(now['seq']),float(now['velocity']),.5)
            continue
        area=C.call('TT_IntegralFeedbackStep',memory,int(now['raw']),int(now['seq']),float(now['velocity']),.5)
        if bool(memory['corrected'].value)!=bool(flags&16384):marker_errors.append(int(now['tick']))
        before=rows[index-1]
        if flags&(8|64) or int(before['flags'])&8 or abs(float(now['i_candidate']))>=4.9999:
            memory=None
            continue
        old=float(before['i_candidate']);command=float(now['command']);velocity=float(now['velocity'])
        if flags&16384:
            expected=f32(old+ki*(command*.001-area));corrected_checks+=1
        else:expected=f32(old+f32(f32(ki*f32(command-velocity))*f32(.001)))
        errors.append(abs(expected-float(now['i_candidate'])))
    marked=sum(bool(int(r['flags'])&8192) for r in rows)
    reconciled=sum(bool(int(r['flags'])&16384) for r in rows)
    result=dict(rows=len(rows),marked=marked,reconciled=reconciled,checked=len(errors),
        corrected_rows_checked=corrected_checks,marker_mismatch_count=len(marker_errors),
        max_I_arithmetic_error_V=max(errors) if errors else None,
        seq_deltas=dict(collections.Counter((int(b['seq'])-int(a['seq']))%65536 for a,b in zip(rows,rows[1:]))),
        method_enabled=marked==len(rows),
        arithmetic_matched=bool(errors) and max(errors)<1e-6 and not marker_errors,
        repeat_skip_path_exercised=corrected_checks>0)
    result['passed']=result['method_enabled'] and result['arithmetic_matched']
    (folder/(tag+'_I_verification.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(dict(tag=tag,**result)))
    return result


if __name__=='__main__':
    if not verify(Path(__file__).resolve().parent,sys.argv[1])['passed']:raise SystemExit(1)
