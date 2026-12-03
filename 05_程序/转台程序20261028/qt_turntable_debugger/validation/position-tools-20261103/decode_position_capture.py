import argparse,csv,json,math,statistics,struct
from pathlib import Path

def wrap(x): return (x+180)%360-180

def decode(data):
    debug=[];basic=[];params=[];pos=0;bad=0;discard=0
    while pos+3<=len(data):
        if data[pos:pos+2]!=b'\xa5\xa5':pos+=1;discard+=1;continue
        typ=data[pos+2]
        if typ in (0,1):n=44
        elif typ==0xba:n=75
        elif typ==0xd0:
            if pos+6>len(data):break
            n=struct.unpack_from('<H',data,pos+4)[0]
            if (data[pos+3],n) not in [(1,72),(2,88),(3,89)]:pos+=1;discard+=1;continue
        elif typ==0xd7:
            if pos+6>len(data):break
            n=struct.unpack_from('<H',data,pos+4)[0]
            if data[pos+3]!=1 or n!=32:pos+=1;discard+=1;continue
        elif typ in (0xd4,0xd5,0xd6):
            if pos+6>len(data):break
            n=struct.unpack_from('<H',data,pos+4)[0]
            if data[pos+3]!=2 or not ((typ==0xd4 and n==88) or (typ==0xd5 and 85<=n<=297) or (typ==0xd6 and n==64)):pos+=1;discard+=1;continue
        else:pos+=1;discard+=1;continue
        if pos+n>len(data):break
        b=data[pos:pos+n];start=2 if typ in (0xd0,0xd4,0xd5,0xd6,0xd7) else 0
        if sum(b[start:-1])%256!=b[-1]:pos+=1;bad+=1;continue
        pos+=n
        if typ==0xd0:
            axis=b[87] if n==89 else 2
            raw=struct.unpack_from('<3I',b,14);vel=struct.unpack_from('<3f',b,26)
            target,cmd,ref,rv,out=struct.unpack_from('<5f',b,38)
            if axis not in (0,2) or not all(math.isfinite(x) for x in [*vel,target,cmd,ref,rv,out]):continue
            angle=raw[axis]*360/33554432
            row=dict(axis=axis,tick=struct.unpack_from('<I',b,6)[0],sequence=struct.unpack_from('<I',b,10)[0],raw=raw[axis],angle=angle,velocity=vel[axis],target=target,command=cmd,reference=ref,reference_velocity=rv,output=out,zone=b[58],busy=b[59],in_position=b[60],watchdog=b[61],enabled=b[62],encoder_status=struct.unpack_from('<H',b,63)[0],encoder_errors=struct.unpack_from('<H',b,65)[0],sample_seq=struct.unpack_from('<H',b,67)[0],last_error=b[69],rejected=b[70],error=wrap(target-angle),tracking_error=wrap(ref-angle))
            if n>=88:row.update(zip(['vmax','acc','dec','jerk'],struct.unpack_from('<4f',b,71)))
            debug.append(row)
        elif typ in (0,1):
            row={}
            for a in range(3):row.update({f'status{a}':b[4+a],f'angle{a}':struct.unpack_from('>i',b,7+a*4)[0]/1e5,f'mean_velocity{a}':struct.unpack_from('>i',b,19+a*4)[0]/1e5,f'output{a}':struct.unpack_from('>i',b,31+a*4)[0]/1e5})
            basic.append(row)
        elif typ==0xd4:
            vals=struct.unpack_from('<14f',b,16)
            names=['velocity_kp','velocity_ki','velocity_kd','position_kp','position_ki_reserved','position_kd','velocity_acc','velocity_jerk','lpf','position_vmax','position_acc','position_dec','position_jerk','i_limit']
            p=dict(axis=b[6],tick=struct.unpack_from('<I',b,8)[0],revision=struct.unpack_from('<I',b,12)[0],enabled=b[84],shape=b[72],capture_state=b[73],capture_count=struct.unpack_from('<H',b,74)[0],capture_id=struct.unpack_from('<I',b,76)[0],capture_axis=b[85],last_error=b[86]);p.update(zip(names,vals));params.append(p)
    return debug,basic,params,dict(bad_checksum=bad,discarded=discard,remaining=len(data)-pos)

def main():
    ap=argparse.ArgumentParser();ap.add_argument('raw');args=ap.parse_args();path=Path(args.raw)
    debug,basic,params,parser=decode(path.read_bytes());summary={'raw_file':str(path),'bytes':path.stat().st_size,'parser':parser,'basic_frames':len(basic),'debug_frames':len(debug),'parameter_frames':len(params),'last_basic':basic[-1] if basic else None,'axes':{}}
    for a in [0,2]:
        rows=[r for r in debug if r['axis']==a]
        entry={'frames':len(rows),'last_parameters':next((p for p in reversed(params) if p['axis']==a),None)}
        if rows:
            entry.update(duration_s=((rows[-1]['tick']-rows[0]['tick'])&0xffffffff)*.001,first=rows[0],last=rows[-1],error_min=min(r['error'] for r in rows),error_max=max(r['error'] for r in rows),error_mean=statistics.mean(r['error'] for r in rows),output_min=min(r['output'] for r in rows),output_max=max(r['output'] for r in rows),zones=sorted(set(r['zone'] for r in rows)),enabled_states=sorted(set(r['enabled'] for r in rows)),arrived_samples=sum(bool(r['in_position']) for r in rows),watchdog_samples=sum(bool(r['watchdog']) for r in rows))
            one=[]
            for i in range(0,len(rows),20):
                part=rows[i:i+20];one.append(dict(tick=part[-1]['tick'],error_mean=statistics.mean(r['error'] for r in part),error_min=min(r['error'] for r in part),error_max=max(r['error'] for r in part),output_mean=statistics.mean(r['output'] for r in part),zone=part[-1]['zone']))
            entry['approx_one_second']=one
        summary['axes'][str(a)]=entry
    for suffix,rows in [('debug.csv',debug),('basic.csv',basic),('parameters.csv',params)]:
        if rows:
            with path.with_suffix('.'+suffix).open('w',newline='',encoding='utf-8') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    path.with_suffix('.summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf-8')
    print(json.dumps(summary,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
