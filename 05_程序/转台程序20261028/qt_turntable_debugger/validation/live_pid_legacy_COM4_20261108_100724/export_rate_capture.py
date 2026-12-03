"""One user-authorized frozen CH0 D5 download; no PID or Flash writes."""
from pathlib import Path
import csv, json, math, struct, sys, time
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'position-tools-20261103'))
from live_ch0_position import Port, Run, capture_command, control, query

class CaptureTap(Port):
    def __init__(self):
        super().__init__(); self.buffer=b''; self.chunks={}
    def read(self):
        data=super().read(); self.buffer+=data
        while len(self.buffer)>=3:
            if self.buffer[:2]!=b'\xa5\xa5': self.buffer=self.buffer[1:]; continue
            typ=self.buffer[2]
            if typ in (0,1): n=44
            elif typ==0xba: n=75
            elif typ in (0xd0,0xd4,0xd5,0xd6,0xd7):
                if len(self.buffer)<6: break
                n=struct.unpack_from('<H',self.buffer,4)[0]
                if not 12<=n<=297: self.buffer=self.buffer[1:]; continue
            else: self.buffer=self.buffer[1:]; continue
            if len(self.buffer)<n: break
            frame=self.buffer[:n]; start=2 if typ>=0xd0 else 0
            if sum(frame[start:-1])%256!=frame[-1]: self.buffer=self.buffer[1:]; continue
            self.buffer=self.buffer[n:]
            if typ==0xd5:
                axis=frame[6]; ident=struct.unpack_from('<I',frame,8)[0]
                first=struct.unpack_from('<H',frame,12)[0]
                count=frame[14]; total=struct.unpack_from('<H',frame,16)[0]
                offset=88 if frame[15]&1 else 32
                if frame[7]!=3 or axis!=0 or not 1<=count<=4 or first+count>total or n!=offset+count*52+1:
                    raise RuntimeError('Invalid D5 reply layout')
                self.chunks[(ident,first)]=frame
        return data

def relay_frame(op):
    assert op in (0x64,0x65)
    b=bytearray(32); b[:2]=b'\xa5\xa5'; b[2]=b[20]=op; b[-1]=sum(b[:-1])%256
    return bytes(b)

class Download(Run):
    def send(self,b,label):
        if len(b)==32:
            assert b[11:20]==bytes(9)
            assert b[2] in (0,0x69,0x64,0x65)
            assert b[20:29] in (bytes(9),bytes([0x64])+bytes(8),bytes([0x65])+bytes(8))
        else:
            assert b[2] in (0xd4,0xd5)
            if b[2]==0xd5: assert b[7]==2
        self.port.write(b)
        self.tx.append(dict(host_s=time.monotonic()-self.start,label=label,hex=b.hex(' ')))
        print('TX',label,flush=True) if len(b)==32 else None

def main():
    folder=Path(__file__).resolve().parent
    tag=sys.argv[1]; assert tag in ('positive_stop','negative_stop','P040_steady','zero_noise','P048_I044_steady','P048_I096_steady','P064_I066_steady','frozen_I_diagnostic','P100_I066_steady','P040_I120_negative_steady','P040_I180_negative_steady','P040_I260_negative_steady','P040_I260_repeat_negative_steady','P040_I400_negative_steady','P040_I600_negative_steady','P040_I900_negative_steady','P040_I1080_negative_steady','P040_I1800_negative_steady','P040_I1980_repeat_negative_steady','P040_I2160_repeat_negative_steady','P040_I2520_fullstroke_negative_steady','I2520_rate_positive_zero_hold45','I2520_rate_negative_zero_hold45','friction_id_rate002_positive_zero45','friction_id_rate002_negative_zero45','iarea_rate002_positive_zero45','iarea_rate002_negative_zero45','iarea_P040_I2520_negative_steady','bandrelease_zero_quiet')
    if any((folder/(tag+s)).exists() for s in ('_download.rx.bin','_download.json','_1khz.csv')):
        raise RuntimeError('Refusing to overwrite a frozen export')
    r=Download(folder,tag+'_download'); result={}; disabled=False; initial=None; records=[]
    try:
        r.port=CaptureTap(); r.pump(1.4); r.require()
        p=r.p[0]; d=r.d[0]
        if p['capture_state']!=3 or p['capture_axis']!=0 or p['lpf']!=.5 or d['busy']:
            raise RuntimeError('Frozen CH0 capture with original IIR feedback required')
        if abs(d['velocity'])>.1 or abs(d['command'])>.01 or abs(r.basic['mean_velocity0'])>.01:
            raise RuntimeError('CH0 is not quiet enough for relay transition')
        if not (d['enabled'] and r.basic['status2']&32): raise RuntimeError('Expected both enabled before export')
        initial=dict(target=d['target'],capture_id=p['capture_id'],count=p['capture_count'],parameters=p)
        if not 1<=initial['count']<=2048: raise RuntimeError('Invalid capture count')
        result['initial']=initial
        disabled=True; r.send(relay_frame(0x65),'Authorized: disable both axes for frozen export')
        r.pump(.7)
        if r.d[0]['enabled'] or r.d[2]['enabled'] or r.basic['status0']&32 or r.basic['status2']&32:
            raise RuntimeError('Both disabled feedback required')
        ident=initial['capture_id']; first=0
        while first<initial['count']:
            key=(ident,first)
            for attempt in range(3):
                r.send(capture_command(2,ident,first),'Read frozen capture chunk')
                deadline=time.monotonic()+.8
                while key not in r.port.chunks and time.monotonic()<deadline: r.pump(.005)
                if key in r.port.chunks: break
            if key not in r.port.chunks: raise RuntimeError('Capture timeout at '+str(first))
            if r.d[0]['enabled'] or r.d[2]['enabled']: raise RuntimeError('Enable changed during download')
            frame=r.port.chunks[key]; count=frame[14]; offset=88 if frame[15]&1 else 32
            if struct.unpack_from('<H',frame,16)[0]!=initial['count']: raise RuntimeError('Capture total changed')
            oldest=struct.unpack_from('<I',frame,28)[0]
            if first==0:
                result['capture_parameters']=list(struct.unpack_from('<14f',frame,32)); result['oldest_tick']=oldest
            for j in range(count):
                b=offset+j*52; tick,raw,seq,flags=struct.unpack_from('<IIHH',frame,b)
                values=struct.unpack_from('<10f',frame,b+12)
                if tick!=(oldest+first+j)&0xffffffff or raw>=33554432 or not all(map(math.isfinite,values)):
                    raise RuntimeError('Invalid record')
                records.append(dict(index=first+j,tick=tick,raw=raw,angle=raw*360/33554432,seq=seq,flags=flags,
                    **dict(zip(['command','raw_velocity','velocity','p','i_candidate','d','unclamped','output','command_acc','target_speed'],values))))
            first+=count
            if first%256==0: print('DOWNLOADED',first,flush=True)
        result['status']='downloaded';result['record_count']=len(records)
    except Exception as e:
        result.update(status='failed',error=repr(e))
    finally:
        if disabled and initial and r.port is not None:
            try:
                r.send(relay_frame(0x64),'Restore both authorized enables; no CH2 motion command'); r.pump(.8)
                if not (r.d[0]['enabled'] and r.d[2]['enabled']): raise RuntimeError('Enable restore not confirmed')
                r.send(control(0x69,0,10),'Restore CH0 zero-rate only; no position move');r.pump(2)
                result['restored']=r.d[0]['enabled'] and r.d[2]['enabled'] and abs(r.d[0]['command'])<.0001
            except Exception as e: result['restore_error']=repr(e)
        result.update(last_debug=r.d,last_parameters=r.p,tx=r.tx)
        if r.port is not None:r.port.close()
        r.raw.close()
        if records:
            with (folder/(tag+'_1khz.csv')).open('w',newline='',encoding='utf-8') as f:
                w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
        (folder/(tag+'_download.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')
        print('RESULT',json.dumps({k:v for k,v in result.items() if k not in ['last_debug','last_parameters','tx','initial']}),flush=True)
    return result.get('status')=='downloaded' and result.get('restored')

if __name__=='__main__':sys.exit(0 if main() else 1)
