"""Authorized frozen CH0 download, then restore both enables and CH0 position."""
from pathlib import Path
import csv
import json
import math
import struct
import sys
import time

from export_rate_capture import CaptureTap, Download, relay_frame, control, capture_command


class PositionDownload(Download):
    def send(self, data, label):
        if len(data)==32 and data[2] in (0x61,0x62):
            assert data[11:29]==bytes(18)
            target, speed = struct.unpack_from('>ii',data,3)
            if data[2]==0x61:
                assert getattr(self,'restore_target',None) is not None
                assert target==round(self.restore_target*100000) and speed==100000
            else:
                assert target==speed==0
            self.port.write(data)
            self.tx.append(dict(host_s=time.monotonic()-self.start,label=label,hex=data.hex(' ')))
            print('TX',label,flush=True)
        else:
            super().send(data,label)


def main():
    folder = Path(__file__).resolve().parent
    tag = sys.argv[1]
    assert tag in ('position_I1080_100_to10_capture','holdfix_100_to10_capture',
                   'continuousI_100_to10_capture','continuousI_rebuilt_100_to10_capture',
                   'continuousI_rebuilt_10_to100_capture','speed005_I1800_100_to10_capture',
                   'speed005_I1980_100_to10_capture','speed005_I2160_100_to10_capture',
                   'speed005_I2160_10_to100_capture','speed005_I2520_10_to100_capture',
                   'speed005_I2520_100_to10_capture','holdon_I2520_10_to100_capture',
                   'holdon_I2520_100_to10_capture','warmhold_I2520_10_to100_capture',
                   'warmhold_I2520_100_to10_capture','ideadband_I2520_10_to100_capture',
                   'ideadband_I2520_100_to10_capture','iunwind_I2520_10_to100_capture',
                   'iunwind_I2520_100_to10_capture','iarea_I2520_10_to100_capture',
                   'iarea_I2520_100_to10_capture','bandrelease_I2520_10_to100_capture',
                   'bandrelease_I2520_100_to10_capture')
    if any((folder/(tag+s)).exists() for s in ('_download.rx.bin','_download.json','_1khz.csv')):
        raise RuntimeError('Refusing to overwrite an export')
    run = PositionDownload(folder,tag+'_download')
    result, records = {}, []
    disabled, initial = False, None
    try:
        run.port = CaptureTap()
        run.pump(1.4)
        run.require()
        p, d = run.p[0], run.d[0]
        if p['capture_state']!=3 or p['capture_axis']!=0 or p['lpf']!=.5 or d['busy']:
            raise RuntimeError('Frozen CH0 capture and completed reference required')
        if (run.basic['status0']&15)!=0 or d['target'] not in (10,100):
            raise RuntimeError('Expected CH0 position mode at a tested target')
        if abs(d['velocity'])>.1 or abs(d['command'])>.01 or abs(run.basic['mean_velocity0'])>.01:
            raise RuntimeError('CH0 must be quiet before relay transition')
        if not (d['enabled'] and run.d[2]['enabled'] and run.basic['status2']&32):
            raise RuntimeError('Expected both axes enabled')
        initial = dict(target=d['target'],capture_id=p['capture_id'],count=p['capture_count'],parameters=p)
        if not 1<=initial['count']<=2048:
            raise RuntimeError('Invalid record count')
        result['initial'] = initial
        disabled = True
        run.send(relay_frame(0x65),'Authorized export: temporarily disable both axes at zero speed')
        run.pump(.7)
        if run.d[0]['enabled'] or run.d[2]['enabled'] or (run.basic['status0']|run.basic['status2'])&32:
            raise RuntimeError('Both axes must confirm disabled')
        first, ident = 0, initial['capture_id']
        while first<initial['count']:
            key = (ident,first)
            for _ in range(3):
                run.send(capture_command(2,ident,first),'Read frozen CH0 capture')
                deadline = time.monotonic()+.8
                while key not in run.port.chunks and time.monotonic()<deadline:
                    run.pump(.005)
                if key in run.port.chunks:
                    break
            if key not in run.port.chunks:
                raise RuntimeError('Capture timeout at '+str(first))
            if run.d[0]['enabled'] or run.d[2]['enabled']:
                raise RuntimeError('Enable changed during export')
            frame = run.port.chunks[key]
            count, offset = frame[14], 88 if frame[15]&1 else 32
            if struct.unpack_from('<H',frame,16)[0]!=initial['count']:
                raise RuntimeError('Capture size changed')
            oldest = struct.unpack_from('<I',frame,28)[0]
            if first==0:
                if offset!=88:
                    raise RuntimeError('Capture parameter metadata required')
                result['capture_parameters'] = list(struct.unpack_from('<14f',frame,32))
                result['oldest_tick'] = oldest
            for j in range(count):
                at = offset+j*52
                tick, raw, seq, flags = struct.unpack_from('<IIHH',frame,at)
                values = struct.unpack_from('<10f',frame,at+12)
                if tick!=(oldest+first+j)&0xffffffff or raw>=33554432 or not all(map(math.isfinite,values)):
                    raise RuntimeError('Invalid capture record')
                records.append(dict(index=first+j,tick=tick,raw=raw,angle=raw*360/33554432,
                    seq=seq,flags=flags,**dict(zip(['command','raw_velocity','velocity','p','i_candidate',
                    'd','unclamped','output','command_acc','target_speed'],values))))
            first += count
            if first%256==0:
                print('DOWNLOADED',first,flush=True)
        result.update(status='downloaded',record_count=len(records))
    except Exception as error:
        result.update(status='failed',error=repr(error))
    finally:
        if disabled and initial and run.port is not None:
            try:
                run.send(relay_frame(0x64),'Restore both authorized enables; no CH2 motion command')
                run.pump(.8)
                run.require()
                if not (run.d[0]['enabled'] and run.d[2]['enabled']):
                    raise RuntimeError('Enable restoration not confirmed')
                remaining = (initial['target']-run.d[0]['angle']+180)%360-180
                # Keep the existing return bound. If releasing the drives has
                # displaced CH0 farther, restore enable at its current angle
                # rather than requesting a return outside that bound.
                run.restore_target = (initial['target'] if abs(remaining)<=.1
                                      else round(run.d[0]['angle'],5))
                result['restore_target']=run.restore_target
                result['original_position_target_restored']=abs(remaining)<=.1
                run.initial = dict(angle0=run.d[0]['angle'],angle2=run.basic['angle2'],enabled2=True)
                run.ignore_ch2_position = True
                run.displacement_bound = .15
                run.armed = True
                run.send(control(0x61,run.restore_target,1),
                         'Restore CH0 bounded position hold; no CH2 motion')
                run.pump(5,True)
                result['restored'] = bool(run.d[0]['enabled'] and run.d[2]['enabled'] and
                    (run.basic['status0']&15)==0 and abs(run.d[0]['target']-run.restore_target)<1e-5)
            except Exception as error:
                result['restore_error'] = repr(error)
                try:
                    run.send(control(0x62),'Restore guard: stop CH0 only')
                    run.pump(.3)
                except Exception as stop:
                    result['stop_error'] = repr(stop)
        result.update(last_debug=run.d,last_parameters=run.p,tx=run.tx)
        if run.port is not None:
            run.port.close()
        run.raw.close()
        if records:
            with (folder/(tag+'_1khz.csv')).open('w',newline='',encoding='utf-8') as stream:
                writer = csv.DictWriter(stream,fieldnames=list(records[0]))
                writer.writeheader()
                writer.writerows(records)
        (folder/(tag+'_download.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')
        print('RESULT',json.dumps({key:result.get(key) for key in
              ['status','record_count','restored','restore_target','original_position_target_restored',
               'error','restore_error','stop_error']}),flush=True)
    return result.get('status')=='downloaded' and result.get('restored')


if __name__=='__main__':
    sys.exit(0 if main() else 1)
