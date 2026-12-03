import ctypes as C
from ctypes import wintypes as W
import argparse,json,struct,time,sys,math,copy
from pathlib import Path
from decode_position_capture import decode,wrap
k=C.WinDLL('kernel32',use_last_error=True)
k.CreateFileW.argtypes=[W.LPCWSTR,W.DWORD,W.DWORD,C.c_void_p,W.DWORD,W.DWORD,W.HANDLE];k.CreateFileW.restype=W.HANDLE
k.CloseHandle.argtypes=[W.HANDLE];k.CloseHandle.restype=W.BOOL
class DCB(C.Structure):
 _fields_=[('length',W.DWORD),('baud',W.DWORD),('flags',W.DWORD),('reserved',W.WORD),('xonlim',W.WORD),('xofflim',W.WORD),('bytesize',C.c_ubyte),('parity',C.c_ubyte),('stopbits',C.c_ubyte),('xon',C.c_char),('xoff',C.c_char),('error',C.c_char),('eof',C.c_char),('evt',C.c_char),('reserved1',W.WORD)]
class Timeouts(C.Structure): _fields_=[(n,W.DWORD) for n in ['interval','read_mult','read_const','write_mult','write_const']]
for n,t in [('GetCommState',DCB),('SetCommState',DCB),('SetCommTimeouts',Timeouts)]:getattr(k,n).argtypes=[W.HANDLE,C.POINTER(t)];getattr(k,n).restype=W.BOOL
for n in ['ReadFile','WriteFile']:
 getattr(k,n).argtypes=[W.HANDLE,C.c_void_p,W.DWORD,C.POINTER(W.DWORD),C.c_void_p];getattr(k,n).restype=W.BOOL
class Port:
 def __init__(self):
  self.h=k.CreateFileW('\\\\.\\COM4',0xc0000000,0,None,3,0,None)
  if self.h==W.HANDLE(-1).value:raise C.WinError(C.get_last_error())
  try:
   d=DCB();d.length=C.sizeof(d)
   if not k.GetCommState(self.h,C.byref(d)):raise C.WinError(C.get_last_error())
   d.baud=115200;d.flags=0x81;d.bytesize=8;d.parity=0;d.stopbits=0
   if not k.SetCommState(self.h,C.byref(d)):raise C.WinError(C.get_last_error())
   t=Timeouts(0xffffffff,0,0,0,500)
   if not k.SetCommTimeouts(self.h,C.byref(t)):raise C.WinError(C.get_last_error())
  except: k.CloseHandle(self.h);raise
 def read(self):
  b=C.create_string_buffer(8192);n=W.DWORD()
  if not k.ReadFile(self.h,b,len(b),C.byref(n),None):raise C.WinError(C.get_last_error())
  return b.raw[:n.value]
 def write(self,b):
  n=W.DWORD();buf=C.create_string_buffer(b)
  if not k.WriteFile(self.h,buf,len(b),C.byref(n),None) or n.value!=len(b):raise RuntimeError('serial write incomplete')
 def close(self):k.CloseHandle(self.h)
def control(op,p1=0,p2=0,axis=0):
 assert axis==0 or (axis==2 and op==0x64 and p1==p2==0)
 b=bytearray(32);b[:2]=b'\xa5\xa5';offset=2+9*axis;b[offset]=op;struct.pack_into('>ii',b,offset+1,round(p1*1e5),round(p2*1e5));b[-1]=sum(b[:-1])%256;return bytes(b)
def fine_pid(loop,values):
 b=bytearray(24);b[:8]=bytes([0xa5,0xa5,0xd3,1,24,0,1,loop]);struct.pack_into('<3f',b,8,*values);b[-1]=sum(b[2:-1])%256;return bytes(b)
def query():
 b=bytearray(12);b[:8]=bytes([0xa5,0xa5,0xd4,1,12,0,1,0]);b[-1]=sum(b[2:-1])%256;return bytes(b)
def position_jerk(value):
 assert 2<=value<=10
 b=bytearray(24);b[:8]=bytes([0xa5,0xa5,0xd1,1,24,0,1,4]);struct.pack_into('<f',b,8,value);b[-1]=sum(b[2:-1])%256;return bytes(b)

def capture_command(op,ident=0,index=0):
 b=bytearray(20);b[:8]=bytes([0xa5,0xa5,0xd5,1,20,0,1,op]);struct.pack_into('<IH',b,8,ident,index);b[-1]=sum(b[2:-1])%256;return bytes(b)
class Run:
 def __init__(self,folder,tag):
  self.path=folder/(tag+'.rx.bin');self.raw=self.path.open('wb');self.buf=b'';self.start=time.monotonic();self.port=None;self.d={};self.p={};self.basic=None;self.basic_time=0;self.dt={};self.pt={};self.tx=[];self.count=0;self.armed=False;self.finished=False;self.initial=None;self.displacement_bound=1.5;self.motion_delta=None;self.motion_time=None;self.progress_time=0
 def pump(self,seconds,guard=False):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   b=self.port.read()
   if b:
    self.raw.write(b);self.buf+=b;ds,bs,ps,stat=decode(self.buf);self.buf=self.buf[-stat['remaining']:] if stat['remaining'] else b''
    now=time.monotonic()
    for d in ds:
     self.d[d['axis']]=d;self.dt[d['axis']]=now;self.count+=1
     if d['axis']==0:
      if not hasattr(self,'recent_positions'):self.recent_positions=[]
      self.recent_positions.append(d['angle']);self.recent_positions=self.recent_positions[-20:]
    for p in ps:self.p[p['axis']]=p;self.pt[p['axis']]=now
    if bs:self.basic=bs[-1];self.basic_time=now
   else:time.sleep(.003)
   if guard:
    self.guard()
    # Optional diagnostic capture only: no export, no relay or motion change.
    if getattr(self,'capture_stall',False) and self.motion_time and 0 in self.d:
     d=self.d[0];p=self.p.get(0,{})
     ready=True
     if getattr(self,'capture_opposing',False):
      hist=getattr(self,'recent_positions',[]);est_i=d['output']-p.get('velocity_kp',.4)*(d['command']-d['velocity'])
      ready=len(hist)>=12 and abs(sum(hist[-4:])/4-sum(hist[:4])/4)<.00008 and d['error']*est_i<0 and abs(d['velocity'])<.05
     if ready and not getattr(self,'capture_started',False) and time.monotonic()-self.motion_time>getattr(self,'capture_after',3) and not d['busy'] and getattr(self,'capture_error_arcsec',1)/3600<abs(d['error'])<.01:
      self.capture_previous_id=p.get('capture_id',0);self.send(capture_command(0),'CH0 diagnostic rolling 1kHz capture arm');self.capture_started=True;self.capture_freeze_time=time.monotonic()+2.5
     elif getattr(self,'capture_started',False) and not getattr(self,'capture_frozen',False) and time.monotonic()>self.capture_freeze_time and p.get('capture_id',0)!=self.capture_previous_id:
      self.send(capture_command(1,p['capture_id']),'CH0 diagnostic capture freeze; enables unchanged');self.capture_frozen=True
    if time.monotonic()-self.progress_time>=15 and 0 in self.d:
     self.progress_time=time.monotonic();d=self.d[0];print('PROGRESS',json.dumps({key:d[key] for key in ['tick','angle','target','error','velocity','command','output','zone','busy','in_position']}),flush=True)
 def send(self,b,label):
  # Every actuator/parameter request is scoped to CH0; no Flash save command.
  if len(b)==32:
   assert b[11:20]==bytes(9)
   assert b[20:29]==bytes(9) or b[20:29]==bytes([0x64])+bytes(8)
  self.port.write(b);item=dict(host_s=time.monotonic()-self.start,label=label,hex=b.hex(' '),last_ch0_tick=self.d.get(0,{}).get('tick'));self.tx.append(item);print('TX',json.dumps(item),flush=True)
 def require(self):
  now=time.monotonic()
  if 0 not in self.d or 0 not in self.p or not self.basic or now-self.dt[0]>.25 or now-self.pt[0]>2 or now-self.basic_time>.25:raise RuntimeError('preflight feedback missing or stale')
  d=self.d[0];p=self.p[0]
  if d['watchdog'] or d['encoder_errors'] or self.basic['status0']&128 or d['busy'] or p['capture_state'] in (1,2):raise RuntimeError('preflight busy/fault/capture active')
 def guard(self):
  if not self.armed:return
  now=time.monotonic()
  if now-self.dt.get(0,0)>.4 or now-self.basic_time>.4:raise RuntimeError('GUARD feedback stale')
  d=self.d[0]
  if self.basic['status0']&128 or d['watchdog'] or d['encoder_errors']:raise RuntimeError('GUARD axis fault')
  if abs(d['velocity'])>2.5 or abs(d['output'])>1.0:raise RuntimeError('GUARD speed or DA command exceeded test bound')
  if abs(wrap(d['angle']-self.initial['angle0']))>self.displacement_bound:raise RuntimeError('GUARD CH0 displacement exceeded test bound')
  if self.path.with_name('STOP_REQUESTED').exists():raise RuntimeError('GUARD operator stop requested')
  if self.motion_delta is not None:
   progress=wrap(d['angle']-self.initial['angle0']);direction=1 if self.motion_delta>=0 else -1
   if direction*progress<-.5:raise RuntimeError('GUARD wrong-direction displacement')
   if self.motion_time and time.monotonic()-self.motion_time>4 and abs(self.motion_delta)>.02 and abs(progress)<.002:raise RuntimeError('GUARD commanded move but no encoder displacement')
  if not getattr(self,'ignore_ch2_position',False) and abs(wrap(self.basic['angle2']-self.initial['angle2']))>.05:raise RuntimeError('GUARD unintended CH2 displacement')
  if bool(self.basic['status2']&32)!=self.initial['enabled2']:raise RuntimeError('GUARD CH2 enable changed externally')
 def execute(self,action,target,vmax,duration,kp,kd,jerk=None,velocity_ki=.44):
  result={};self.port=Port()
  try:
   self.pump(1.2);self.require()
   self.initial={'angle0':self.d[0]['angle'],'angle2':self.basic['angle2'],'enabled2':bool(self.basic['status2']&32)}
   result['preflight']=copy.deepcopy({'debug':self.d,'parameters':self.p,'basic':self.basic})
   if action=='tune_velocity':
    if not self.d[0]['enabled'] or not .44<=velocity_ki<=.66:raise RuntimeError('velocity I tuning requires enabled CH0, I .44.. .66')
    if abs(self.p[0]['position_kp']-kp)>1e-5 or abs(self.p[0]['position_kd']-kd)>1e-5:raise RuntimeError('unexpected position PID')
    self.armed=True;self.send(fine_pid(2,(.4,velocity_ki,0)),'CH0 velocity I RAM only; P=.4 D=0');self.pump(.1,True);self.send(query(),'CH0 velocity PID readback');self.pump(duration,True);self.require()
    for key,wanted in [('velocity_kp',.4),('velocity_ki',velocity_ki),('velocity_kd',0)]:
     if abs(self.p[0][key]-wanted)>1e-5:raise RuntimeError('velocity PID readback mismatch')
   elif action=='configure':
    if self.d[0]['enabled'] or self.basic['status0']&32:raise RuntimeError('configure expected CH0 disabled')
    self.send(fine_pid(1,(kp,0,kd)),'CH0 position PID RAM restore');self.pump(.05);self.send(query(),'CH0 actual parameter query');self.pump(2)
    self.require();p=self.p[0]
    if abs(p['position_kp']-kp)>1e-5 or abs(p['position_kd']-kd)>1e-5:raise RuntimeError('PID readback mismatch')
   elif action=='tune_jerk':
    if jerk is None or not 2<=jerk<=10 or not self.d[0]['enabled']:raise RuntimeError('jerk trial expects CH0 enabled, jerk2..10')
    p=self.p[0]
    for name,wanted in [('velocity_kp',.4),('velocity_ki',velocity_ki),('velocity_kd',0),('position_kp',kp),('position_kd',kd)]:
     if abs(p[name]-wanted)>1e-5:raise RuntimeError('unexpected PID '+name)
    self.armed=True;self.send(position_jerk(jerk),'CH0 position jerk RAM only');self.pump(.1,True);self.send(query(),'CH0 jerk readback');self.pump(2,True);self.require()
    if abs(self.p[0]['position_jerk']-jerk)>1e-5:raise RuntimeError('jerk readback mismatch')
   elif action=='tune_position':
    if not self.d[0]['enabled'] or abs(self.p[0]['velocity_kd'])>1.e-8:raise RuntimeError('tuning requires CH0 enabled with velocity D=0')
    if not .1<=kp<=10 or not 0<=kd<=15:raise RuntimeError('position tuning outside this trial range')
    self.armed=True
    self.send(fine_pid(1,(kp,0,kd)),'CH0 position PID RAM only; velocity D unchanged=0');self.pump(.1,True);self.send(query(),'CH0 PID readback');self.pump(duration,True);self.require()
    if abs(self.p[0]['position_kp']-kp)>1.e-5 or abs(self.p[0]['position_kd']-kd)>1.e-5:raise RuntimeError('position PID readback mismatch')
   elif action=='enable_pair':
    # Explicit user authorization: restore both enables, CH2 never moves by command.
    if not self.d.get(2,{}).get('enabled'):
     self.send(control(0x64,axis=2),'User-authorized CH2 enable only, no CH2 motion');self.pump(.3)
     if not self.d.get(2,{}).get('enabled') or not self.basic['status2']&32:raise RuntimeError('CH2 enable not confirmed')
    self.initial['enabled2']=True;self.armed=True
    if not self.d[0]['enabled']:
     self.send(control(0x64),'CH0 enable only');self.pump(.3,True)
     if not self.d[0]['enabled'] or not self.basic['status0']&32:raise RuntimeError('CH0 enable not confirmed')
    self.pump(1,True)
   elif action in ('trial','scan_point'):
    allowed_distance=170 if action=='scan_point' else .6
    if target is None or not 0<=target<360 or abs(wrap(target-self.initial['angle0']))>allowed_distance or not 0<vmax<=1:raise RuntimeError('trial target/speed outside bounded plan')
    self.motion_delta=wrap(target-self.initial['angle0']);self.displacement_bound=abs(self.motion_delta)+1.5
    p=self.p[0]
    for name,wanted in [('velocity_kp',.4),('velocity_ki',velocity_ki),('velocity_kd',0),('position_kp',kp),('position_kd',kd)]:
     if abs(p[name]-wanted)>1e-5:raise RuntimeError('unexpected PID '+name)
    self.armed=True
    if not self.d[0]['enabled']:
     self.send(control(0x64),'CH0 enable only');self.pump(.4,True);self.require()
     if not self.d[0]['enabled'] or not self.basic['status0']&32:raise RuntimeError('CH0 enable not confirmed')
    self.send(control(0x61,target,vmax),'CH0 absolute position target');self.motion_time=time.monotonic()
    if action=='scan_point':duration=abs(self.motion_delta)/vmax+max(32.,duration)
    self.pump(duration,True);self.require()
    if abs(wrap(self.d[0]['target']-target))>1e-5:raise RuntimeError('position target not confirmed')
   elif action=='guarded_monitor':
    if not self.d[0]['enabled']:raise RuntimeError('guarded hold monitor expected CH0 enabled')
    self.armed=True;self.pump(duration,True)
   else:self.pump(duration)
   self.finished=True;result['status']='completed';result['last_debug']=self.d;result['last_parameters']=self.p;result['last_basic']=self.basic;result['debug_frames']=self.count
  except Exception as ex:
   result['status']='failed';result['error']=str(ex)
   if self.armed:
    try:self.send(control(0x62),'GUARD CH0 stop only');self.pump(.3)
    except Exception as stop_error:result['stop_error']=str(stop_error)
  finally:
   if self.port:self.port.close()
   self.raw.close();result['tx']=self.tx;self.path.with_suffix('.outcome.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
  print('RESULT',json.dumps({key:result[key] for key in ['status','error','stop_error','last_debug','last_parameters','last_basic'] if key in result}),flush=True)
  return result['status']=='completed'
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--action',choices=['tune_velocity','configure','trial','monitor','guarded_monitor','enable_pair','tune_position','tune_jerk','scan_point'],required=True);ap.add_argument('--target',type=float);ap.add_argument('--vmax',type=float,default=1);ap.add_argument('--duration',type=float,default=30);ap.add_argument('--folder',required=True);ap.add_argument('--tag',required=True);ap.add_argument('--kp',type=float,default=2);ap.add_argument('--kd',type=float,default=12);ap.add_argument('--jerk',type=float);ap.add_argument('--capture-stall',action='store_true');ap.add_argument('--capture-after',type=float,default=3);ap.add_argument('--capture-opposing',action='store_true');ap.add_argument('--capture-error-arcsec',type=float,default=1);ap.add_argument('--velocity-ki',type=float,default=.44);args=ap.parse_args()
 assert C.sizeof(DCB)==28
 assert control(0x64).hex()=='a5a564'+'00'*28+'ae'
 assert len(query())==12
 folder=Path(args.folder);folder.mkdir(parents=True,exist_ok=True)
 run=Run(folder,args.tag)
 run.capture_stall=args.capture_stall;run.capture_after=args.capture_after;run.capture_opposing=args.capture_opposing;run.capture_error_arcsec=args.capture_error_arcsec
 if not run.execute(args.action,args.target,args.vmax,args.duration,args.kp,args.kd,args.jerk,args.velocity_ki):sys.exit(1)
if __name__=='__main__':main()
