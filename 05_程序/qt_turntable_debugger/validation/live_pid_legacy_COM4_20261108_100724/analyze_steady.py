from pathlib import Path
import csv,json,math,cmath,sys,statistics

def fft(a):
 a=[complex(x) for x in a];n=len(a);j=0
 for i in range(1,n):
  bit=n>>1
  while j&bit:j^=bit;bit>>=1
  j^=bit
  if i<j:a[i],a[j]=a[j],a[i]
 size=2
 while size<=n:
  wm=cmath.exp(-2j*math.pi/size)
  for start in range(0,n,size):
   w=1
   for k in range(size//2):
    u=a[start+k];v=w*a[start+k+size//2];a[start+k]=u+v;a[start+k+size//2]=u-v;w*=wm
  size*=2
 return a

def stats(x):return dict(n=len(x),mean=statistics.mean(x),rms=math.sqrt(statistics.mean(v*v for v in x)),minimum=min(x),maximum=max(x))
f=Path(__file__).resolve().parent;tag=sys.argv[1];target=float(sys.argv[2])
r=[{k:float(v) for k,v in row.items()} for row in csv.DictReader((f/(tag+'_1khz.csv')).open())]
result=dict(n=len(r),command_min=min(x['command'] for x in r),command_max=max(x['command'] for x in r),real_time_error=stats([x['velocity']-target for x in r]),raw_diff_error=stats([x['raw_velocity']-target for x in r]),encoder_window_errors={})
for ms in [10,20,100,1000]:
 e=[(r[i]['angle']-r[i-ms]['angle'])/(ms*.001)-target for i in range(ms,len(r))]
 result['encoder_window_errors'][str(ms)]=stats(e)
x=[v['velocity']-statistics.mean(z['velocity'] for z in r) for v in r];s=fft(x);power=[abs(z)**2 for z in s[:len(s)//2]];total=sum(power[1:]);order=sorted(range(2,len(power)),key=lambda i:power[i],reverse=True)[:8]
result['spectrum']=dict(bin_hz=1000/len(r),peaks=[dict(hz=i*1000/len(r),amplitude=2*abs(s[i])/len(r)) for i in order],fraction_power_above_50Hz=sum(power[i] for i in range(1,len(power)) if i*1000/len(r)>50)/total)
(f/(tag+'_analysis.json')).write_text(json.dumps(result,indent=2),encoding='utf-8');print(json.dumps(result))
