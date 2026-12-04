#!/usr/bin/env python3
"""Four-wheel suspended calibration with finite commands and automatic stops."""
import sys,time,json,statistics,math
from pathlib import Path
sys.path.insert(0,str(Path.home()/'.cache/c30d-tools/serial-loader-1.0.0'))
import serial
ROOT=Path(__file__).resolve().parent
class Bench:
 def __init__(self):
  self.port=serial.Serial(port=None,baudrate=115200,timeout=.005,exclusive=True)
  self.port.dtr=True;self.port.rts=False;self.port.port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF0013807-if00';self.port.open()
  self.buf=bytearray();self.latest={};self.hw={};self.gains={};self.records=[];self.phase='idle';self.command_value=0;self.mask=0
  self.log=(ROOT/'samples.jsonl').open('a');self.commands=(ROOT/'commands.jsonl').open('a')
 def send(self,cmd):
  self.commands.write(json.dumps({'t':time.monotonic(),'phase':self.phase,'cmd':cmd})+'\n');self.commands.flush()
  self.port.write((cmd+'\n').encode());self.port.flush()
 def read(self,seconds):
  end=time.monotonic()+seconds;rows=[]
  while time.monotonic()<end:
   data=self.port.read(4096)
   if not data:continue
   self.buf.extend(data)
   while b'\n' in self.buf:
    line,_,rest=self.buf.partition(b'\n');self.buf[:]=rest
    text=line.decode('ascii',errors='replace').strip()
    if not text.startswith(('R3OFF,','R3HW,','R3PI,')):continue
    try:r={k:int(v) for k,v in (v.split('=',1) for v in text.split(',')[1:])}
    except ValueError:continue
    kind=text.split(',')[0];obj={'t':time.monotonic(),'phase':self.phase,'kind':kind,**r}
    self.records.append(obj);rows.append(obj);self.log.write(json.dumps(obj)+'\n');self.log.flush()
    (self.latest if kind=='R3OFF' else self.hw if kind=='R3HW' else self.gains).update(r)
    if kind=='R3OFF' and self.command_value:
     for i,c in enumerate('ABCD'):
      if self.mask&(1<<i) and (abs(r['V'+c])>650 or ((r['T'+c]!=0 or r['P'+c]!=0) and r['V'+c]*self.command_value< -50*abs(self.command_value))):
       raise RuntimeError(f'Unexpected wheel feedback: {r}')
  return rows
 def ready(self):
  end=time.monotonic()+25
  while time.monotonic()<end:
   self.read(.1)
   if self.hw and self.gains and self.latest.get('MS',0)>12000:break
  if not self.hw or not self.gains:raise RuntimeError('Calibration firmware not detected')
  if self.hw['V']<10000 or self.latest.get('EN')!=1:raise RuntimeError(f'Power/enable not ready: {self.hw}')
  print('READY',json.dumps(self.hw),flush=True)
 def stop(self):
  self.send('!STOP');self.command_value=0;self.mask=0;self.read(.25)
  end=time.monotonic()+2
  while max(abs(self.latest.get('V'+c,0)) for c in 'ABCD')>2 and time.monotonic()<end:self.read(.1)
  if max(abs(self.latest.get('V'+c,0)) for c in 'ABCD')>2:raise RuntimeError('Wheels did not settle after zero output')
 def gains_set(self,pairs):
  self.stop()
  for i,(kp,ki) in enumerate(pairs):self.send(f'!G,{i},{kp},{ki}');self.read(.05)
  self.read(.25)
  for i,c in enumerate('ABCD'):
   assert self.gains.get('KP'+c)==pairs[i][0] and self.gains.get('KI'+c)==pairs[i][1],self.gains
 def ff_set(self,params):
  self.stop()
  for i,p in enumerate(params):self.send('!F,'+','.join(map(str,[i]+p)));self.read(.06)
 def run(self,mode,mask,value,duration,label,stop=True):
  if stop:self.stop()
  self.phase=label;self.mask=mask;self.command_value=value
  begin=time.monotonic();last=0;rows=[]
  while time.monotonic()-begin<duration:
   now=time.monotonic()
   if now-last>=.07:self.send(f'!{mode},{mask},{value}');last=now
   rows.extend(self.read(.015))
  if stop:self.stop()
  return [r for r in rows if r['kind']=='R3OFF']
 def close(self):
  try:self.stop()
  finally:self.port.close();self.log.close();self.commands.close()

def tail_stats(rows,keys=('VA','VB','VC','VD','PA','PB','PC','PD'),fraction=.5):
 if not rows:raise RuntimeError('No measurements')
 a=rows[0]['t']+(rows[-1]['t']-rows[0]['t'])*fraction
 rs=[r for r in rows if r['t']>=a]
 return {k:round(statistics.mean(r[k] for r in rs),3) for k in keys}

def save(name,obj):
 (ROOT/name).write_text(json.dumps(obj,indent=2)+'\n')

b=Bench();dead=[];curves=[];fits=[];candidates=[];validation=[]
try:
 b.ready();b.stop()
 if '--resume' in sys.argv:
  if (ROOT/'deadzones.json').exists():dead=json.loads((ROOT/'deadzones.json').read_text())
  if (ROOT/'curves.json').exists():curves=json.loads((ROOT/'curves.json').read_text())
 # Determine independent forward/reverse startup PWM, from rest each time.
 for i,c in enumerate('' if len(dead)==4 else 'ABCD'):
  item={'wheel':c}
  for sign,name in [(1,'forward'),(-1,'reverse')]:
   trials=[];start=None
   for pwm in range(200,1801,100):
    rs=b.run('P',1<<i,sign*pwm,.65,f'start-{c}-{name}-{pwm}')
    st=tail_stats(rs,('V'+c,));mean=abs(st['V'+c]);trials.append({'pwm':pwm,'speed':mean})
    if mean>=3:start=pwm;break
   if start is None:raise RuntimeError(f'No safe startup threshold on {c} {name}')
   # Refine lower half interval and confirm repeatability with three starts.
   refined=start
   for pwm in [start-50,start]:
    passed=[]
    for repeat in range(3):
     rs=b.run('P',1<<i,sign*pwm,.65,f'repeat-{c}-{name}-{pwm}-{repeat}')
     passed.append(abs(tail_stats(rs,('V'+c,))['V'+c])>=3)
    if all(passed):refined=pwm;break
   levels=list(range(refined+250,49,-50))[:20]
   b.stop();down=[]
   for pwm in levels:
    rs=b.run('P',1<<i,sign*pwm,.25,f'hold-{c}-{name}-{pwm}',stop=False)
    speed=abs(tail_stats(rs,('V'+c,))['V'+c]);down.append({'pwm':pwm,'speed':speed})
    if speed<2 and len(down)>1:break
   b.stop()
   moving=[x['pwm'] for x in down if x['speed']>=2]
   sustain=min(moving) if moving else refined
   item[name]={'start_pwm':refined,'sustain_pwm':sustain,'trials':trials,'descending':down}
   print('DEADZONE',c,name,'start',refined,'sustain',sustain,flush=True)
  dead.append(item);save('deadzones.json',dead)
 # Measure PWM required at actual wheel speeds using existing 700/700 PI.
 b.gains_set([(700,700)]*4);b.ff_set([[0,0,0,0,0,0]]*4)
 for sign,name in [(1,'forward'),(-1,'reverse')]:
  for speed in [50,150,300,450]:
   if any(x['direction']==name and x['speed']==sign*speed for x in curves):continue
   rs=b.run('V',15,sign*speed,3.0,f'curve-{name}-{speed}')
   st=tail_stats(rs);curves.append({'direction':name,'speed':sign*speed,'mean':st})
   print('CURVE',name,speed,json.dumps(st),flush=True);save('curves.json',curves)
 ff=[]
 for i,c in enumerate('ABCD'):
  param=[];direction_fits={}
  for name in ['forward','reverse']:
   pts=[(abs(x['mean']['V'+c])/1000,abs(x['mean']['P'+c])) for x in curves if x['direction']==name]
   xm=statistics.mean(x for x,y in pts);ym=statistics.mean(y for x,y in pts)
   slope=sum((x-xm)*(y-ym) for x,y in pts)/sum((x-xm)**2 for x,y in pts)
   offset=max(0,ym-slope*xm)
   direction_fits[name]={'offset':round(offset),'slope':round(slope),'start_pwm':dead[i][name]['start_pwm']+50}
  a=direction_fits['forward'];z=direction_fits['reverse']
  param=[a['offset'],a['slope'],z['offset'],z['slope'],a['start_pwm'],z['start_pwm']]
  assert all(0<=v<=2000 for v in [param[0],param[2]]) and all(0<v<=30000 for v in [param[1],param[3]])
  ff.append(param);fits.append({'wheel':c,**direction_fits})
 save('feedforward.json',fits);print('FEEDFORWARD',json.dumps(fits),flush=True)
 b.ff_set(ff)
 # Compare candidate gains on the same four-step ramp, all wheels measured independently.
 for kp,ki in [(700,700),(700,300),(1200,400),(1800,500),(2500,700),(1000,1000)]:
  b.gains_set([(kp,ki)]*4);profile=[];b.stop()
  for speed,duration in [(50,1.0),(300,1.4),(100,1.2),(450,1.3)]:
   profile.extend(b.run('V',15,speed,duration,f'pi-{kp}-{ki}-{speed}',stop=False))
  b.stop();metrics={}
  for c in 'ABCD':
   active=[r for r in profile if abs(r['T'+c])>0]
   errs=[r['V'+c]-r['T'+c] for r in active]
   # Penalize tracking error and overshoot equally in mm/s; avoid saturated controllers.
   metrics[c]={'mae':round(statistics.mean(abs(x) for x in errs),3),'rms':round(math.sqrt(statistics.mean(x*x for x in errs)),3),'peak_overshoot':max(errs),'peak_abs_error':max(abs(x) for x in errs),'score':round(statistics.mean(abs(x) for x in errs)+.1*max(0,max(errs)),3)}
  candidates.append({'kp':kp,'ki':ki,'metrics':metrics});save('pi-candidates.json',candidates)
  print('PI',kp,ki,json.dumps(metrics),flush=True)
 selected=[]
 for c in 'ABCD':
  best=min(candidates,key=lambda x:x['metrics'][c]['score']);selected.append((best['kp'],best['ki']))
 print('SELECTED',selected,flush=True);save('selected.json',{'gains':selected,'ff':ff})
 b.gains_set(selected)
 for sign,name in [(1,'forward'),(-1,'reverse')]:
  for speed in [30,100,250,500]:
   rs=b.run('V',15,sign*speed,3.0,f'validate-{name}-{speed}');st=tail_stats(rs)
   entry={'direction':name,'speed':sign*speed,'mean':st}
   validation.append(entry);save('validation.json',validation);print('VALIDATE',json.dumps(entry),flush=True)
 # Zero / lease / idle checks after tuning.
 b.stop();b.run('V',15,100,.1,'timeout-start',stop=False);b.command_value=0;b.read(.65)
 assert b.hw.get('B')==0 and all(b.latest.get('P'+c)==0 for c in 'ABCD')
 print('PASS: calibrated and timeout stop verified',flush=True)
finally:b.close()
