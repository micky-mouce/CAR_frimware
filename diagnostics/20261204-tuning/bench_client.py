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

