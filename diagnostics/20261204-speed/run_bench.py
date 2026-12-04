#!/usr/bin/env python3
"""Bounded forward-only wheel-speed tests; companion temporary bench firmware required."""
import sys,time,json,statistics
from pathlib import Path
sys.path.insert(0,str(Path.home()/'.cache/c30d-tools/serial-loader-1.0.0'))
import serial
outdir=Path(__file__).resolve().parent
s=serial.Serial(port=None,baudrate=115200,timeout=.01,exclusive=True)
s.dtr=True;s.rts=False;s.port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF0013807-if00';s.open()
log=(outdir/'samples.jsonl').open('w');raw=bytearray();latest={};hw={};results=[]
def write(cmd):s.write((cmd+'\n').encode());s.flush()
def receive(seconds=.05,phase='idle'):
 end=time.monotonic()+seconds;new=[]
 while time.monotonic()<end:
  b=s.read(4096)
  if not b:continue
  raw.extend(b)
  while b'\n' in raw:
   line,_,rest=raw.partition(b'\n');raw[:]=rest
   t=line.decode('ascii',errors='replace').strip()
   if not t.startswith(('R3OFF,','R3HW,')):continue
   try:r={k:int(v) for k,v in (p.split('=',1) for p in t.split(',')[1:])}
   except ValueError:continue
   kind=t.split(',')[0];obj={'host':time.monotonic(),'phase':phase,'kind':kind,**r}
   log.write(json.dumps(obj)+'\n');log.flush();new.append(obj)
   (latest if kind=='R3OFF' else hw).update(r)
 return new
try:
 end=time.monotonic()+20
 while time.monotonic()<end:
  receive(.1)
  if hw and latest.get('MS',0)>12000:break
 if not hw:raise RuntimeError('Companion bench telemetry missing; no test command sent')
 if latest.get('EN')!=1 or hw.get('V',0)<10000:raise RuntimeError(f'Enable/power not ready: {latest}, {hw}')
 print('Bench ready:',hw,flush=True)
 write('!STOP');receive(.6)
 for speed in [100,200,350,500]:
  phase=f'v{speed}';data=[];begin=time.monotonic();last_send=0
  while time.monotonic()-begin<4.5:
   now=time.monotonic()
   if now-last_send>=.08:write(f'!V,{speed}');last_send=now
   new=receive(.03,phase);data.extend(new)
   for r in new:
    if r['kind']=='R3OFF' and any(r.get('T'+c,0)>0 and (r.get('V'+c,0)<-100 or r.get('V'+c,0)>650) for c in 'ABCD'):
     raise RuntimeError('Unexpected feedback direction or overspeed; stopped')
  write('!STOP');receive(.7,'stop')
  active=[r for r in data if r['kind']=='R3OFF' and r['host']>begin+2 and max(r.get('T'+c,0) for c in 'ABCD')>0]
  if not active:raise RuntimeError('No active test samples; stopped')
  result={'command_mm_s':speed,'samples':len(active),'mean':{k:round(statistics.mean(r[k] for r in active),2) for k in ['TA','TB','TC','TD','VA','VB','VC','VD','PA','PB','PC','PD']},'last_active_hw':next((r for r in reversed(data) if r['kind']=='R3HW' and r.get('B')==1),{})}
  results.append(result);print(json.dumps(result),flush=True)
 # Explicit lease-loss test at 0.1 m/s, then do not renew and check zero output.
 write('!V,100');receive(.15,'lease-start');receive(.7,'lease-expired')
 assert hw.get('B')==0 and all(latest.get('P'+c)==0 for c in 'ABCD'),'Lease stop did not reach zero'
 print('PASS: lease loss stopped all wheels',flush=True)
finally:
 try:write('!STOP');receive(.3,'final-stop')
 finally:s.close();log.close();(outdir/'summary.json').write_text(json.dumps(results,indent=2)+'\n')
