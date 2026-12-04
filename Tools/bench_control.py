#!/usr/bin/env python3
"""Control the suspended-wheel serial test firmware, with a finite lease.
No motion command is sent unless --speed is explicitly provided.
"""
import argparse,json,sys,time,statistics
from pathlib import Path
sys.path.insert(0,str(Path.home()/'.cache/c30d-tools/serial-loader-1.0.0'))
import serial

def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--port',default='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF0013807-if00')
 p.add_argument('--speed',type=int,help='Signed wheel speed, -500..500 mm/s')
 p.add_argument('--wheel',choices=['all','A','B','C','D'],default='all')
 p.add_argument('--seconds',type=float,default=3,help='Run duration, 0.1..5 seconds')
 p.add_argument('--stop',action='store_true')
 args=p.parse_args()
 if args.speed is not None and not -500<=args.speed<=500:p.error('--speed must be within -500..500')
 if not .1<=args.seconds<=5:p.error('--seconds must be within 0.1..5')
 if args.stop and args.speed is not None:p.error('--stop and --speed are mutually exclusive')
 s=serial.Serial(port=None,baudrate=115200,timeout=.01,exclusive=True)
 s.dtr=True;s.rts=False;s.port=args.port;s.open()
 raw=bytearray();latest={};hw={};gains={};moving=False;samples=[]
 def send(cmd):s.write((cmd+'\n').encode());s.flush()
 def read(seconds):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   data=s.read(4096)
   if not data:continue
   raw.extend(data)
   while b'\n' in raw:
    line,_,rest=raw.partition(b'\n');raw[:]=rest;t=line.decode('ascii',errors='replace').strip()
    if not t.startswith(('R3OFF,','R3HW,','R3PI,')):continue
    try:r={k:int(v) for k,v in (x.split('=',1) for x in t.split(',')[1:])}
    except ValueError:continue
    (latest if t.startswith('R3OFF,') else hw if t.startswith('R3HW,') else gains).update(r)
    if t.startswith('R3OFF,'):samples.append(r)
 try:
  end=time.monotonic()+15
  while time.monotonic()<end:
   read(.1)
   if hw and latest.get('MS',0)>=10000:break
  if not hw or latest.get('CPR')!=60000:raise RuntimeError('Compatible serial test firmware not identified')
  if args.stop:send('!STOP');read(.3)
  elif args.speed is not None:
   if hw.get('SRC',0)==1:raise RuntimeError('PS2 controls this firmware; serial motion is disabled')
   if latest.get('EN')!=1 or hw.get('V',0)<10000:raise RuntimeError('Motor enable or battery voltage not ready')
   send('!STOP');read(.5)
   mask=15 if args.wheel=='all' else 1<<'ABCD'.index(args.wheel)
   start=time.monotonic();last=0;moving=True;samples.clear()
   while time.monotonic()-start<args.seconds:
    now=time.monotonic()
    if now-last>=.07:send(f'!V,{mask},{args.speed}');last=now
    read(.02)
   send('!STOP');moving=False;read(.3)
  else:read(.5)
  active=[r for r in samples if any(r.get('T'+c,0)!=0 for c in 'ABCD')]
  result={'last':latest,'hardware':hw,'gains':gains}
  if active:
   tail=active[len(active)//2:];result['mean_wheel_speed_mm_s']={c:round(statistics.mean(r['V'+c] for r in tail),2) for c in 'ABCD'}
  print(json.dumps(result,indent=2))
 finally:
  try:
   if moving:send('!STOP')
  finally:s.close()
if __name__=='__main__':
 try:main()
 except KeyboardInterrupt:print('Stopped',file=sys.stderr);sys.exit(130)
 except Exception as exc:print(str(exc),file=sys.stderr);sys.exit(1)
