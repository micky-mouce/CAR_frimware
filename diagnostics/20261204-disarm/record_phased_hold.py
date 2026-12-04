"""Passive UART recorder: never sends commands or changes Motor state."""
from pathlib import Path
import sys,time,json,collections
sys.path.insert(0,str(Path.home()/'.cache/c30d-tools/serial-loader-1.0.0'))
import serial
root=Path(__file__).resolve().parent
s=serial.Serial(port=None,baudrate=115200,timeout=.02,exclusive=True)
s.dtr=True;s.rts=False;s.port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF0013807-if00';s.open()
rows=[];buf=bytearray();end=time.monotonic()+60;next_report=time.monotonic()+10
try:
 with (root/'phased-hold-raw.txt').open('w',buffering=1) as raw:
  while time.monotonic()<end:
   buf.extend(s.read(4096))
   while b'\n' in buf:
    line,_,rest=buf.partition(b'\n');buf[:]=rest;t=line.decode('ascii',errors='replace').strip();raw.write(t+'\n')
    if not t.startswith(('R3OFF,','R3HW,','R3PI,','R3PS,')):continue
    try:r={'kind':t.split(',')[0],**{k:int(v) for k,v in (x.split('=',1) for x in t.split(',')[1:])}}
    except ValueError:continue
    rows.append(r)
   if time.monotonic()>=next_report:
    motor=[x for x in rows if x['kind']=='R3OFF'];ps=[x for x in rows if x['kind']=='R3PS']
    print(json.dumps({'last_motor':motor[-1] if motor else None,'last_handset':ps[-1] if ps else None}),flush=True);next_report+=10
finally:s.close()
motor=[x for x in rows if x['kind']=='R3OFF'];ps=[x for x in rows if x['kind']=='R3PS']
report={'samples':rows,'motor_enabled_samples':sum(x.get('EN',0)>0 for x in motor),'armed_samples':sum(x.get('LINK',0)>0 for x in motor),'nonzero_target_samples':sum(any(x.get('T'+c,0)!=0 for c in 'ABCD') for x in motor),'joystick_deflected_samples':sum(any(abs(x.get(c,128)-128)>=20 for c in ['LX','LY','RX']) for x in ps)}
(root/'phased-hold-record.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k!='samples'}),flush=True)
