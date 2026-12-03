#!/usr/bin/env python3
"""Read C30D UART1 telemetry without sending motion or download commands."""
import argparse,json,sys,time
from pathlib import Path
sys.path.insert(0,str(Path.home()/'.cache/c30d-tools/serial-loader-1.0.0'))
import serial

def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--port',required=True);p.add_argument('--output',type=Path,required=True)
 args=p.parse_args()
 s=serial.Serial(port=None,baudrate=115200,timeout=.2)
 # Match the ISP tool's final deasserted reset / BOOT0 levels before opening.
 s.dtr=True;s.rts=False;s.port=args.port;s.open()
 rows=[];raw=[];end=time.monotonic()+8
 try:
  while time.monotonic()<end and len(rows)<20:
   line=s.readline().decode('ascii',errors='replace').strip()
   if line:raw.append(line)
   if not line.startswith('R3OFF,'):continue
   try:row={k:int(v) for k,v in (part.split('=',1) for part in line.split(',')[1:])}
   except ValueError:continue
   rows.append(row)
 finally:s.close()
 result={'rows':rows,'raw':raw,'passed':False}
 if len(rows)>=10:
  result['passed']=all(r.get('EN')==0 and r.get('CPR')==60000 and r.get('SET')==1000 and
    all(r.get(k)==0 for k in ['TA','TB','TC','TD','PA','PB','PC','PD']) for r in rows)
  result['passed'] &= rows[-1]['MS']>rows[0]['MS']
 args.output.parent.mkdir(parents=True,exist_ok=True)
 args.output.write_text(json.dumps(result,indent=2)+'\n')
 print(json.dumps({'passed':result['passed'],'samples':len(rows),'first':rows[0] if rows else None,'last':rows[-1] if rows else None},indent=2))
 if not result['passed']:raise SystemExit('Stopped-state runtime verification did not pass')
if __name__=='__main__':main()
