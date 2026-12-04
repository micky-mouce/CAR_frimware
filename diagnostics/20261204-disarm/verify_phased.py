from pathlib import Path
import sys,time,json
sys.path.insert(0,str(Path.home()/'.cache/c30d-tools/serial-loader-1.0.0'))
import serial
root=Path(__file__).resolve().parent
s=serial.Serial(port=None,baudrate=115200,timeout=.02,exclusive=True);s.dtr=True;s.rts=False;s.port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5CF0013807-if00';s.open()
buf=bytearray();rows=[];bad=[];raw_lines=[];end=time.monotonic()+8
try:
 while time.monotonic()<end:
  b=s.read(4096)
  if not b:continue
  buf.extend(b)
  while b'\n' in buf:
   line,_,rest=buf.partition(b'\n');buf[:]=rest;t=line.decode('ascii',errors='replace').strip()
   raw_lines.append(t)
   if not t.startswith(('R3OFF,','R3HW,','R3PI,','R3PS,')):continue
   try:r={k:int(v) for k,v in (x.split('=',1) for x in t.split(',')[1:])}
   except ValueError:continue
   kind=t.split(',')[0]
   required={'R3OFF':['MS','EN','CPR','SET','TA','TB','TC','TD','PA','PB','PC','PD'], 'R3HW':['SRC','A1','A2','B1','B2','C1','C2','D1','D2'], 'R3PI':['KPA','KIA','KPB','KIB','KPC','KIC','KPD','KID'], 'R3PS':['VALID','ID','ACK','LX','LY','RX','RY']}[kind]
   if not all(k in r for k in required):bad.append(t);continue
   rows.append({'kind':kind,**r})
finally:s.close()
motor=[r for r in rows if r['kind']=='R3OFF'];hw=[r for r in rows if r['kind']=='R3HW'];ps=[r for r in rows if r['kind']=='R3PS'];pi=[r for r in rows if r['kind']=='R3PI']
checks={'steady_control_dt_10ms':bool(hw) and all(x['DT']==10 for x in hw if x['N']>100),
 'application_running':len(motor)>=20 and motor[-1]['MS']>motor[0]['MS'],
 'motor_off':bool(motor) and all(r['EN']==0 for r in motor),
 'params_60000_500':bool(motor) and all(r['CPR']==60000 and r['SET']==500 for r in motor),
 'zero_targets_and_pwm':bool(motor) and all(all(r[k]==0 for k in ['TA','TB','TC','TD','PA','PB','PC','PD']) for r in motor),
 'zero_hardware_pwm':bool(hw) and all(all(r[c+str(n)]==0 for c in 'ABCD' for n in [1,2]) for r in hw),
 'ps2_control_selected':bool(hw) and all(r.get('SRC')==1 for r in hw),
 'calibrated_high_gains':bool(pi) and all(all(r['KP'+c]==10000 and r['KI'+c]==1500 for c in 'ABCD') for r in pi),
 'valid_ps2_analog_packets':any(r['VALID']==1 and r['ID'] in [0x73,0x79] and r['ACK']==0x5a for r in ps)}
(root/'phased-raw-telemetry.txt').write_text('\n'.join(raw_lines)+'\n')
result={'malformed_frames':bad,'checks':checks,'passed':all(checks.values()),'samples':rows,'motion_test_performed':False}
(root/'phased-runtime-verification.json').write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps({'checks':checks,'sample_counts':{'motor':len(motor),'hardware':len(hw),'ps2':len(ps)},'malformed_count':len(bad),'last_handset':ps[-1] if ps else None,'last_motor':motor[-1] if motor else None},indent=2),flush=True)
if not result['passed']:raise SystemExit('Runtime check incomplete; see diagnostic JSON')
