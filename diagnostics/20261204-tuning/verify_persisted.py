from bench_client import Bench,ROOT,save,tail_stats
import json,statistics
b=Bench();selected=json.loads((ROOT/'selected.json').read_text());rows_out=[];single=[]
try:
 b.ready()
 for i,c in enumerate('ABCD'):
  assert (b.gains['KP'+c],b.gains['KI'+c])==tuple(selected['gains'][i]),b.gains
 # Do not send !G, !L, or !F: exercise the flashed defaults.
 for sign,name in [(1,'forward'),(-1,'reverse')]:
  for speed in [10,20,30,100,250,500]:
   rows=b.run('V',15,sign*speed,3.0,f'persist-{name}-{speed}')
   mean=tail_stats(rows);start=rows[0]['t']+1.5;active=[r for r in rows if r['t']>=start and abs(r['TA'])==speed]
   entry={'direction':name,'command_mm_s':sign*speed,'mean':mean,'stddev_mm_s':{c:round(statistics.pstdev(r['V'+c] for r in active),3) for c in 'ABCD'},'min_abs_speed_mm_s':{c:min(abs(r['V'+c]) for r in active) for c in 'ABCD'}}
   rows_out.append(entry);save('persisted-validation.json',rows_out);print('PERSIST',json.dumps(entry),flush=True)
 for i,c in enumerate('ABCD'):
  rows=b.run('V',1<<i,100,2.5,f'persist-single-{c}');mean=tail_stats(rows)
  assert abs(mean['V'+c]-100)<3,mean
  assert all(abs(mean['V'+z])<1 for z in 'ABCD' if z!=c),mean
  single.append({'wheel':c,'mean':mean});save('single-wheel-validation.json',single)
  print('SINGLE',c,json.dumps(mean),flush=True)
 b.stop();b.run('V',15,100,.15,'persist-timeout',stop=False);b.command_value=0;b.read(.7)
 assert b.hw.get('B')==0 and all(b.latest.get('P'+c)==0 for c in 'ABCD')
 assert all(b.hw.get(c+str(n))==0 for c in 'ABCD' for n in [1,2]),b.hw
 b.stop();save('persisted-stop.json',{'passed':True,'last':b.latest,'hardware':b.hw,'gains':b.gains})
 print('PASS: flashed defaults, signed speeds, independent wheels, command timeout and zero hardware PWM',flush=True)
finally:b.close()
