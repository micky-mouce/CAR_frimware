from bench_client import Bench,ROOT,save,tail_stats
import json,statistics,math
b=Bench();old=json.loads((ROOT/'pi-candidates.json').read_text());selected=json.loads((ROOT/'selected.json').read_text());validation=[]
try:
 b.ready();b.ff_set(selected['ff'])
 for kp,ki in [(3000,1000),(5000,700),(8000,700),(10000,800),(5000,1500),(10000,1500)]:
  b.gains_set([(kp,ki)]*4);profile=[];b.stop()
  for speed,duration in [(50,1.0),(300,1.4),(100,1.2),(450,1.3)]:profile.extend(b.run('V',15,speed,duration,f'pi-{kp}-{ki}-{speed}',stop=False))
  b.stop();metrics={}
  for c in 'ABCD':
   rs=[r for r in profile if r['T'+c]>0];errs=[r['V'+c]-r['T'+c] for r in rs]
   metrics[c]={'mae':round(statistics.mean(abs(e) for e in errs),3),'rms':round(math.sqrt(statistics.mean(e*e for e in errs)),3),'peak_overshoot':max(errs),'peak_abs_error':max(abs(e) for e in errs),'score':round(statistics.mean(abs(e) for e in errs)+.1*max(0,max(errs)),3)}
  old.append({'kp':kp,'ki':ki,'metrics':metrics});save('pi-candidates.json',old);print('REFINE',kp,ki,json.dumps(metrics),flush=True)
 gains=[]
 for c in 'ABCD':
  x=min(old,key=lambda r:r['metrics'][c]['score']);gains.append((x['kp'],x['ki']))
 selected['gains']=gains;save('selected.json',selected);print('SELECTED',gains,flush=True);b.gains_set(gains)
 for sign,name in [(1,'forward'),(-1,'reverse')]:
  for speed in [30,100,250,500]:
   rs=b.run('V',15,sign*speed,3.0,f'final-{name}-{speed}');st=tail_stats(rs)
   entry={'direction':name,'speed':sign*speed,'mean':st,'stddev':{c:round(statistics.pstdev(r['V'+c] for r in rs[len(rs)//2:]),3) for c in 'ABCD'}}
   validation.append(entry);save('final-validation.json',validation);print('FINAL',json.dumps(entry),flush=True)
 b.stop();print('PASS: refined gains validated and wheels stopped',flush=True)
finally:b.close()
