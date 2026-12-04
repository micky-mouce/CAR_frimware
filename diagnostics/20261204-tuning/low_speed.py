from bench_client import Bench,ROOT,save
import json,statistics
b=Bench();selected=json.loads((ROOT/'selected.json').read_text());results=[]
try:
 b.ready();b.ff_set(selected['ff'])
 for kp,ki in [(1000,100),(1000,300),(3000,300),(5000,500),(8000,700),(10000,1500),(12000,2000),(12000,3000)]:
  b.gains_set([(kp,ki)]*4);both=[]
  for sign,name in [(1,'forward'),(-1,'reverse')]:
   rs=b.run('V',15,sign*30,2.5,f'low-{kp}-{ki}-{name}');start=rs[0]['t']+1.25;rs=[r for r in rs if r['t']>=start and abs(r['TA'])==30]
   stats={}
   for c in 'ABCD':
    vals=[r['V'+c] for r in rs];mean=statistics.mean(vals);sd=statistics.pstdev(vals)
    stats[c]={'mean':round(mean,3),'std':round(sd,3),'min_abs':min(abs(v) for v in vals),'score':round(sd+3*abs(mean-sign*30),3)}
   both.append({'direction':name,'stats':stats})
  result={'kp':kp,'ki':ki,'directions':both,'score':{c:round(statistics.mean(x['stats'][c]['score'] for x in both),3) for c in 'ABCD'}}
  results.append(result);save('low-speed-candidates.json',results);print('LOW',json.dumps(result),flush=True)
 gains=[]
 for c in 'ABCD':
  x=min(results,key=lambda r:r['score'][c]);gains.append((x['kp'],x['ki']))
 selected['low_gains']=gains;save('selected.json',selected);print('LOW_SELECTED',gains,flush=True)
finally:b.close()
