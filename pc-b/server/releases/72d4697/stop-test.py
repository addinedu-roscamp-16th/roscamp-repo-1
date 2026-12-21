exec(open('/dev/stdin').read()) if False else None
import urllib.request as u,json,time
def call(p,b=None):
 return json.load(u.urlopen(u.Request('http://127.0.0.1:8000/api/admin/operations'+p,json.dumps(b).encode() if b else None,{'Content-Type':'application/json'}),timeout=5))
for k in ['E_STOP','RESUME']:
 r=call('',dict(kind=k,target_id='ALL',request_key='check72-'+k))
 result=call('/'+r['operation_id']);print(k,result)
 assert result['status']=='SUCCEEDED'
 time.sleep(1)
 f=json.load(u.urlopen('http://127.0.0.1:8080/api/state'))['fms'];print(f['all_stopped'],[x['state'] for x in f['robots']])
 assert f['all_stopped']==(k=='E_STOP')
