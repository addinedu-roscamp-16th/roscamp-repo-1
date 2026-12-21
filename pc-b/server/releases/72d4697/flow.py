import urllib.request as u,urllib.error as e,json,time,sys
def call(path,data=None,port=8000):
 try:
  r=u.urlopen(u.Request(f'http://127.0.0.1:{port}/api/'+path,data=json.dumps(data).encode() if data else None,headers={'Content-Type':'application/json'}),timeout=6)
  return json.load(r)
 except e.HTTPError as x: print(x.code,x.read()[:320]);raise
v=call('visits',dict(request_key='check72-v',party_size=2))
print(v)
vid=v['visit_id'];tab=v['table_id']
prev=None;oid=None
for i in range(300):
 s=call('state',port=8080);rest=s['rest'];f=s['fms']
 t=next(x for x in rest['tables'] if x['id']==tab)
 state=t['state'],[(o['id'],o['state'],[a['state'] for a in o['items']]) for o in rest['orders']],[(a.get('type'),a.get('state'),a.get('reason')) for a in f['tasks']]
 if prev!=state:print(i,state);prev=state
 if t['state']=='IN_USE' and oid is None:
  rq=dict(request_key='check72-o',visit_id=str(vid),table_id=tab,items=[dict(menu_id=2,qty=1)])
  order=call('orders',rq);assert order==call('orders',rq);print(order,'duplicate OK');oid=order['order_id']
 if oid and rest['orders'] and rest['orders'][-1]['state']=='COMPLETED':
  print('completion',str(call('visits/'+str(vid)+'/status?order_id='+str(oid)))[:450]);print('end',call('visits/'+str(vid)+'/end',dict(request_key='check72-end')));break
 time.sleep(.7)
else:raise RuntimeError('timeout')
