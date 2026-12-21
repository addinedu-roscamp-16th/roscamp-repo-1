import json,sys,urllib.request,datetime
from localdb import *
def get(path): return json.load(urllib.request.urlopen('http://127.0.0.1:'+sys.argv[1]+'/api/'+path,timeout=7))
assert get('health')=={'ok':True,'schema_version':4}
s=get('admin/overview')
assert s['ros_connected'] and len(s['robots'])==5
assert [(r['table_id'],r['seats']) for r in s['tables']]==[(1,2),(2,2),(3,4),(4,4),(5,2),(6,2)]
assert {r['order_id'] for r in s['orders']}>=set(map(str,range(11,27)))
assert all('occupancy' in r for r in s['tables'])
assert [m['price'] for m in get('menu')]==[18000,9000]
now=datetime.datetime.now(datetime.timezone.utc)
span='?from='+(now-datetime.timedelta(hours=1)).strftime('%Y-%m-%dT%H:%M:%SZ')+'&to='+now.strftime('%Y-%m-%dT%H:%M:%SZ')
print('Events',len(get('admin/events'+span)),'Frames',len(get('admin/replay'+span)))
with db('frybot_api','FRYBOT_API_PASSWORD','frybot') as c,c.cursor() as q:
 q.execute('show full tables');rows=q.fetchall();assert len(rows)==23 and sum(k=='VIEW' for _,k in rows)==3
 q.execute('select visit_id,order_id,table_id,status from orders where order_id in(25,26) order by order_id');print(q.fetchall())
 q.execute('select count(*) from visit');print('Visits',q.fetchone()[0])
 q.execute('select count(*) from orders');print('Orders',q.fetchone()[0])
 q.execute('select count(*) from order_item i where quantity<>(select count(*) from food_unit f where f.order_item_id=i.order_item_id)');assert q.fetchone()[0]==0
print('PASS',sys.argv[1])
