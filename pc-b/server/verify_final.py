from finaldb import *
import subprocess,os,time,json,secrets,urllib.request as req,urllib.error
name='check'+secrets.token_hex(6)
pw=secrets.token_hex(20)
def api(path,data=None):
 r=req.Request('http://127.0.0.1:18024'+path, None if data is None else json.dumps(data).encode(),{'Content-Type':'application/json'})
 with req.urlopen(r,timeout=5) as resp:return json.load(resp)
with db() as c,c.cursor() as q:
 restore(q,name)
 archive(q)
 q.execute("USE "+name)
 proc=None
 try:
  q.execute("CREATE USER %s@'%%' IDENTIFIED BY %s",(name,pw))
  q.execute(f"GRANT SELECT,INSERT,UPDATE,DELETE ON {name}.* TO '{name}'@'%'")
  proc=subprocess.Popen([os.path.abspath('checkenv/bin/uvicorn'),'main:app','--port','18024','--log-level','error'],cwd=base/'api',env=dict(os.environ,DB_HOST='127.0.0.1',DB_USER=name,DB_PASSWORD=pw,DB_NAME=name,FRYBOT_SCHEMA='final',FRYBOT_ROS_WEB_URL=''))
  for i in range(50):
   try:api('/health');break
   except urllib.error.URLError:time.sleep(.1)
  assert proc.poll() is None
  v=api('/api/visits',dict(party_size=2,request_key='v'));print(v)
  assert api('/api/tables')[0]['status']=='ASSIGNED'
  o=dict(request_key='order1',visit_id=v['visit_id'],table_id=1,items=[dict(menu_id=1,qty=2),dict(menu_id=2,qty=1)])
  try:api('/api/orders',o);raise AssertionError
  except urllib.error.HTTPError as e:assert e.code==409
  q.execute("UPDATE visit SET status='IN_USE' WHERE visit_id=52")
  q.execute("UPDATE dining_table SET status='IN_USE' WHERE table_id=1")
  a=api('/api/orders',o);assert a==api('/api/orders',o)
  q.execute('SELECT SUM(quantity) FROM order_item where order_id=25');assert q.fetchone()[0]==3
  assert api('/orders/25')['item_count']==2
  assert api('/api/visits/52/status')['orders'][0]['items'][0]['qty']==2
  assert api('/voice/command',dict(intent='order',menu=['chicken'],qty=2,table_id=1))['accepted']
  assert len(api('/api/admin/overview')['orders'])==16
  q.execute('select sum(subtotal) from order_item where order_id=25');assert q.fetchone()[0]==45000
  print('PASS')
 finally:
  if proc:proc.terminate();proc.wait()
  q.execute('DROP DATABASE '+name)
  q.execute(f"DROP USER IF EXISTS '{name}'@'%'")
