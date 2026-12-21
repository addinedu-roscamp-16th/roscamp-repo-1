"""Exercise final API on a disposable copy of the dump with a simulated ROS HTTP adapter."""
from finaldb import *
import sys,os,time
sys.path.insert(0,str(base/'api'))
n='integration'+secrets.token_hex(6)
with db() as c,c.cursor() as q:
 restore(q,n)
 try:
  archive(q)
  pw=secrets.token_hex(18)
  q.execute("CREATE USER %s@'%%' IDENTIFIED BY %s",(n,pw))
  q.execute(f"GRANT SELECT,INSERT,UPDATE,DELETE ON {n}.* TO '{n}'@'%'")
  os.environ.update(DB_HOST='127.0.0.1',DB_NAME=n,DB_USER=n,DB_PASSWORD=pw,FRYBOT_SCHEMA='final',FRYBOT_ROS_WEB_URL='http://127.0.0.1:8080',FRYBOT_SIM_ADMIN='1')
  import main as m
  state=m.ros_api('/api/state')
  layout=m.ros_api('/api/layout')
  state['rest']['tables'][5].update(visit=9,state='IN_USE')
  state['rest']['visits']=[dict(id=9,state='SEATED',party=2,table=6,seated=time.time())]
  def stub(path,body=None):
   if path=='/api/layout':return layout
   if path=='/api/state':return state
   if path.startswith('/api/order-state'):return dict(session='test',visit_id=9,status='COMPLETED')
   if path=='/api/visits':return dict(ok=True,table_id=6,visit_id=9)
   if path=='/api/orders':return dict(ok=True,order_id=42)
   if path in ('/api/end_use','/api/admin/operations'):return dict(ok=True,message='ok')
   raise AssertionError(path)
  m.ros_api=stub
  v=m.web_create_visit(m.VisitRequest(party_size=2,request_key='test-v'))
  assert v['table_id']==6
  request=m.OrderRequest(visit_id=v['visit_id'],table_id=6,items=[dict(menu_id=1,qty=2)],request_key='test-o')
  order=m.web_create_order(request)
  assert order==m.web_create_order(request)
  ov=m.web_admin_overview()
  assert len(ov['tables'])==6 and len(ov['robots'])==5
  assert ov['orders'][-1]['ros_order_id']==42 and ov['orders'][-1]['amount']==36000
  assert ov['orders'][-1]['status']=='COMPLETED'
  q.execute("SELECT count(*) FROM food_unit f JOIN order_item i USING(order_item_id) WHERE order_id=25 AND f.status='DELIVERED'")
  assert q.fetchone()[0]==2
  m.web_end_visit(int(v['visit_id']),m.WebRequest(request_key='test-end'))
  a=m.web_request_admin_operation(m.AdminOperationRequest(kind='SET_TABLE_STATUS',target_id='1',params={'status':'CLEANING'},request_key='test-admin'))
  assert m.web_admin_operation_result(a['operation_id'])['status']=='SUCCEEDED'
  print('PASS: final SQL, table 6, ROS binding, duplicate, quantity, completion, end visit, admin command (stubbed)')
 finally:
  q.execute(f'DROP DATABASE {n}')
  q.execute(f"DROP USER IF EXISTS '{n}'@'%'")
