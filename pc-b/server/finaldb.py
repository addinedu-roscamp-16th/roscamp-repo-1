from localdb import *
from pymysql.constants import CLIENT
import re,secrets,json,hashlib
source=Path(__file__).parent/'migration/frybot_db_latest.sql'
def restore(q,name):
 assert re.fullmatch('[a-z0-9]+',name)
 raw=source.read_bytes()
 assert hashlib.sha256(raw).hexdigest()=='a715ef6274a97b71ef8256c174a685442f76eb44e264054944de0b449e78dc51'
 q.execute(f'CREATE DATABASE {name} CHARACTER SET utf8mb4')
 pw=secrets.token_hex(24)
 q.execute("CREATE USER %s@'%%' IDENTIFIED BY %s",(name,pw))
 try:
  q.execute(f"GRANT ALL ON {name}.* TO '{name}'@'%'")
  s=re.sub(b'^CREATE DATABASE .*',b'',raw,flags=re.M).replace(b'USE `frybot_db`;',f'USE {name};'.encode()).replace(b'DEFINER=`root`@`localhost` SQL SECURITY DEFINER',b'SQL SECURITY INVOKER')
  with pymysql.connect(host='127.0.0.1',user=name,password=pw,database=name,autocommit=True,client_flag=CLIENT.MULTI_STATEMENTS) as conn,conn.cursor() as a:
   a.execute(s)
   while a.nextset():pass
 finally:q.execute(f"DROP USER '{name}'@'%'")
 q.execute(f'USE {name}')
 q.execute('SHOW FULL TABLES');rows=q.fetchall()
 assert len(rows)==22 and sum(k=='VIEW' for _,k in rows)==3
def archive(q):
 q.execute("UPDATE visit SET status='END_OF_USE',ended_at=COALESCE(ended_at,NOW(3)) WHERE status<>'END_OF_USE'")
 q.execute("UPDATE dining_table SET status='AVAILABLE'")
if __name__=='__main__':
 with db() as c,c.cursor() as q:
  restore(q,'frybotfinal')
  c.begin()
  archive(q)
  q.execute('select visit_id,party_size,table_id,created_at,ended_at from frybot.visit order by visit_id')
  old=q.fetchall();assert [r[0] for r in old]==[29,30]
  for vid,size,t,start,end in old:
   q.execute("INSERT INTO visit (party_size,request_key,table_id,status,created_at,ended_at) VALUES (%s,%s,%s,'END_OF_USE',%s,COALESCE(%s,NOW(3)))",(size,'legacy-visit-'+str(vid),t,start,end))
   new=q.lastrowid;print(vid,new)
   q.execute('INSERT INTO orders(order_id,visit_id,table_id,status,hold_from_status,received_by,created_at,completed_at) SELECT order_id,%s,table_id,status,hold_from_status,received_by,created_at,completed_at FROM frybot.orders WHERE visit_id=%s',(new,vid))
   q.execute("INSERT INTO web_request SELECT operation,request_key,request_hash,JSON_SET(response,'$.visit_id',%s),operation_id,operation_result,created_at FROM frybot.web_request WHERE operation='visit' AND response->>'$.visit_id'=%s",(str(new),str(vid)))
  q.execute("INSERT INTO web_request SELECT * FROM frybot.web_request WHERE operation='order'")
  q.execute("""INSERT INTO order_request(visit_id,order_id,request_key,input_hash,status,response_result,requested_at)
    SELECT o.visit_id,o.order_id,w.request_key,LOWER(HEX(w.request_hash)),'ORDERED',w.response,w.created_at
    FROM web_request w JOIN orders o ON w.response->>'$.order_id'=o.order_id WHERE operation='order'""")
  q.execute('INSERT INTO order_item(order_id,menu_id,quantity,unit_price,subtotal,ready_at) SELECT i.order_id,i.menu_id,i.qty,m.price,m.price*i.qty,i.ready_at FROM frybot.order_item i JOIN menu m USING(menu_id)')
  q.execute('select order_item_id,quantity from order_item where order_id in (25,26)')
  for i,qty in q.fetchall():
   for j in range(qty):q.execute("INSERT INTO food_unit(order_item_id,unit_no,status) VALUES (%s,%s,'DELIVERED')",(i,j+1))
  for t,num in [('visit',27),('orders',16),('order_item',28),('food_unit',29),('order_request',16),('web_request',37)]:
   q.execute(f'select count(*) from {t}');n=q.fetchone()[0];print(t,n);assert n==num
  c.commit()
  q.execute("GRANT SELECT,SHOW VIEW,INSERT,UPDATE,DELETE ON frybotfinal.* TO 'frybot_api'@'%'")
  q.execute("GRANT SELECT,SHOW VIEW ON frybotfinal.* TO 'fryteam1'@'%'")
