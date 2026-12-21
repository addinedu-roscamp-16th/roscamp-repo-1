from localdb import *
import secrets,re
from pymysql.constants import CLIENT
src=Path('../Downloads/frybot_db_latest.sql').read_bytes()
with db() as c,c.cursor() as q:
 n='check'+secrets.token_hex(7);pw=secrets.token_hex(24)
 q.execute(f'CREATE DATABASE {n} CHARACTER SET utf8mb4')
 try:
  q.execute("CREATE USER %s@'%%' IDENTIFIED BY %s",(n,pw))
  q.execute(f"GRANT ALL ON {n}.* TO '{n}'@'%'")
  s=re.sub(b'^CREATE DATABASE .*',b'',src,flags=re.M).replace(b'USE `frybot_db`;',f'USE {n};'.encode()).replace(b'DEFINER=`root`@`localhost` SQL SECURITY DEFINER',b'SQL SECURITY INVOKER')
  with pymysql.connect(host='127.0.0.1',user=n,password=pw,database=n,autocommit=True,client_flag=CLIENT.MULTI_STATEMENTS) as conn,conn.cursor() as a:
   a.execute(s)
   while a.nextset():pass
  q.execute(f'use {n}')
  q.execute('show full tables');tables=q.fetchall()
  for t,k in tables:
   q.execute(f'select count(*) from {t}');count=q.fetchone()[0]
   q.execute(f'show columns from {t}');cols=q.fetchall()
   print(t,count,','.join(x[0] for x in cols) if t in ['visit','orders','order_item','dining_table','v_table_board','web_request','robot','v_order_progress','order_request'] else '')
  for sql in ['select table_id,seats,status from dining_table','select robot_id,type,state from robot','select status,count(*) from orders group by status','select status,count(*) from visit group by status','select operation,count(*) from web_request group by operation','select max(version) from schema_version','select count(*) from frybot.orders','select count(*) from frybot.visit','select count(*) from frybot_db.orders','select count(*) from frybot_db.visit']:
   q.execute(sql);print(sql,q.fetchall())
  for t in ['visit','order_item','web_request','dining_table','orders']:
   q.execute(f'show create table {t}');print('\n'.join(l for l in q.fetchone()[1].splitlines() if any(x in l for x in ['request_key','status`','operation`','qty`','quantity`','NOT NULL,'])))
  q.execute('select table_name,column_name,referenced_table_name,referenced_column_name from information_schema.key_column_usage where table_schema=%s and referenced_table_name is not null',(n,));fks=q.fetchall();bad=[]
  for t,k,r,rk in fks:
   q.execute(f'select count(*) from `{t}` a left join `{r}` b on a.`{k}`=b.`{rk}` where a.`{k}` is not null and b.`{rk}` is null')
   if q.fetchone()[0]:bad.append((t,k))
  print(len(fks),bad)
  for sql in ["select sum(quantity),sum(subtotal) from order_item","select count(*) from order_item i where quantity<>(select count(*) from food_unit f where f.order_item_id=i.order_item_id)","select min(order_id),max(order_id) from orders","select visit_id,table_id,status from visit where visit_id in (29,30)","select count(*) from task_execution where parent_execution_id is not null","select count(*) from v_table_board where active_order_count>0","select count(*) from location where x is null or y is null","select i.qty from order_item i limit 1","insert into visit(party_size,table_id,status) values(2,null,'WAITING')"]:
   try:q.execute(sql);print(sql,q.fetchall())
   except pymysql.MySQLError as e:print(e)
 finally:
  q.execute(f'DROP DATABASE {n}')
  q.execute(f"DROP USER IF EXISTS '{n}'@'%'")
