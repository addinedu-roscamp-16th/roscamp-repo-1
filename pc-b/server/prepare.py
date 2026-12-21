from localdb import *
import secrets,os
os.umask(0o077)
d=base/'db/guide'
s=Path('guide.sql').read_text()
i=s.index('CREATE TABLE order_request');j=s.index('CREATE TABLE orders');k=s.index('CREATE TABLE order_item')
s=s[:i]+s[j:k]+s[i:j]+s[k:]
s=s.replace('DEFINER=`root`@`localhost` SQL SECURITY DEFINER','SQL SECURITY INVOKER')
s+=(base/'db/init/03_web_requests.sql').read_text().replace('USE frybot;','USE frybot_db;')
s+="""
INSERT INTO schema_version VALUES (1,'Guide 2026-11-27 + web_request',NOW());
INSERT INTO menu(name,cook_type,price) VALUES ('치킨','FRY',18000),('볶음밥','WOK',9000);
INSERT INTO location(name,x,y,yaw) VALUES ('T1',0,0,0),('T2',0,0,0),('T3',0,0,0);
INSERT INTO dining_table(table_id,location_id,seats) VALUES (1,1,2),(2,2,4),(3,3,4);
"""
(d/'schema.sql').write_text(s)
with db() as c, c.cursor() as q:
 for sql in s.split(';'):
  if sql.strip():q.execute(sql)
