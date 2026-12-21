from localdb import *
import secrets,re
from pymysql.constants import CLIENT
src=Path('../Downloads/frybot_dump_20261214_101015_KST.sql').read_text()
def restore(q,name):
 pw=secrets.token_hex(20)
 q.execute(f'CREATE DATABASE {name} CHARACTER SET utf8mb4')
 q.execute("CREATE USER %s@'%%' IDENTIFIED BY %s",(name,pw))
 try:
  q.execute(f"GRANT ALL ON {name}.* TO '{name}'@'%'")
  s=re.sub('^CREATE DATABASE .*','',src,flags=re.M).replace('USE `frybot`;',f'USE {name};').replace('DEFINER=`root`@`localhost` SQL SECURITY DEFINER','SQL SECURITY INVOKER')
  with pymysql.connect(host='127.0.0.1',user=name,password=pw,database=name,autocommit=True,client_flag=CLIENT.MULTI_STATEMENTS) as conn,conn.cursor() as a:
   a.execute(s)
   while a.nextset(): pass
   a.execute((base/'db/init/03_web_requests.sql').read_text().split('USE frybot;')[1])
 finally:q.execute(f"DROP USER '{name}'@'%'")
if __name__=='__main__':
 with db() as c,c.cursor() as q:
  n='dump'+secrets.token_hex(6)
  restore(q,n)
  try:
   q.execute("SET time_zone='+00:00'")
   q.execute(f"show full tables from {n}")
   for t,k in q.fetchall():
    def read(schema):
     q.execute(f'show create table {schema}.{t}')
     ddl=re.sub('DEFINER=.*? VIEW ','VIEW ',q.fetchone()[1].replace('`'+schema+'`.',''))
     q.execute(f'select * from {schema}.{t}')
     return ddl,sorted(q.fetchall(),key=str)
    a,x=read(n);b,y=read('frybot')
    print(t,len(x),a==b,[(i,[j for j,(l,r) in enumerate(zip(u,v)) if l!=r]) for i,(u,v) in enumerate(zip(x,y)) if u!=v],len(y))
    if a!=b:
     import difflib
     print('\n'.join(difflib.unified_diff(a.splitlines(),b.splitlines(),n=0))[:350])
  finally:q.execute(f'DROP DATABASE {n}')
