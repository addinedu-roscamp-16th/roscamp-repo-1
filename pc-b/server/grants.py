from localdb import *
import secrets,os
os.umask(0o077)
with db() as c, c.cursor() as q:
 for name,key,priv in [('fryteam1','FRYTEAM1_PASSWORD','SELECT, SHOW VIEW'),('frybot_api','FRYBOT_API_PASSWORD','SELECT, SHOW VIEW, INSERT, UPDATE, DELETE')]:
  pw=secrets.token_hex(24)
  q.execute("CREATE USER %s@'%%' IDENTIFIED BY %s",(name,pw))
  q.execute("GRANT "+priv+" ON `frybot\\_db`.* TO %s@'%%'",(name,))
  with (base/'.env').open('a') as f:print(key+'='+pw,file=f)
