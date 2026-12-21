from pathlib import Path
import pymysql
base=Path(__file__).resolve().parent/'roscamp-repo-1/backend'
env=dict(l.split('=',1) for l in (base/'.env').read_text().splitlines() if '=' in l)
def db(user='root',key='MYSQL_ROOT_PASSWORD',database=None):
 return pymysql.connect(host='127.0.0.1',user=user,password=env[key],database=database,autocommit=True)
