from localdb import *
import os,sys,uvicorn
os.environ.update(DB_HOST='127.0.0.1',DB_NAME='frybot',DB_USER='frybot_api',DB_PASSWORD=env['FRYBOT_API_PASSWORD'],FRYBOT_SCHEMA='final',FRYBOT_SIM_ADMIN='1',FRYBOT_ROS_WEB_URL='http://127.0.0.1:8080')
sys.path.insert(0,str(base/'api'))
uvicorn.run('main:app',host='127.0.0.1',port=18026)
