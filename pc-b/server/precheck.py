from localdb import *
import sys,os,time
sys.path.insert(0,str(base/'api'))
os.environ.update(DB_HOST='127.0.0.1',DB_NAME='frybot',DB_USER='frybot_api',DB_PASSWORD=env['FRYBOT_API_PASSWORD'],FRYBOT_SCHEMA='final',FRYBOT_ROS_WEB_URL='http://127.0.0.1:8080')
import main
s=main.web_admin_overview()
print(main.health(), len(s['robots']),len(s['tables']),len(s['orders']),s['orders'][-1])
print(main.web_menu())
print(len(main.dashboard.events(main.ros_api('/api/events')['events'])))
