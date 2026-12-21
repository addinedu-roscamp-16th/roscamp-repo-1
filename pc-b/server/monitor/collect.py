import subprocess,json,time,os
from pathlib import Path
def run(*args):
 return subprocess.check_output(['docker',*args],timeout=4,text=True)
import shutil,urllib.request
def cpu():
 v=list(map(int,Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
 return sum(v),v[3]+v[4]
last=cpu()
def check(cmd):
 try:return subprocess.run(cmd,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=4).returncode==0
 except Exception:return False
while True:
 try:
  rows={}
  for line in run('ps','-a','--format','{{.Names}}|{{.Status}}').splitlines():
   k,v=line.split('|',1)
   if k.startswith('frybot-'):rows[k]=v
  mode='unknown'
  if rows.get('frybot-ros-sim-1','').startswith('Up'):
   ps=run('top','frybot-ros-sim-1','-eo','pid,comm')
   if 'arm_controller' in ps and 'serving_arm_sim' in ps:mode='sim'
  now=cpu()
  usage=round(100*(1-(now[1]-last[1])/max(1,now[0]-last[0])))
  last=now
  mem={l.split(':')[0]:int(l.split()[1]) for l in Path('/proc/meminfo').read_text().splitlines() if l.startswith(('MemAvailable:','MemTotal:'))}
  disk=shutil.disk_usage('/')
  local={'CPU':str(usage)+'%', 'RAM':str(round(100*(1-mem['MemAvailable']/mem['MemTotal'])))+'%', '디스크 여유':str(round(disk.free/2**30))+' GB'}
  checks={'Tailscale':check(['tailscale','status']),'SSH':check(['systemctl','is-active','ssh']),'MySQL':'(healthy)' in rows.get('frybot-mysql','')}
  try:
   with urllib.request.urlopen('http://127.0.0.1:8000/health',timeout=2) as r: h=json.load(r)
   checks['FastAPI']=bool(h['ok'])
   local['DB 스키마']='v'+str(h.get('schema_version','?'))
  except Exception:checks['FastAPI']=False
  if 'frybot-ros-sim-1' in rows:
   checks['Docker → ROS']=check(['docker','exec','frybot-api','python','-c',"import os,urllib.request as u,json; assert json.load(u.urlopen(os.environ['FRYBOT_ROS_WEB_URL'].rstrip('/')+'/api/order-state',timeout=2)).get('session')"])
  try:
   voice=json.loads(Path('voice.json').read_text())
   checks['SIM 음성']=bool(voice.get('ready') and time.time()-voice['at']<10 and not voice.get('error'))
   if voice.get('last'):local['최근 음성']=str(voice.get('robot') or '공통')+' · '+voice['last']
  except Exception:checks['SIM 음성']=False
  try:audit=json.loads(Path('audit.json').read_text())
  except Exception:audit={}
  Path('temp').write_text(json.dumps(dict(rows=rows,mode=mode,local=local,checks=checks,audit=audit)))
  os.chmod('temp',0o644)
  os.replace('temp','status.json')
 except Exception as exc:print(type(exc).__name__,flush=True)
 time.sleep(6)
