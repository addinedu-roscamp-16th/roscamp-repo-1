import subprocess as sp,hashlib,json,time,os,sys
from pathlib import Path
root=Path.home()/'FryBot'
repo=root/'roscamp-repo-1-main'
def run(*a):
 return sp.check_output(a,cwd=repo,timeout=15,env={**os.environ,'GIT_TERMINAL_PROMPT':'0','GIT_OPTIONAL_LOCKS':'0'},text=True).strip()
def hashes(path):
 out={}
 for p in path.rglob('*'):
  if p.is_file() and not p.is_symlink() and p.stat().st_size<10000000 and not any(s in p.parts for s in ('__pycache__','node_modules')):
   data=p.read_bytes()
   out[str(p.relative_to(path))]=hashlib.sha1(b'blob '+str(len(data)).encode()+bytes(1)+data).hexdigest()
 return out
probe="""import hashlib,json,sys
from pathlib import Path
out={}
for root,pat in json.loads(sys.argv[1]):
 for p in Path(root).glob(pat):
  if not p.is_file() or p.stat().st_size>10000000:continue
  b=p.read_bytes()
  out[str(p)]=hashlib.sha1(b'blob '+str(len(b)).encode()+bytes(1)+b).hexdigest()
print(json.dumps(out))"""
def container(name,paths):
 return json.loads(run('docker','exec',name,'python3','-B','-c',probe,json.dumps(paths)))
def inspect():
 head=run('git','rev-parse','HEAD')
 res=dict(at=int(time.time()),main=head[:10],clean=not run('git','status','--porcelain'),branch=run('git','branch','--show-current'),groups={})
 try:res['last']=(root/'main-sync/last-success').read_text().strip()[:19]
 except OSError:pass
 try:
  gh=run('git','ls-remote','--exit-code','origin','refs/heads/main').split()[0]
  res.update(remote=gh[:10],synced=gh==head and res['clean'] and res['branch']=='main')
 except Exception:pass
 groups={'FastAPI':{},'ROS Python':{},'조리 설정':{},'주문 화면':{}}
 lib='/opt/frybot/lib/python3.12/site-packages/'
 conf='/opt/frybot/share/frybot_arm/config/'
 cfg=['cell_motions.yaml','cook_arm_poses.yaml','motions/fried_rice_22.json','motions/fried_chicken.json']
 for line in run('git','ls-tree','-r',head,'backend/api','frontend/src','frybot').splitlines():
  meta,name=line.split('\t',1);oid=meta.split()[-1];p=name.split('/')
  if name.startswith('frontend/src/'):groups['주문 화면'][name[13:]]=oid
  elif len(p)==3 and name.startswith('backend/api/') and (name.endswith('.py') or p[-1]=='requirements.txt') and not p[-1].startswith('test'):groups['FastAPI']['/app/'+p[-1]]=oid
  elif len(p)>=4 and p[1]==p[2] and name.endswith('.py'):groups['ROS Python'][lib+'/'.join(p[2:])]=oid
  elif name.startswith('frybot/frybot_arm/config/') and '/'.join(p[3:]) in cfg:groups['조리 설정'][conf+'/'.join(p[3:])]=oid
 def compare(k,actual):
  expected=groups[k]
  if not actual or not expected:return
  diff=[]
  for n in sorted(set(expected)|set(actual)):
   if expected.get(n)==actual.get(n):continue
   diff.append(('추가' if n not in expected else '누락' if n not in actual else '변경')+' · '+n.removeprefix(lib).removeprefix(conf).removeprefix('/app/'))
  res['groups'][k]=dict(total=len(set(expected)|set(actual)),diff=diff)
 try:compare('FastAPI',container('frybot-api',[('/app','*.py'),('/app','requirements.txt')]))
 except Exception:pass
 try:
  files=container('frybot-ros-sim-1',[(lib,'frybot_*/**/*.py')]+[(conf,n) for n in cfg])
  compare('ROS Python',{n:v for n,v in files.items() if n.startswith(lib) and '/frybot_interfaces/' not in n})
  compare('조리 설정',{n:v for n,v in files.items() if n.startswith(conf)})
 except Exception:pass
 try:
  base=Path(run('systemctl','--user','show','frybot-frontend','-p','WorkingDirectory','--value'))
  if base.is_relative_to(root) and run('systemctl','--user','is-active','frybot-frontend')=='active':
   compare('주문 화면',hashes(base/'src'))
 except Exception:pass
 if run('git','rev-parse','HEAD')!=head:raise RuntimeError('main changed')
 return res
while True:
 try:
  d=inspect()
  Path('audit.tmp').write_text(json.dumps(d,ensure_ascii=False))
  os.chmod('audit.tmp',0o644)
  os.replace('audit.tmp','audit.json')
 except Exception as e:print(type(e).__name__,flush=True)
 time.sleep(300)
