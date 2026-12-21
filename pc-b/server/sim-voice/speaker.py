import subprocess as sp,os,sys,time,json,threading,queue,shutil
from pathlib import Path
root=Path.home()/'FryBot'
here=root/'sim-voice'
audio=here/'audio'
test='--test' in sys.argv
names={p.stem for p in audio.glob('*.mp3')}
cmd=['docker','exec','-i']
if test:cmd+=['-e','ROS_DOMAIN_ID=174']
cmd+=['frybot-ros-sim-1','bash','-c','source /opt/ros/jazzy/setup.bash && source /opt/frybot/setup.bash && exec python3 -Bu -'+(' --test' if test else '')]
proc=sp.Popen(cmd,stdin=sp.PIPE,stdout=sp.PIPE,text=True)
proc.stdin.write((here/'voice_events.py').read_text()+'\n'+(here/'bridge.py').read_text())
proc.stdin.close()
q=queue.PriorityQueue(maxsize=12)
state={'ready':False}
def worker():
 while True:
  _,sent,ev,rid=q.get()
  if time.monotonic()-sent>15:continue
  try:
   sp.run(['/usr/bin/pw-play',str(audio/(ev+'.mp3'))],timeout=12,check=True)
   state.update(last=ev,robot=rid,played=int(time.time()),error='')
   print('PLAYED',ev,rid,flush=True)
  except Exception as exc:state.update(error=type(exc).__name__)
threading.Thread(target=worker,daemon=True).start()
observed=[]
for line in proc.stdout:
 if line.startswith('STATUS ') and not test:
  state.update(json.loads(line[7:]),at=int(time.time()))
  p=root/'monitor/metrics/voice.tmp'
  p.write_text(json.dumps(state));p.chmod(0o644);p.replace(p.with_suffix('.json'))
 if not line.startswith('SAY '):continue
 d=json.loads(line[4:])
 ev,rid=d['event'],d.get('robot_id','')
 if ev not in names:continue
 if test:
  observed.append((ev,rid))
  if ev!='cooking_start':continue
 try:q.put_nowait((0 if ev=='error_stop' else 1,time.monotonic(),ev,rid))
 except queue.Full:state.update(error='QueueFull')
if test:
 print(observed,flush=True)
 assert [e for e,r in observed]==['order_received','guide_follow','cooking_start','cooking_done','serve_start','serve_arrive','return_done']
 assert proc.wait()==0
 for i in range(80):
  if state.get('last')=='cooking_start':break
  time.sleep(.1)
 assert state.get('last')=='cooking_start',state
else:sys.exit(1)
