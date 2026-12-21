from pathlib import Path
import socket,os,time,subprocess,threading,json,urllib.request
base=Path(__file__).resolve().parent
out=base.parent.parent/'monitor/metrics/voice.json'
audio=base/'image/install/share/frybot_voice/audio'
tracks={p.name:p for p in audio.glob('*.mp3')}
state={}
def status():
 while True:
  online=False
  try:
   with urllib.request.urlopen('http://127.0.0.1:8080/api/state',timeout=2) as r:
    d=json.load(r);online=bool(d['world']) and abs(time.time()-d['fms']['now'])<6
   online=online and subprocess.run(['wpctl','get-volume','@DEFAULT_AUDIO_SINK@'],stdout=subprocess.DEVNULL,timeout=2).returncode==0
  except Exception:pass
  p=out.with_suffix('.tmp')
  p.write_text(json.dumps(dict(state,at=int(time.time()),ready=online,domain=74)))
  p.chmod(0o644);p.replace(out);time.sleep(3)
path=base/'audio-socket/player.sock'
if path.is_socket():path.unlink()
server=socket.socket(socket.AF_UNIX)
server.bind(str(path));os.chmod(path,0o600);server.listen(6)
threading.Thread(target=status,daemon=True).start()
while True:
 c,_=server.accept()
 with c:
  try:
   c.settimeout(2)
   name=c.makefile('rb').readline(128).decode().strip()
   if name not in tracks:continue
   subprocess.run(['pw-play',str(tracks[name])],timeout=12,check=True)
   state.update(last=tracks[name].stem,error='',played=int(time.time()))
   print('PLAYED',name,flush=True)
   c.sendall(b'OK')
  except Exception as e:state['error']=type(e).__name__;print(type(e).__name__,flush=True)
