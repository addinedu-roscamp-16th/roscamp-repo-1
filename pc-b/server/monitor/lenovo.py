import cv2,os,socket,time,threading
from pathlib import Path
device=Path('/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0')
frame=(0,b'')
def read():
 global frame
 while True:
  cap=None
  try:
   if not device.exists():raise OSError()
   cap=cv2.VideoCapture(str(device),cv2.CAP_V4L2)
   if not cap.isOpened():raise OSError()
   cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
   cap.set(cv2.CAP_PROP_FRAME_WIDTH,1280)
   cap.set(cv2.CAP_PROP_FRAME_HEIGHT,720)
   cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
   due=0
   while cap.grab():
    now=time.monotonic()
    if now<due:continue
    ok,img=cap.retrieve()
    if not ok:break
    ok,b=cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,80])
    if ok:frame=(now,b.tobytes())
    due=now+.45
  except (OSError,cv2.error):pass
  finally:
   if cap is not None:cap.release()
   frame=(0,b'')
  time.sleep(4)
threading.Thread(target=read,daemon=True).start()
sock=socket.socket(socket.AF_UNIX)
path=Path('lenovo.sock')
if path.is_socket():path.unlink()
sock.bind(str(path))
os.chmod(path,0o622)
sock.listen(3)
while True:
 c,_=sock.accept()
 with c:
  c.settimeout(1)
  ts,jpeg=frame
  if time.monotonic()-ts<2:
   try:c.sendall(jpeg)
   except OSError:pass
