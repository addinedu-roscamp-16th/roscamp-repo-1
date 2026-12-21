"""Lenovo-only local monitor. No recording, web server or robot commands."""
import sys
import threading
import time
from pathlib import Path
import tkinter as tk
import cv2
from PIL import Image, ImageTk

DEVICE = Path('/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0')
stop = threading.Event()
latest = None
notice = 'Lenovo 카메라 연결 중…'


def device_path():
    path = DEVICE.resolve(strict=True)
    sysdev = Path('/sys/class/video4linux') / path.name
    if not (sysdev / 'name').read_text().startswith('Lenovo FHD Webcam') or (sysdev / 'index').read_text().strip() != '0':
        raise ValueError('Lenovo 영상 입력 장치가 아닙니다.')
    return str(DEVICE)


def capture():
    global latest, notice
    while not stop.is_set():
        cap = None
        try:
            cap = cv2.VideoCapture(device_path(), cv2.CAP_V4L2)
            if not cap.isOpened():
                raise ValueError('카메라를 열 수 없습니다. 다른 앱의 사용 여부와 권한을 확인하세요.')
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
            cap.set(cv2.CAP_PROP_FPS, 30)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            start, count, rate = time.monotonic(), 0, 0
            while not stop.is_set():
                ok, frame = cap.read()
                if not ok or frame is None:
                    raise ValueError('영상 수신 끊김')
                now = time.monotonic()
                count += 1
                if now - start >= 1:
                    rate = round(count / (now - start))
                    start, count = now, 0
                latest = (now, frame, rate)
        except (OSError, ValueError, cv2.error) as exc:
            notice = str(exc) if isinstance(exc, ValueError) else 'Lenovo USB 연결과 장치 권한을 확인하세요.'
            latest = None
        finally:
            if cap is not None:
                cap.release()
        stop.wait(2)


def main():
    root = tk.Tk()
    root.title('FryBot  |  로봇팔 모니터')
    root.geometry('1120x728')
    root.minsize(660,440)
    root.configure(bg='#101925')
    bar = tk.Frame(root, bg='#101925')
    bar.pack(fill='x', padx=20, pady=13)
    def label(parent, text, color, size):
        return tk.Label(parent, text=text, bg='#101925', fg=color, font=('Sans',size,'bold'))
    label(bar,'로봇팔   /   Lenovo FHD', '#eef5ff',15).pack(side='left')
    status = label(bar,'연결 중', '#ffca70',12)
    status.pack(side='right')
    footer = tk.Frame(root,bg='#101925')
    footer.pack(side='bottom',fill='x',padx=20,pady=10)
    label(footer,'로컬 영상  ·  녹화 안 함', '#adc1d9',10).pack(side='left')
    screen = tk.Label(root,bg='#050912',fg='#ffca70',font=('Sans',14),borderwidth=0)
    screen.pack(fill='both',expand=True)
    def toggle(event=None):
        root.attributes('-fullscreen',not root.attributes('-fullscreen'))
    def close(event=None):
        stop.set()
        root.destroy()
    for title, fn in [('종료  Esc',close),('전체 화면  F',toggle)]:
        tk.Button(footer,text=title,command=fn,bg='#23374e',fg='white',relief='flat',padx=12,pady=5).pack(side='right',padx=4)
    root.bind('<Escape>', close)
    root.bind('f',toggle)
    screen.bind('<Double-Button-1>',toggle)
    root.protocol('WM_DELETE_WINDOW',close)
    last = None
    def refresh():
        nonlocal last
        data = latest
        if data is None or time.monotonic()-data[0] > 1:
            status.configure(text='수신 대기',fg='#ffca70')
            screen.configure(image='',text=(notice if data is None else '영상 갱신 중단')+'\n다시 연결하는 중…')
            screen.photo = last = None
        elif last != data[0]:
            last, frame, fps = data
            h,w = frame.shape[:2]
            ratio = min(screen.winfo_width()/w,screen.winfo_height()/h)
            view = cv2.resize(frame,(max(1,int(w*ratio)),max(1,int(h*ratio))))
            photo = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(view,cv2.COLOR_BGR2RGB)))
            screen.configure(image=photo,text='')
            screen.photo = photo
            status.configure(text=f'● 수신 중    {w} × {h}    {fps or "…"} fps    '+time.strftime('%H:%M:%S'),fg='#68e1bd')
        root.after(30,refresh)
    worker = threading.Thread(target=capture,daemon=True)
    worker.start()
    refresh()
    root.mainloop()
    stop.set()
    worker.join(timeout=1)


if __name__ == '__main__':
    try:
        main()
    except tk.TclError as e:
        sys.exit(f'화면 연결 실패: {e}')
