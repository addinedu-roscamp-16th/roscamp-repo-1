"""Local external-camera capture. Only the C920 feeds the seat classifier."""
import os
import time
import threading
from contextlib import contextmanager
from functools import partial
from pathlib import Path

import cv2
import uvicorn
from fastapi import HTTPException, Response
from starlette.middleware.trustedhost import TrustedHostMiddleware
from project_mode import SeatMonitor, camera_source, capture_frames, create_app
from camera_dashboard import CameraDashboard, dashboard_app, initialize_c920

cv2.setNumThreads(2)
root = Path('/data')


def c920_mode():
    # /dev/video10 is mapped exclusively from the Logitech C920 by-id link.
    cap = cv2.VideoCapture(10, cv2.CAP_V4L2)
    try:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        cap.set(cv2.CAP_PROP_FPS, 30)
        ok, frame = cap.read()
        if not ok:
            raise RuntimeError('No frame from C920')
        h, w = frame.shape[:2]
        return ('MJPG', w, h, cap.get(cv2.CAP_PROP_FPS) or 30)
    finally:
        cap.release()


mode = c920_mode()
size = mode[1:3]
target = root/'C920'/f'{size[0]}x{size[1]}'
initialize_c920(dict(name='Logitech C920', id='C920', mode={'actual': mode}), target)
seat = SeatMonitor(target, size, camera_id='C920')
ceiling = SeatMonitor('/tmp/ceiling', (1280,720), camera_id='LKZC')
streams = {'C920': seat, 'LKZC': ceiling}


def source(index):
    actual = mode if index == 10 else ('MJPG', 1280, 720, 30)
    return camera_source({'index': index, 'mode': {'actual': actual}})


@contextmanager
def capture():
    with capture_frames(seat, partial(source, 10)), capture_frames(ceiling, partial(source, 11)):
        yield


devices = {'C920': dict(info=dict(id='C920', name='Logitech C920', index=10, port='C920', size=size),
                        status=seat.status, capture=capture, editor=create_app(seat, partial(source, 10)))}
board = CameraDashboard(devices, root/'selection.json', Path('/tmp/seat-status.json'),
                        default_id='C920', seat_voting=True)
app = dashboard_app(board)
app.add_middleware(TrustedHostMiddleware, allowed_hosts=['127.0.0.1','localhost'])


@app.middleware('http')
async def local_only(request, call_next):
    if request.headers.get('sec-fetch-site') == 'cross-site':
        return Response(status_code=403)
    if request.method not in ('GET','HEAD') and request.headers.get('origin') not in (
            'http://127.0.0.1:5174','http://localhost:5174',None):
        return Response(status_code=403)
    response = await call_next(request)
    response.headers['Cache-Control'] = 'no-store'
    return response


@app.get('/streams')
def status():
    result = {}
    for name, stream in streams.items():
        with stream.lock:
            last = stream.last_frame_at
            now = time.monotonic()
            result[name] = dict(live=stream.live(now), width=stream.size[0], height=stream.size[1],
                                last_at=round(time.time() - (now-last), 3) if last else None,
                                seats=len(stream.seats) if name == 'C920' else None)
    return result


@app.get('/preview/{name}')
def preview(name: str):
    if name not in streams:
        raise HTTPException(404)
    stream = streams[name]
    with stream.lock:
        if not stream.live(time.monotonic()):
            raise HTTPException(503, 'No fresh frame')
        frame = stream.frame
    ok, jpg = cv2.imencode('.jpg', cv2.resize(frame, (640,360), interpolation=cv2.INTER_AREA),
                           [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise HTTPException(503)
    return Response(jpg.tobytes(), media_type='image/jpeg')


if __name__ == '__main__':
    uvicorn.run(app,host='127.0.0.1',port=5174,access_log=False)
