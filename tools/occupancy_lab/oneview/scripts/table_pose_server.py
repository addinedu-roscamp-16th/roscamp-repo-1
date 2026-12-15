"""On-demand, read-only LKZC preview adapter. No second USB capture or database."""
import json
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from http.client import HTTPConnection, HTTPException

import cv2
import numpy as np

from table_pose import Tracker
from relocated_seats import RelocatedSeats
from concurrent.futures import ThreadPoolExecutor
from camera_alignment import Alignment, FILE
from seat_objects import ObjectMonitor, REGIONS
from occlusion_estimate import Continuity, GapReview
from arm_guard import edge_intrusions
from robot_overlap import CENTRES, OcclusionCheck, overhead_evidence, CeilingReferences, ChairFinder

PORT = 5185
ORIGINS = {'http://127.0.0.1:5173', 'http://localhost:5173'}



def preview(name,link):
    try:
        link.request('GET','/preview/'+name)
        response=link.getresponse()
        jpeg=response.read(1000000)
        if response.status!=200 or not jpeg:
            raise ValueError('Missing '+name)
    except (OSError,HTTPException,ValueError) as error:
        link.close()
        raise ValueError('Preview unavailable: '+name) from error
    frame=cv2.imdecode(np.frombuffer(jpeg,np.uint8),cv2.IMREAD_COLOR)
    if frame is None or frame.shape!=(360,640,3):
        raise ValueError('Invalid camera preview')
    return jpeg,frame


class SceneCheck:
    """Compare fresh previews to the last full analysis, never to a rolling image."""
    def __init__(self):
        self.last_pair=None
        self.stamp=0
        self.snapshot=None
        self.side_mask=np.zeros((180,320),np.uint8)
        for box in REGIONS.values():
            x,y,r,b=[round(v*320/1024) for v in box]
            self.side_mask[max(0,y-6):b+6,max(0,x-6):r+6]=255
        # Include the T1-1 aisle used to locate the shifted chair.
        self.side_mask[90:145,245:320]=255
        self.top_mask=np.zeros((180,320),np.uint8)
        self.top_mask[2:169,64:294]=255

    def unchanged(self,now,top,side):
        if self.snapshot is None or not 0<now-self.stamp<1.35:
            return False
        for im,base,mask in zip((top,side),self.last_pair,(self.top_mask,self.side_mask)):
            small=cv2.resize(im,(320,180),interpolation=cv2.INTER_AREA)
            delta=cv2.absdiff(small,base)
            changed=cv2.bitwise_not(cv2.inRange(delta,(0,0,0),(26,26,26)))
            if cv2.countNonZero(cv2.bitwise_and(mask,changed))>=6:
                return False
            # A whole-camera change must trigger registration even outside the seats.
            if cv2.countNonZero(changed)>600:
                return False
        return True

    def save(self,now,top,side,payload):
        self.snapshot=None
        states=payload.get('objects') or {}
        if (len(states)!=16 or payload.get('blocked')
                or any(s not in ('AVAILABLE','OCCUPIED') for s in states.values())):
            return
        top_ok=all(payload['tables']) and payload['camera_offset']==0
        side_ok=payload.get('side_aligned')
        if not (top_ok and (side_ok or payload.get('top_verified')==states)
                or side_ok and payload['camera_offset'] is None
                and payload.get('side_verified')==states):
            return
        self.last_pair=tuple(cv2.resize(im,(320,180),interpolation=cv2.INTER_AREA) for im in (top,side))
        self.snapshot=payload.copy()
        self.stamp=now


class Camera:
    def __init__(self):
        self.links={name:HTTPConnection('127.0.0.1',5174,timeout=.45) for name in ('C920','LKZC')}
        self.scene=SceneCheck()
        self.reader=ThreadPoolExecutor(max_workers=1,thread_name_prefix='C920')
        self.tracker = Tracker()
        self.alignment = Alignment()
        self.registered_at = 0
        self.objects = ObjectMonitor()
        self.relocated = RelocatedSeats(FILE.with_name("relocated.npz"))
        self.ceiling = CeilingReferences(FILE.with_name("occupied.npz"))
        self.continuity = Continuity()
        self.review = GapReview()
        with np.load(FILE.with_name('chairs.npz'),allow_pickle=False) as refs:
            self.occlusion = OcclusionCheck(dict(refs))
        self.last = 0
        self.cached = None

    def sample(self):
        now = time.monotonic()
        if self.cached and now-self.last < .2:
            return self.cached
        side=self.reader.submit(preview,'C920',self.links['C920'])
        jpeg,frame=preview('LKZC',self.links['LKZC'])
        start = time.perf_counter()
        seats_frame=None
        if self.scene.snapshot is not None:
            try:
                _,seats_frame=side.result()
            except (OSError,ValueError,cv2.error):
                self.scene.snapshot=None
            if seats_frame is not None and self.scene.unchanged(now,frame,seats_frame):
                payload=dict(self.scene.snapshot,ts=round(time.time()*1000),mode='recheck',
                             ms=round((time.perf_counter()-start)*1000,2),
                             pair_ms=round((time.monotonic()-now)*1000,2))
                self.last=now
                self.cached=(jpeg,json.dumps(payload,separators=(',',':')).encode())
                return self.cached
        start=time.perf_counter()
        verify = now-self.registered_at>(1 if self.alignment.offset is None else 15)
        aligned = self.alignment.correct(frame, force=verify)
        if verify:
            self.registered_at = now
        if aligned is None:
            poses, mode = [None]*6, 'unaligned'
            self.tracker = Tracker()
        else:
            poses, mode = self.tracker.update(aligned, force_full=now-self.last>3)
            if aligned is not frame:
                ok, image = cv2.imencode('.jpg',aligned,[cv2.IMWRITE_JPEG_QUALITY,85])
                if not ok:
                    raise ValueError('Invalid aligned frame')
                jpeg = image.tobytes()
        payload = dict(ts=round(time.time()*1000), mode=mode, camera_offset=self.alignment.offset,
                       ms=round((time.perf_counter()-start)*1000,2),
                       tables=[None if p is None else [round(v,1) for v in
                               (p.x,p.y,p.w,p.h,p.angle)] for p in poses])
        try:

            near,blocked,empty = self.occlusion.check(aligned,poses,now)
            payload['verified_empty'] = sorted(empty)
            finder=None
            exposed=[]
            def top_check(key):
                nonlocal finder
                if key in near:
                    return None
                if poses[int(key[0])-1] is not None and self.ceiling.matches(aligned,key):
                    return 'OCCUPIED'
                verdict=overhead_evidence(aligned,poses,self.occlusion.empty_tiles,key)
                if verdict or aligned is None or poses[int(key[0])-1] is None:
                    return verdict
                if finder is None:
                    finder=ChairFinder(aligned,poses)
                if finder.exposed(key):
                    exposed.append(key)
                    return 'AVAILABLE'
                return None
            if seats_frame is None:
                _,seats_frame=side.result()
            unavailable={k for k in REGIONS if poses[int(k[0])-1] is None}
            unavailable.update(self.occlusion.fully_hidden)
            # A chassis near one seat can flag its neighbour too. Only remove
            # that proximity warning if the entire neighbour is still visible.
            relocated=self.relocated.inspect(aligned,poses,self.occlusion.fully_hidden,seats_frame)
            paired=self.relocated.paired_vacancies(aligned,seats_frame,near,self.occlusion.fully_hidden)
            relocated.update(dict.fromkeys(paired,'AVAILABLE'))
            payload['paired_vacancies']=sorted(paired)
            visible_neighbours={k for k in near if relocated.get(k)=='AVAILABLE'
                                and k not in self.occlusion.fully_hidden}
            blocked=blocked-visible_neighbours
            payload['visible_neighbours']=sorted(visible_neighbours)
            payload['objects'] = self.objects.update(
                seats_frame,now,blocked,empty,
                unavailable,top_check,
                edge_intrusions(aligned,CENTRES),relocated)
            payload["relocated"]=sorted(relocated.keys()-self.objects.intrusions)
            payload['intrusions']=sorted(self.objects.intrusions)
            payload['chair_matches']=exposed
            payload['side_aligned'] = self.objects.aligned is not None
            payload['top_verified'] = self.objects.top_verified
            blocked=blocked.difference(self.objects.side_verified)
            payload['blocked'] = sorted(blocked) if aligned is not None else []
            payload['side_verified'] = self.objects.side_verified
            payload['partial_side'] = sorted(self.objects.partial_side)
            self.occlusion.remember(aligned,near,payload['objects'],now)
            eligible = self.occlusion.fully_hidden.difference(self.objects.intrusions) if self.objects.alignment.offset is not None else set()
            payload['estimates'] = self.continuity.update(now,payload['objects'],eligible)
            invalid=set(REGIONS) if aligned is None or not payload['side_aligned'] else self.objects.intrusions
            payload['gap_review']=self.review.update(now,payload['objects'],payload['estimates'],eligible,invalid)
            payload['last_known'] = self.objects.last_known(now,blocked)
        except (OSError, ValueError, cv2.error):
            self.continuity = Continuity()
            self.review = GapReview()
            self.objects.timers.clear()
            self.objects.resume_empty.clear()
            self.objects.history.clear()
            self.objects.clear_side.clear()
            self.occlusion.confirmed.clear()
            payload['objects'] = None
        self.scene.save(now,frame,seats_frame,payload)
        payload['pair_ms'] = round((time.monotonic()-now)*1000,2)
        self.last = now
        self.cached = (jpeg, json.dumps(payload,separators=(',',':')).encode())
        return self.cached


class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def do_GET(self):
        origin = self.headers.get('Origin')
        if origin and origin not in ORIGINS:
            return self.send_error(403)
        if self.path not in ('/frame','/poses'):
            return self.send_error(404)
        try:
            jpeg, meta = self.server.camera.sample()
        except (OSError, ValueError, cv2.error):
            return self.send_error(503, 'LKZC unavailable')
        image = self.path == '/frame'
        data = jpeg if image else meta
        self.send_response(200)
        if origin:
            self.send_header('Access-Control-Allow-Origin', origin)
        if image:
            self.send_header('Access-Control-Expose-Headers','X-Table-Poses')
            self.send_header('X-Table-Poses', meta.decode())
        self.send_header('Content-Type', 'image/jpeg' if image else 'application/json')
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)


if __name__ == '__main__':
    cv2.setNumThreads(1)
    with HTTPServer(('127.0.0.1',PORT), Handler) as server:
        server.camera = Camera()
        server.serve_forever()
