"""Object evidence on calibrated C920 chair regions. No person or colour class."""
from pathlib import Path
import cv2
import numpy as np
from arm_guard import shadow_only,edge_intrusions

PROFILE = Path(__file__).resolve().parents[1]/'presets/c920_objects.npz'
# In the 1024 x 576 C920 preview. Keep adjacent seat interiors disjoint.
REGIONS = {
    '1-1': (958,344,1010,402), '1-2': (764,226,800,283),
    '2-1': (198,445,262,512), '2-2': (193,264,295,346),
    '3-1': (582,363,653,431), '3-2': (662,367,702,418),
    '3-3': (536,253,573,287), '3-4': (578,256,618,318),
    '4-1': (411,72,437,105), '4-2': (821*8/15,134*8/15,879*8/15,165*8/15),
    '4-3': (444,149,475,199), '4-4': (515,158,549,212),
    '5-1': (631,82,663,129), '5-2': (597,41,623,67),
    '6-1': (167,91,197,131), '6-2': (171,52,198,77),
}


SIDE_CENTRES={key:((x+r)*.3125,(y+b)*.3125) for key,(x,y,r,b) in REGIONS.items()}


def patch(frame,box):
    x,y,w,h=box
    height,width=frame.shape[:2]
    roi=frame[round(y*height/576):round(h*height/576),
              round(x*width/1024):round(w*width/1024)]
    return cv2.GaussianBlur(cv2.resize(roi,(40,40),interpolation=cv2.INTER_AREA),(3,3),0)


def calibrate(frames,excluded,path):
    """Only pass manually reviewed frames. Excluded seats retain their Lab judge."""
    if not frames or not set(excluded)<=REGIONS.keys():
        raise ValueError('Check empty seat captures')
    np.savez_compressed(path,**{k:np.stack([patch(f,box) for f in frames])
                              for k,box in REGIONS.items() if k not in excluded})


def nearest_delta(current,poses):
    # Compare complete poses. Do not assemble a fictional empty seat pixel by pixel.
    def delta(ref):
        b,g,r=cv2.split(cv2.absdiff(ref,current))
        return cv2.max(cv2.max(b,g),r)
    best=None
    count=current.shape[0]*current.shape[1]+1
    for ref in poses:
        diff=delta(ref)
        n=cv2.countNonZero(cv2.inRange(diff,37,255))
        if n<count:
            count,best=n,diff
        if not count:
            break
    return best


def side_evidence(current,poses,delta=None):
    """Side-only recovery when the overhead robot mask covers the whole chair."""
    if delta is None:
        delta=nearest_delta(current,poses)
    core=delta[5:-5,5:-5]
    if delta.mean()<=12 and np.mean(delta>32)<.02 and np.max(core)<45:
        return 'AVAILABLE'
    # Reject foreground entering from the image border, even a thin cable.
    changed=(delta>32).astype(np.uint8)
    if np.any(changed[:2]) or np.any(changed[-2:]) or np.any(changed[:,:2]) or np.any(changed[:,-2:]):
        return None
    n,labels,stats,_=cv2.connectedComponentsWithStats(changed,8)
    if n<=1:
        return None
    i=1+np.argmax(stats[1:,cv2.CC_STAT_AREA])
    x,y,w,h,area=stats[i]
    if (area>=.12*changed.size and min(w,h)>=10 and area>=.55*w*h
            and np.count_nonzero(labels[12:28,12:28]==i)>=90
            and np.median(delta[labels==i])>=52):
        return 'OCCUPIED'
    return None


def visible_side_match(tile, reference, state, support):
    """Verify a previously clear crop outside a dark occluder entering from one edge."""
    change=cv2.absdiff(tile,reference).max(axis=2)
    dark=(cv2.cvtColor(tile,cv2.COLOR_BGR2GRAY)<88) & (change>32)
    # Mask the entire affected strip, including highlights, wheels and cables.
    for turn in range(4):
        mask=np.rot90(dark,turn)
        if mask[:3].mean()<.50:
            continue
        rows=np.flatnonzero(mask.sum(axis=1)>=10)
        edge=int(rows[-1])+1
        if edge<6 or edge>25 or mask[:edge].mean()<.45:
            continue
        diff=np.rot90(change,turn)
        # A sharp boundary leaves an extra row of usable seat surface. For a
        # deep overlap require an unbroken edge and inspect the first clear row
        # too, so a new object cannot be absorbed into the robot mask.
        sharp=(diff[edge-2:edge]>32).mean()>=.75 and diff[edge].max()<=24
        end=edge+(1 if sharp else 2)
        if end>22 and (not sharp or (diff[edge:]>24).any()):
            continue
        visible=diff[end:]
        if (visible>24).mean()>.015 or visible.max()>54:
            continue
        # Occupancy requires visible pixels of the original object itself.
        if state=='OCCUPIED':
            # Include the boundary row only if the entire row still matches
            # the pre-occlusion appearance within the camera noise margin.
            start=edge if sharp and diff[edge].max()<=10 else end
            core=np.rot90(support,turn)[start:]
            count=np.count_nonzero(core)
            if count>=70 and count>=.18*support.sum() and (core.sum(axis=1)>=8).sum()>=4:
                return state
        elif end<=22 or (end<=26 and diff[end:30,10:30].mean()<=10):
            return state
    return None


def evidence(current,poses,closest=None):
    if closest is None:
        closest=nearest_delta(current,poses)
    if cv2.countNonZero(cv2.inRange(closest,37,255))<=.07*closest.size:
        return 'AVAILABLE',None
    mask=cv2.morphologyEx((closest>36).astype(np.uint8),cv2.MORPH_OPEN,
                          np.ones((3,3),np.uint8))
    n,_,stats,_=cv2.connectedComponentsWithStats(mask,8)
    largest=max(stats[1:,cv2.CC_STAT_AREA],default=0)/mask.size
    fraction=cv2.countNonZero(mask)/mask.size
    if fraction<=.07:
        return 'AVAILABLE',None
    if fraction>.15 and shadow_only(current,poses):
        return 'AVAILABLE',None
    if largest>=.12:
        return 'OCCUPIED',None
    return 'UNKNOWN','OBJECT_UNCERTAIN'


def side_obstructed(tile):
    # Large dark region entering from an edge, rather than an isolated seat object.
    dark=(cv2.cvtColor(tile,cv2.COLOR_BGR2GRAY)<85).astype(np.uint8)
    if cv2.countNonZero(dark)<.30*dark.size:
        return False
    stats=cv2.connectedComponentsWithStats(dark,8)[2]
    return any(area>=.30*dark.size and (x==0 or y==0 or x+w==40 or y+h==40)
               for x,y,w,h,area in stats[1:])


class SeatObjects:
    def __init__(self,path=PROFILE):
        with np.load(path,allow_pickle=False) as data:
            self.poses={key:data[key] for key in data.files}

    def judge(self,key,frame):
        if key not in self.poses:
            return None
        return evidence(patch(frame,REGIONS[key]),self.poses[key])


class ObjectMonitor:
    """Register once per frame. Never interpret a missing view as a free seat."""
    def __init__(self):
        from camera_alignment import Alignment
        self.alignment=Alignment(PROFILE.with_name('c920_landmarks.npz'))
        self.objects=SeatObjects()
        self.calibration={}
        with np.load(PROFILE.with_name('side_confirmed.npz'),allow_pickle=False) as data:
            for name in data.files:
                label,key=name.split('_')
                if key not in REGIONS or label not in ('empty','occupied') or data[name].shape!=(40,40,3):
                    raise ValueError('Invalid C920 calibration')
                self.calibration[key]=('AVAILABLE' if label=='empty' else 'OCCUPIED',data[name])
        with np.load(PROFILE.with_name('side_shifted.npz'),allow_pickle=False) as data:
            self.shifted={k:data[k] for k in data.files}
        with np.load(PROFILE.parent/'lkzc/side_items.npz',allow_pickle=False) as data:
            self.item_refs={k:(data[k],tuple(map(int,data[k+'_origin'])))
                            for k in data.files if not k.endswith('_origin')}
        self.updated=None
        self.verified=None
        self.timers={}
        self.resume_empty={}
        self.clear_side={}
        self.history={}
        self.side_verified={}
        self.top_verified={}
        self.intrusions=set()
        self.aligned=None
        self.tiles={}
        self.deltas={}

    def visible_item(self,key):
        """Only accept the reviewed item itself, never an unchanged edge of a chair."""
        if key not in self.item_refs or self.aligned is None:
            return False
        ref,(x,y)=self.item_refs[key]
        h,w=ref.shape[:2]
        area=self.aligned[y-3:y+h+3,x-3:x+w+3]
        _,score,_,(u,v)=cv2.minMaxLoc(cv2.matchTemplate(area,ref,cv2.TM_CCOEFF_NORMED))
        if score<.93:
            return False
        # Suppress subpixel resampling noise on the registered object edges.
        observed=area[v:v+h,u:u+w]
        diff=cv2.absdiff(cv2.GaussianBlur(observed,(3,3),.9),cv2.GaussianBlur(ref,(3,3),.9))
        return max(cv2.mean(diff))<8 and cv2.countNonZero(
            cv2.inRange(diff,(0,0,0),(28,28,28)))>=.99*h*w

    def shifted_empty(self,key):
        """Search only the reviewed aisle between a side seat and its table."""
        ref=self.shifted.get(key)
        if ref is None or self.aligned is None:
            return False
        x,y=map(round,SIDE_CENTRES[key])
        region=self.aligned[max(0,y-52):y+50,max(0,x-120):x+30]
        _,score,_,(u,v)=cv2.minMaxLoc(cv2.matchTemplate(region,ref,cv2.TM_CCOEFF_NORMED))
        if score<.93:
            return False
        tile=region[v:v+len(ref),u:u+ref.shape[1]]
        delta=cv2.absdiff(tile,ref)
        return max(cv2.mean(delta))<9 and cv2.countNonZero(
            cv2.inRange(delta,(0,0,0),(28,28,28)))>=.995*tile.shape[0]*tile.shape[1]

    def direct_match(self,key,crop):
        if key not in self.calibration:
            return None
        state,ref=self.calibration[key]
        delta=cv2.absdiff(crop,ref)
        # A changed colour or a new compact object invalidates the reference.
        if max(cv2.mean(delta))>10 or cv2.countNonZero(
                cv2.inRange(delta,(0,0,0),(28,28,28)))<.99*crop.shape[0]*crop.shape[1]:
            return None
        return state

    def measure(self,frame,now):
        verify=self.verified is None or now-self.verified>(1 if self.alignment.offset is None else 15)
        preview=cv2.resize(frame,(640,360),interpolation=cv2.INTER_AREA)
        aligned=self.aligned=self.alignment.correct(preview,force=verify)
        if verify:
            self.verified=now
        if aligned is None:
            return {key:('UNKNOWN','CAMERA_ALIGNMENT') for key in REGIONS}
        H=self.alignment.matrix
        valid=None
        if self.alignment.offset:
            valid=cv2.warpPerspective(np.full((360,640),255,np.uint8),H,(640,360))
        # Low-detail obstructions can cover one part while landmarks still align.
        gray=cv2.cvtColor(aligned,cv2.COLOR_BGR2GRAY)
        edge=cv2.convertScaleAbs(cv2.Laplacian(gray,cv2.CV_16S))
        matches={}
        for key,box in REGIONS.items():
            x,y,r,b=[round(v*640/1024) for v in box]
            context=edge[max(y-18,0):b+18,max(x-18,0):r+18]
            if cv2.countNonZero(cv2.inRange(context,13,255))<.01*context.size:
                matches[key]=('UNKNOWN','NO_DETAIL')
                continue
            if valid is not None and patch(valid,box).min()<254:
                matches[key]=('UNKNOWN','OUT_OF_VIEW')
            else:
                self.tiles[key]=patch(aligned,box)
                refs=self.objects.poses.get(key)
                if refs is None:
                    matches[key]=('UNKNOWN','MISSING_REFERENCE')
                else:
                    self.deltas[key]=nearest_delta(self.tiles[key],refs)
                    matches[key]=evidence(self.tiles[key],refs,self.deltas[key])
        return matches

    def update(self,frame,now,blocked=(),verified_empty=(),overhead_hidden=(),top_check=None,top_intrusions=(),relocated=None):
        if self.updated is None or now-self.updated>2.5:
            self.timers.clear()
            self.resume_empty.clear()
            self.history.clear()
            self.clear_side.clear()
        self.updated=now
        self.aligned=None
        self.tiles.clear()
        self.deltas.clear()
        matches=self.measure(frame,now)
        self.side_verified={}
        self.partial_side=set()
        self.top_verified={}
        self.intrusions=set(top_intrusions)|edge_intrusions(self.aligned,SIDE_CENTRES)
        overhead_hidden=set(overhead_hidden)
        if self.aligned is not None:
            for key in blocked:
                if key not in self.intrusions and key in matches and self.visible_item(key):
                    self.side_verified[key]='OCCUPIED'
                    self.clear_side.pop(key,None)
                    matches[key]=('OCCUPIED',None)
            for key in overhead_hidden-self.side_verified.keys():
                if relocated and key in relocated and key not in blocked:
                    continue
                if key not in matches or key not in self.tiles:
                    continue
                crop=self.tiles[key]
                known=self.direct_match(key,crop)
                if not known and self.shifted_empty(key):
                    known='AVAILABLE'
                if known:
                    self.clear_side.pop(key,None)
                    self.side_verified[key]=known
                    matches[key]=(known,None)
                    continue
                old=self.clear_side.get(key)
                if key in blocked and old and 0<=now-old[0]<=12 and key not in self.intrusions:
                    recovered=visible_side_match(crop,*old[1:])
                    if recovered:
                        self.partial_side.add(key)
                        self.side_verified[key]=recovered
                        matches[key]=(recovered,None)
                        continue
                    self.clear_side.pop(key,None)
                if matches[key][1] or key not in blocked:
                    continue
                recovered=side_evidence(crop,self.objects.poses[key],self.deltas[key])
                if recovered and recovered==matches[key][0]:
                    self.side_verified[key]=recovered
        result={}
        for key,(match,reason) in matches.items():
            if key in self.intrusions or key not in self.tiles:
                self.clear_side.pop(key,None)
            # Resume only a recently confirmed vacancy after a brief visual dropout.
            # Never bridge a robot, arm, or positive object observation.
            if key in self.intrusions or key in blocked or match=='OCCUPIED':
                self.resume_empty.pop(key,None)
            if key in self.intrusions:
                self.timers.pop(key,None)
                self.side_verified.pop(key,None)
                result[key]='UNKNOWN'
                continue
            if relocated and key in relocated and key not in blocked:
                match,reason=relocated[key],None
                self.top_verified[key]=match
                if match=='OCCUPIED':
                    self.resume_empty.pop(key,None)
            elif top_check is not None and key not in blocked and key not in verified_empty and key not in self.side_verified:
                missing=reason in ('CAMERA_ALIGNMENT','OUT_OF_VIEW','NO_DETAIL')
                uncertain=reason=='OBJECT_UNCERTAIN'
                obstructed=key in self.tiles and match!='AVAILABLE' and side_obstructed(self.tiles[key])
                ambiguous=match=='OCCUPIED' and key in self.tiles and side_evidence(
                    self.tiles[key],self.objects.poses[key],self.deltas[key]) is None
                if missing or uncertain or obstructed or ambiguous:
                    verdict=top_check(key)
                    if verdict is not None:
                        self.top_verified[key]=verdict
                        match,reason=verdict,None
                        if verdict=='OCCUPIED':
                            self.resume_empty.pop(key,None)
                    elif obstructed or ambiguous:
                        match,reason='UNKNOWN','SIDE_OBSTRUCTED'
            if key in verified_empty and key not in blocked:
                match,reason='AVAILABLE',None
            if reason or (key in blocked and key not in self.side_verified):
                self.timers.pop(key,None)
                result[key]='UNKNOWN'
                continue
            if self.timers.get(key,(None,))[0]!=match:
                self.timers[key]=(match,now)
            delay=4 if match=='OCCUPIED' else 12
            if (match=='AVAILABLE' and key in self.resume_empty
                    and 0<=now-self.resume_empty[key]<=4):
                delay=.35
            result[key]=match if now-self.timers[key][1]>=delay else 'PENDING'
            if result[key]=='AVAILABLE' and key not in blocked:
                self.resume_empty[key]=now
            if result[key] in ('OCCUPIED','AVAILABLE'):
                self.history[key]=(result[key],now)
        # Never refresh a reference from a recovery or a hidden view.
        for key,tile in self.tiles.items():
            if key in blocked or key in overhead_hidden:
                continue
            self.clear_side.pop(key,None)
            state=result[key]
            if state not in ('AVAILABLE','OCCUPIED') or key in self.top_verified:
                continue
            delta=self.deltas[key]
            if state=='AVAILABLE':
                if cv2.mean(delta)[0]>12 or cv2.minMaxLoc(delta[5:-5,5:-5])[1]>=45:
                    continue
                if cv2.countNonZero(cv2.inRange(delta,33,255))>=.02*delta.size:
                    continue
                support=None
            elif side_evidence(tile,self.objects.poses[key],delta)==state:
                support=delta>32
            else:
                continue
            self.clear_side[key]=(now,tile,state,support)
        return result

    def last_known(self,now,blocked):
        return {key:state for key,(state,stamp) in self.history.items()
                if key in blocked and 0<=now-stamp<=30}


class LiveObjects(ObjectMonitor):
    """Opt-in C920 live judge. Existing Seat.observe owns the confirmation timers."""
    object_mode=True

    def prepare(self,frame,now):
        self.matches=self.measure(frame,now)

    def judge(self,seat,frame):
        key=seat.display_name.removeprefix('좌석 ')
        match,reason=self.matches.get(key,('UNKNOWN','MISSING_REFERENCE'))
        return dict(match=match,reason=reason,score=None,thresholds=None)
