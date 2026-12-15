"""Conservative proximity gate in registered LKZC pixels, not robot identification."""
import cv2
import numpy as np

# Observed chair centres in the commissioned overhead view. Chairs are
# freestanding. Never translate these positions just because a table moved.
CENTRES={
    '1-1':(191,307),'1-2':(294,298),
    '2-1':(159,40),'2-2':(249,51),
    '3-1':(180,181),'3-2':(188,197),'3-3':(245,179),'3-4':(244,200),
    '4-1':(463,182),'4-2':(464,207),'4-3':(369,175),'4-4':(351,203),
    '5-1':(431,305),'5-2':(507,307),'6-1':(464,42),'6-2':(546,34),
}
CLOSE=np.ones((5,5),np.uint8)
OPEN=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(11,11))


def nearby_boxes(aligned):
    if aligned is None:
        return dict.fromkeys(CENTRES)
    gray=cv2.cvtColor(aligned,cv2.COLOR_BGR2GRAY)
    # Keep a compact dark chassis, remove its thin cable and floor markings.
    dark=cv2.inRange(gray,1,80)
    mask=cv2.morphologyEx(dark,cv2.MORPH_CLOSE,CLOSE)
    mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,OPEN)
    blocked={}
    for c in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]:
        x,y,w,h=cv2.boundingRect(c)
        if not (24<=min(w,h) and max(w,h)<=76 and 650<=cv2.contourArea(c)<=2800):
            continue
        if x==0 or y==0 or x+w==640 or y+h==360:
            continue
        for key,centre in CENTRES.items():
            if cv2.pointPolygonTest(c,centre,True)>=-24:
                blocked.setdefault(key,[]).append((x,y,w,h))
    return blocked


def blocked_seats(aligned):
    return set(nearby_boxes(aligned))


def visible_area(centre,boxes):
    # A robot may have a light top or holes in its dark silhouette.
    # Mask its entire bounding box plus a one-pixel registration margin.
    valid=np.ones((14,14),bool)
    cx,cy=centre
    for x,y,w,h in boxes:
        left,top=x-cx+7,y-cy+7
        right,bottom=left+w+1,top+h+1
        if right>0 and bottom>0:
            valid[max(0,top-1):bottom,max(0,left-1):right]=False
    return valid


def chair_tile(view,centre):
    x,y=centre
    return view[y-7:y+7,x-7:x+7]


def cross_check(view,poses,empty_tiles,confirmed=None,now=0,fully_hidden=None):
    """Only compare visible evidence. History alone cannot unblock a seat."""
    boxes=nearby_boxes(view)
    nearby=set(boxes)
    hidden=nearby.copy()
    empty=set()
    if view is None:
        return nearby,hidden,empty
    for key in nearby:
        centre=CENTRES[key]
        table=poses[int(key.split('-')[0])-1]
        if table is None or key not in empty_tiles:
            continue
        corners=cv2.boxPoints(((table.x,table.y),(table.w,table.h),table.angle))
        if cv2.pointPolygonTest(corners,centre,True)>-5:
            continue
        valid=visible_area(centre,boxes[key])
        if fully_hidden is not None and not valid.any():
            fully_hidden.add(key)
        # Require a substantial part of the chair, including its interior.
        if valid.mean()<.35 or valid[3:-3,3:-3].sum()<16:
            continue
        tile=chair_tile(view,centre)
        ref=empty_tiles[key]
        delta=cv2.absdiff(tile,ref).max(axis=2)[valid]
        previous=(confirmed or {}).get(key)
        if np.mean(delta<=26)>=.92 and np.max(delta)<95:
            # A previously visible object could now be entirely behind the robot.
            if previous is not None and now-previous[1]<=30:
                support=cv2.absdiff(previous[0],ref).max(axis=2)>40
                if (support & valid).sum()<16:
                    continue
            empty.add(key)
            hidden.discard(key)
        elif previous is not None and 0<=now-previous[1]<=30:
            old=previous[0]
            support=(cv2.absdiff(old,ref).max(axis=2)>40) & valid
            diff=cv2.absdiff(tile,old).max(axis=2)
            if support.sum()>=16 and np.mean(diff[support]<=18)>=.94 and np.mean(diff[valid]<=18)>=.94:
                hidden.discard(key)
    return nearby,hidden,empty


class OcclusionCheck:
    """Remember a verified occupied appearance only from an unobstructed view."""
    def __init__(self,empty_tiles):
        self.empty_tiles=empty_tiles
        self.confirmed={}
        self.last=None
        self.fully_hidden=set()

    def check(self,view,poses,now):
        if self.last is None or now-self.last>2.5 or view is None:
            self.confirmed.clear()
        self.last=now
        self.fully_hidden.clear()
        return cross_check(view,poses,self.empty_tiles,self.confirmed,now,self.fully_hidden)

    def remember(self,view,nearby,results,now):
        for key,state in results.items():
            if state=='AVAILABLE':
                self.confirmed.pop(key,None)
            if state!='OCCUPIED' or key in nearby or key not in self.empty_tiles or view is None:
                continue
            tile=chair_tile(view,CENTRES[key])
            delta=cv2.absdiff(tile,self.empty_tiles[key]).max(axis=2)
            if np.mean(delta>40)>.25:
                self.confirmed[key]=(tile.copy(),now)
            else:
                self.confirmed.pop(key,None)


def overhead_evidence(view,poses,empty_tiles,key):
    """Use a clear top view only when the side crop is obstructed."""
    if view is None or key not in empty_tiles:
        return None
    centre=CENTRES[key]
    table=poses[int(key.split('-')[0])-1]
    if table is None:
        return None
    corners=cv2.boxPoints(((table.x,table.y),(table.w,table.h),table.angle))
    if cv2.pointPolygonTest(corners,centre,True)>-3:
        return None
    tile=chair_tile(view,centre)
    if tile.shape!=(14,14,3) or np.any(tile.max(axis=2)==0):
        return None
    ref=empty_tiles[key]
    x,y=centre
    window=view[y-9:y+9,x-9:x+9]
    _,_,(left,top),_=cv2.minMaxLoc(cv2.matchTemplate(window,ref,cv2.TM_SQDIFF))
    delta=cv2.absdiff(window[top:top+14,left:left+14],ref).max(axis=2)
    if np.mean(delta<=27)>=.95 and delta.max()<65:
        return 'AVAILABLE'
    delta=cv2.absdiff(tile,ref).max(axis=2)
    # Require a compact object surrounded by visible chair on all sides.
    mask=(delta>40).astype(np.uint8)
    if np.any(mask[[0,-1],:]) or np.any(mask[:,[0,-1]]):
        return None
    n,labels,stats,_=cv2.connectedComponentsWithStats(mask,8)
    if n>1:
        i=1+np.argmax(stats[1:,cv2.CC_STAT_AREA])
        _,_,w,h,area=stats[i]
        if area>=40 and min(w,h)>=5 and area>=.55*w*h and (labels[4:10,4:10]==i).sum()>=18:
            return 'OCCUPIED'
    return None


class CeilingReferences:
    """Additional manually reviewed occupied samples with visible object detail."""
    def __init__(self,path):
        with np.load(path,allow_pickle=False) as data:
            self.items={k:(tuple(data[k+'_xy']),data[k]) for k in data.files if not k.endswith('_xy')}

    def matches(self,view,key):
        if view is None:
            return False
        return any(self._match(view,k) for k in self.items if k.split('@')[0]==key)

    def _match(self,view,key):
        if key not in self.items:
            return False
        (x,y),examples=self.items[key]
        _,h,w,_=examples.shape
        margin=14
        region=view[y-margin:y+h+margin,x-margin:x+w+margin]
        for ref in examples:
            # Never infer occupancy from a plain floor or tabletop.
            _,score,_,loc=cv2.minMaxLoc(cv2.matchTemplate(region,ref,cv2.TM_CCOEFF_NORMED))
            a,b=loc
            delta=cv2.absdiff(region[b:b+h,a:a+w],ref).max(2)
            if score>.84 and np.mean(delta)<26 and np.mean(delta>38)<.21:
                return True
        return False


class ChairFinder:
    """Local search for an exposed seat surface in the aligned ceiling image."""
    def __init__(self,view,poses):
        b,_,r=cv2.split(view)
        mask=cv2.inRange(view,(174,151,122),(255,255,255))
        mask &= cv2.inRange(cv2.subtract(b,r),12,60)
        for pose in poses:
            if pose is not None:
                box=((pose.x,pose.y),(pose.w+4,pose.h+4),pose.angle)
                cv2.fillConvexPoly(mask,np.int32(cv2.boxPoints(box)),0)
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        self.area=cv2.boxFilter(mask,cv2.CV_32F,(10,10),normalize=True)
        self.centres=[]
        self.pairs={}
        stats=cv2.connectedComponentsWithStats(mask,8)[2]
        for x,y,w,h,area in stats[1:].tolist():
            if y>=310:
                continue
            if 10<=w<=22 and 25<=h<=40 and area>=.5*w*h:
                # Connected vertical pair. Preserve the observed order of chairs.
                mid=(x+w//2,y+h//2)
                for a,b in [('3-3','3-4'),('4-1','4-2')]:
                    cx,cy=CENTRES[a]
                    if abs(mid[0]-cx)>30 or abs(mid[1]-cy-10)>22:
                        continue
                    for key,v in [(a,y+h//4),(b,y+3*h//4)]:
                        u=mid[0]
                        if self.area[v,u]>=.76*255:
                            self.pairs[key]=(u,v)
            if 9<=min(w,h) and max(w,h)<=21 and 85<=area<=310 and area>=.58*w*h:
                self.centres.append((x+w//2,y+h//2))

    def exposed(self,key):
        # Small connected patches are allowed to move farther. A broad white
        # patch must remain near the assigned chair and outside the tabletop.
        x,y=CENTRES[key]
        def belongs(u,v):
            d=(u-x)**2+(v-y)**2
            return all(d+36<(u-a)**2+(v-b)**2 for k,(a,b) in CENTRES.items() if k!=key)
        if key in self.pairs or self.area[y,x]>=.89*255:
            return True
        candidates=[(u,v) for u,v in self.centres if (u-x)**2+(v-y)**2<=36**2
                    and self.area[v,u]>=.76*255 and belongs(u,v)]
        if len(candidates)==1:
            return True
        nearby=self.area[y-11:y+12,x-11:x+12]
        _,peak,_,(i,j)=cv2.minMaxLoc(nearby)
        return peak>=.90*255 and belongs(x+i-11,y+j-11)
