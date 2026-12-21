"""LKZC tabletop poses in the 640x360 preview, image x right, y down."""
from dataclasses import dataclass
from math import hypot
from statistics import median

import cv2
import numpy as np

# Commissioning layout for the FryBot ceiling camera. Order is T1 ... T6.
# Each seed is (x, y, expected apparent width, height, orientation in degrees).
SEEDS = ((255,319,34,28,0), (192,36,48,47,-2), (220,153,44,40,32),
         (409,196,42,39,0), (466,320,35,28,0), (514,36,48,46,3))
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15,15))


def angle_delta(a, b):
    """Square tabletops have 90-degree rotational symmetry."""
    return (a - b + 45) % 90 - 45


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    w: float
    h: float
    angle: float

    def dist(self, other):
        return hypot(self.x - other.x, self.y - other.y)


def candidates(channel, left=0, top=0, kernel=KERNEL):
    # White tops are brighter in the blue channel than the wooden floor.
    # Require support at two thresholds so shadows/walls are less likely to win.
    groups = []
    for cutoff in (182, 185, 188, 191, 200, 210):
        mask = cv2.threshold(channel, cutoff, 255, cv2.THRESH_BINARY)[1]
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            (x,y),(w,h),a = cv2.minAreaRect(contour)
            if not (21 <= min(w,h) and max(w,h) <= 58 and 690 <= w*h <= 2900):
                continue
            if min(w,h)/max(w,h) < .64 or cv2.contourArea(contour) < .78*w*h:
                continue
            bx,by,bw,bh = cv2.boundingRect(contour)
            if bx == 0 or by == 0 or bx+bw >= mask.shape[1] or by+bh >= mask.shape[0]:
                continue
            p = Pose(x+left, y+top, max(w,h), min(w,h), angle_delta(a,0))
            group = next((g for g in groups if p.dist(g[0]) < 8), None)
            if group is None:
                groups.append([p])
            else:
                group.append(p)
    results = []
    for group in groups:
        if len(group) < 2:
            continue
        a = group[0].angle
        vals = [median(getattr(p, key) for p in group) for key in ('x','y','w','h')]
        angle = angle_delta(a + median(angle_delta(p.angle,a) for p in group),0)
        results.append(Pose(*vals, angle))
    return results


def has_change(current, previous):
    diff = cv2.absdiff(current,previous)
    return cv2.countNonZero(cv2.threshold(diff,18,255,cv2.THRESH_BINARY)[1]) >= 20


# T1 carries a dark central tag. A smaller kernel preserves its narrow rim.
SQUARE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25,25))
SEPARATE_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21,21))
TAGGED_KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9,9))


class Tracker:
    def __init__(self):
        self.last = [Pose(*s) for s in SEEDS]
        self.previous = None
        self.valid = [False]*6
        self.steps = 0

    def match(self, detections):
        # Match mutually unique neighbours. Never assign one blob to two IDs.
        choices = []
        for old in self.last:
            ranked = sorted((old.dist(p) + .6*abs(p.w-old.w), j)
                            for j,p in enumerate(detections)
                            if old.dist(p) < 125 and .63 < p.w/old.w < 1.52)
            if not ranked or (len(ranked)>1 and ranked[1][0]-ranked[0][0]<13):
                choices.append(None)
                continue
            choices.append(ranked[0])
        matched = []
        for choice in choices:
            if choice is None:
                matched.append(None)
                continue
            cost, j = choice
            competitors = [v for v in choices if v and v[1]==j]
            if len(competitors)>1 and sorted(competitors)[1][0]-min(competitors)[0]<13:
                matched.append(None)
            else:
                matched.append(detections[j] if min(competitors)[0]==cost else None)
        return matched

    def update(self, frame, force_full=False):
        if frame.shape != (360,640,3):
            raise ValueError('LKZC preview must be 640x360')
        channel = cv2.extractChannel(frame, 0)
        full = force_full or self.previous is None or self.steps % 15 == 0 or not all(self.valid)
        self.steps += 1
        small = cv2.resize(channel,(320,180),interpolation=cv2.INTER_AREA)
        found = []
        changed = 0
        if not full:
            for i,p in enumerate(self.last):
                x,y = round(p.x), round(p.y)
                l,t = max(0,x-54), max(0,y-54)
                area = np.s_[t:y+54,l:x+54]
                patch = np.s_[t//2:(y+54)//2,l//2:(x+54)//2]
                if not has_change(small[patch], self.previous[patch]):
                    found.append(p)
                    continue
                changed += 1
                kernel = TAGGED_KERNEL if i == 0 else KERNEL
                local = [q for q in candidates(channel[area],l,t,kernel) if p.dist(q)<24]
                if len(local)!=1:
                    full = True
                    break
                found.append(local[0])

            if any(p.dist(q)<45 for i,p in enumerate(found) for q in found[:i]):
                full = True
        if not full:
            for old, new in zip(self.last,found):
                if old is not new:
                    x, y = round(old.x/2),round(old.y/2)
                    region = np.s_[max(0,y-27):y+27,max(0,x-27):x+27]
                    self.previous[region] = small[region]
        else:
            detections = candidates(channel)
            x,y = map(round,(self.last[0].x,self.last[0].y))
            l,t = max(0,x-68),max(0,y-68)
            for q in candidates(channel[t:y+68,l:x+68],l,t,TAGGED_KERNEL):
                if q.dist(self.last[0]) < 38:
                    detections = [p for p in detections if p.dist(q)>10]
                    detections.append(q)
            found = self.match(detections)
            # A narrow attached chair can inflate the width without moving the centre.
            for i,p in enumerate(found):
                if not p or p.w<=1.30*self.last[i].w or p.w<=1.3*p.h:
                    continue
                x,y=round(p.x),round(p.y)
                l,t=max(0,x-54),max(0,y-54)
                square=[q for q in candidates(channel[t:y+54,l:x+54],l,t,SQUARE_KERNEL)
                        if p.dist(q)<12 and q.w/q.h<1.22]
                if len(square)==1:
                    detections[detections.index(p)]=square[0]
                    found[i]=square[0]
            # A chair touching a top may merge the contours. Retry only lost ROIs.
            def uncertain(old,new):
                return new is None or old.dist(new)>40 or new.h<.72*old.h
            if any(uncertain(old,new) for old,new in zip(self.last,found)):
                extra=[]
                for old,match in zip(self.last,found):
                    if not uncertain(old,match):
                        continue
                    x,y=round(old.x),round(old.y)
                    l,t=max(0,x-110),max(0,y-110)
                    for q in candidates(channel[t:y+110,l:x+110],l,t,SEPARATE_KERNEL):
                        if all(q.dist(p)>12 for p in detections+extra):
                            extra.append(q)
                if extra:
                    found=self.match(detections+extra)
            # Do not turn segmentation jitter into a rotation when the
            # pixels in the tabletop have not changed since the last fit.
            if self.previous is not None:
                for i,old in enumerate(self.last):
                    new = found[i]
                    if not self.valid[i] or new is None or old.dist(new) >= 6:
                        continue
                    x, y = round(old.x/2), round(old.y/2)
                    roi = np.s_[max(0,y-18):y+18,max(0,x-18):x+18]
                    if not has_change(small[roi],self.previous[roi]):
                        found[i] = old
            self.previous = small
        self.valid = [p is not None for p in found]
        for i,p in enumerate(found):
            if p:
                self.last[i] = p
        return found, ('full' if full else 'local' if changed else 'static')
