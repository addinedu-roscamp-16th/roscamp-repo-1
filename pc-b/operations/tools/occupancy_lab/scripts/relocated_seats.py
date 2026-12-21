"""Match reviewed chair patches relative to each detected tabletop."""
import cv2
import numpy as np


class RelocatedSeats:
    def __init__(self,path):
        self.refs={}
        self.anchors={}
        self.side={}
        with np.load(path,allow_pickle=False) as data:
            for key in data.files:
                if '_' in key:
                    continue
                state='OCCUPIED' if data[key+'_occupied'].item() else 'AVAILABLE'
                if key+'_side' in data:
                    self.side[key]=(data[key+'_side'],tuple(map(int,data[key+'_origin'])))
                self.anchors[key]=tuple(map(int,data[key+"_anchor"]))
                self.refs[key]=(data[key],tuple(map(int,data[key+'_offset'])),state)

    def paired_vacancies(self,frame,side,near,hidden):
        """Require a clear secondary seat and a matching half of its overhead patch."""
        found=set()
        if frame is None or side is None:
            return found
        for key in self.side.keys() & (near-hidden):
            ref,_,state=self.refs[key]
            if state!='AVAILABLE':
                continue
            other,(sx,sy)=self.side[key]
            patch=side[sy:sy+len(other),sx:sx+other.shape[1]]
            if patch.shape!=other.shape:
                continue
            delta=cv2.absdiff(cv2.GaussianBlur(other,(3,3),.9),cv2.GaussianBlur(patch,(3,3),.9))
            if max(cv2.mean(delta))>7 or (delta.max(axis=2)>28).mean()>.006:
                continue
            x,y=self.anchors[key]
            h,w=ref.shape[:2]
            diff=cv2.absdiff(frame[y:y+h,x:x+w],ref).max(axis=2)
            for half in (diff[:h//2],diff[h-h//2:],diff[:,:w//2],diff[:,w-w//2:]):
                if half.max()<=30 and half.mean()<=9:
                    found.add(key)
                    break
        return found

    def inspect(self,frame,poses,exclude,side=None):
        found={}
        if frame is None:
            return found
        for key,(ref,(dx,dy),state) in self.refs.items():
            pose=poses[int(key.split('-')[0])-1]
            if key in exclude:
                continue
            # If a robot obscures the tabletop, require current evidence at
            # the commissioned chair itself. Do not synthesize a table pose.
            if pose is None:
                x,y=self.anchors[key]
            else:
                x,y=round(pose.x)+dx,round(pose.y)+dy
            h,w=ref.shape[:2]
            # A small search absorbs tracker jitter without jumping to another chair.
            # Occlusion of a tabletop shifts its fitted centre horizontally.
            # Keep the vertical window smaller than the gap between chair rows.
            left,top=max(0,x-11),max(0,y-5)
            area=frame[top:y+h+5,left:x+w+11]
            if area.shape[0]<h or area.shape[1]<w or x<0 or y<0:
                continue
            _,score,_,(u,v)=cv2.minMaxLoc(cv2.matchTemplate(area,ref,cv2.TM_CCOEFF_NORMED))
            if score<.89:
                continue
            diff=cv2.absdiff(area[v:v+h,u:u+w],ref)
            if max(cv2.mean(diff))>9 or cv2.countNonZero(cv2.inRange(
                    diff,(0,0,0),(30,30,30)))<.98*h*w:
                continue
            if key in self.side:
                if side is None:
                    continue
                other,(sx,sy)=self.side[key]
                patch=side[sy:sy+len(other),sx:sx+other.shape[1]]
                if patch.shape!=other.shape:
                    continue
                delta=cv2.absdiff(cv2.GaussianBlur(other,(3,3),.9),cv2.GaussianBlur(patch,(3,3),.9))
                if max(cv2.mean(delta))>8 or cv2.countNonZero(
                        cv2.inRange(delta,(0,0,0),(30,30,30)))<.99*other.shape[0]*other.shape[1]:
                    continue
            found[key]=state
        return found
