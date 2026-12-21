"""Register the overhead preview to fixed room landmarks, independent of table IDs."""
from pathlib import Path
import cv2
import numpy as np

FILE = Path(__file__).resolve().parents[1]/'presets/lkzc/landmarks.npz'
CORNERS = np.float32([[0,0],[639,0],[639,359],[0,359]])
SIFT = cv2.SIFT_create(contrastThreshold=.018, edgeThreshold=14)


def features(gray, mask=None):
    points, desc = SIFT.detectAndCompute(gray, mask)
    return np.float32([p.pt for p in points]).reshape(-1,2), desc


def commission(frame, path=FILE):
    gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    mask=np.zeros_like(gray)
    # Fixed checkerboards, border and floor. Exclude movable tables and chairs.
    mask[10:310,42:617]=255
    for x,y,r in [(255,319,75),(192,36,72),(220,153,75),(409,196,80),
                  (466,320,76),(514,36,75)]:
        cv2.circle(mask,(x,y),r,0,-1)
    pts,desc=features(gray,mask)
    if len(pts)<30:
        raise ValueError('Insufficient room landmarks')
    for scale in (.72,.5):
        size=(round(640*scale),round(360*scale))
        small,extra=features(cv2.resize(gray,size,interpolation=cv2.INTER_AREA),cv2.resize(mask,size))
        pts=np.vstack([pts,(small+.5)/scale-.5])
        desc=np.vstack([desc,extra])
    np.savez_compressed(path,points=pts,descriptors=desc.astype(np.uint8))


class Alignment:
    def __init__(self,path=FILE):
        with np.load(path,allow_pickle=False) as data:
            self.points=data['points']
            self.desc=data['descriptors'].astype(np.float32)
        self.previous=self.matrix=None
        self.offset=None

    def estimate(self,gray):
        pts,desc=features(gray)
        if len(pts)<12:
            return None
        pairs=cv2.BFMatcher().knnMatch(self.desc,desc,k=2)
        good=[m for m,n in pairs if m.distance<.78*n.distance]
        if len(good)<10:
            return None
        src=pts[[m.trainIdx for m in good]]
        dst=self.points[[m.queryIdx for m in good]]
        H,keep=cv2.findHomography(src,dst,cv2.RANSAC,2.8)
        if H is None or not np.isfinite(H).all():
            return None
        anchors=dst[keep.ravel()==1]
        if len(anchors)<10 or len(anchors)<.40*len(dst) or cv2.contourArea(cv2.convexHull(anchors))<48000:
            return None
        quad=cv2.perspectiveTransform(CORNERS[None],H)[0]
        if not cv2.isContourConvex(quad) or not 100000<cv2.contourArea(quad,oriented=True)<1250000:
            return None
        offset=float(np.linalg.norm(quad-CORNERS,axis=1).max())
        return np.eye(3) if offset<2 else H

    def correct(self, frame, force=False):
        if frame.shape!=(360,640,3):
            raise ValueError('Expected 640x360')
        gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        tiny=cv2.resize(gray,(160,90),interpolation=cv2.INTER_AREA)
        # A fully covered lens has no usable anchors. Retry immediately on recovery.
        if (cv2.meanStdDev(tiny)[1][0,0] < 6 or
                cv2.countNonZero(cv2.inRange(cv2.convertScaleAbs(
                    cv2.Laplacian(tiny,cv2.CV_16S)),35,255))<120):
            self.previous=self.matrix=self.offset=None
            return None
        # Keep a fixed comparison image so slow camera drift accumulates.
        # Re-extract features only on spatially distributed change.
        changed = None if self.previous is None else cv2.absdiff(self.previous,tiny)>16
        if changed is not None:
            counts=changed.reshape(3,30,4,40).sum(axis=(1,3))
            drift=np.count_nonzero(counts>18)>=5 or np.count_nonzero(changed)>950
        if changed is None or drift or (force and (self.matrix is None or np.count_nonzero(changed)>65)):
            self.matrix=self.estimate(gray)
            self.previous=tiny
        if self.matrix is None:
            self.offset=None
            return None
        projected=cv2.perspectiveTransform(CORNERS[None],self.matrix)[0]
        self.offset=round(float(np.linalg.norm(projected-CORNERS,axis=1).max()),1)
        if not self.offset:
            return frame
        return cv2.warpPerspective(frame,self.matrix,(640,360))
