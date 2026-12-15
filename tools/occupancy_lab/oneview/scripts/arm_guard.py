"""Conservative frame-edge intrusion and neutral illumination checks."""
import cv2
import numpy as np

OPEN=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(5,5))


def edge_intrusions(frame,points):
    """Detect a broad sleeve/arm-like region extending from a frame edge to a seat."""
    if frame is None:
        return set()
    small=cv2.resize(frame,(320,180),interpolation=cv2.INTER_AREA)
    hsv=cv2.cvtColor(small,cv2.COLOR_BGR2HSV)
    sleeve=cv2.inRange(hsv,(0,0,0),(179,255,68))
    warm=cv2.inRange(hsv,(0,85,70),(20,215,254))
    mask=cv2.morphologyEx(sleeve|warm,cv2.MORPH_OPEN,OPEN)
    result=set()
    for contour in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]:
        x,y,w,h=cv2.boundingRect(contour)
        if max(w,h)<55 or min(w,h)<10 or not 600<=cv2.contourArea(contour)<.40*mask.size:
            continue
        if min(x,y,320-x-w,180-y-h)>4:
            continue
        for key,(u,v) in points.items():
            if cv2.pointPolygonTest(contour,(u/2,v/2),True)>=-3:
                result.add(key)
    return result


def shadow_only(current,poses):
    """Require preserved texture and chroma under broad, smooth dimming."""
    gray=cv2.cvtColor(current,cv2.COLOR_BGR2GRAY)
    for ref in poses:
        base=cv2.cvtColor(ref,cv2.COLOR_BGR2GRAY)
        mean=cv2.mean(base)[0]
        gain=cv2.mean(gray)[0]/max(mean,1)
        if not .50<=gain<=.92 or cv2.meanStdDev(ref)[1].max()<7:
            continue
        ratio=cv2.divide(gray.astype(np.float32),np.maximum(base,1).astype(np.float32))
        smooth=cv2.GaussianBlur(ratio,(11,11),2.5)
        if smooth.min()<.40 or smooth.max()>1.09:
            continue
        expected=np.clip(ref*smooth[:,:,None],0,255).astype(np.uint8)
        residual=cv2.absdiff(expected,current)
        if cv2.countNonZero(cv2.inRange(residual,(0,0,0),(15,15,15)))>=.985*gray.size:
            return True
    return False
