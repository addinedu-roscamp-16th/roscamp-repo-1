"""Bounded continuity estimates for display. Never replace current observations."""
class Continuity:
    def __init__(self):
        self.tracks={}
        self.last=None

    def update(self,now,results,occluded):
        if self.last is None or not 0<now-self.last<=2.5:
            self.tracks.clear()
        self.last=now
        estimates={}
        for key in list(self.tracks):
            if key not in results:
                del self.tracks[key]
        for key,value in results.items():
            old=self.tracks.get(key)
            if value in ('AVAILABLE','OCCUPIED'):
                since=old[1] if old and old[0]==value and not old[3] else now
                self.tracks[key]=(value,since,now,False)
            elif value=='UNKNOWN' and key in occluded and old:
                state,since,last,_=old
                age=now-last
                if last-since>=1 and age<=12:
                    self.tracks[key]=(state,since,last,True)
                    estimates[key]=dict(state=state,age_s=round(age,2))
                else:
                    self.tracks.pop(key,None)
            else:
                self.tracks.pop(key,None)
        return estimates
