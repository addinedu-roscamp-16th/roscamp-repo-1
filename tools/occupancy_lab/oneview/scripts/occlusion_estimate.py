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


class GapReview:
    """Compare confirmed endpoints. Never write an interpolated state into live seats."""
    def __init__(self):
        self.gaps={}
        self.recent={}

    def update(self,now,states,estimates,occluded,invalid=()):
        self.recent={k:v for k,v in self.recent.items()
                     if k in states and 0<=now-v[0]<6 and k not in invalid}
        for key in list(self.gaps):
            if key not in states or key in invalid or not 0<now-self.gaps[key][2]<=2.5:
                self.gaps.pop(key)
        for key,value in states.items():
            if key in invalid:
                continue
            gap=self.gaps.get(key)
            if key in estimates and key in occluded and value=='UNKNOWN':
                self.recent.pop(key,None)
                state=estimates[key]['state']
                start=gap[1] if gap and gap[0]==state else now
                self.gaps[key]=(state,start,now,now)
            elif gap:
                state,start,_,last_hidden=gap
                self.gaps.pop(key)
                if key in occluded or now-last_hidden>15:
                    continue
                if value=='PENDING':
                    self.gaps[key]=(state,start,now,last_hidden)
                elif value in ('AVAILABLE','OCCUPIED'):
                    self.recent[key]=(now,dict(before=state,after=value,
                        same=state==value,elapsed_s=round(now-start,2)))
        return {k:v for k,(_,v) in self.recent.items()}
