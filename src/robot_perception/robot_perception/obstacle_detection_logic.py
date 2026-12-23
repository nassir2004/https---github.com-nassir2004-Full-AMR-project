import math

class Detection:
    def __init__(self):
        self.config=None; self.stamp=None; self.last=-1e9; self.distance=None
        self.near=0; self.clear=0; self.latched=False; self.armed=False; self.duplicates=0; self.reason='waiting'; self.valid=False
    def configure(self,c):
        old=self.config; self.config=c
        if old is None or old['session']!=c['session'] or old['epoch']!=c['epoch']:
            self.near=self.clear=0; self.latched=False
            self.armed=c['switches']==0
            self.reason='reset'
        if not c['enabled'] or c['state']!='follow' or c['switches']>=2:
            self.near=self.clear=0; self.latched=False
    def sample(self,stamp,d,lo,hi,now):
        if self.stamp is not None and stamp<=self.stamp:
            self.duplicates+=1; return
        self.stamp=stamp
        if now-self.last>.8: self.near=self.clear=0; self.latched=False
        self.last=now; self.distance=d if math.isfinite(d) else None
        self.valid=math.isfinite(d) and lo<=d<=hi and d>0
        c=self.config
        if not self.valid:
            self.near=self.clear=0; self.reason='invalid'; return
        if not c or not c['enabled'] or c['state']!='follow' or c['switches']>=2: return
        if not self.armed:
            self.clear=self.clear+1 if d>c['trigger']+.15 else 0
            if self.clear>=c['samples']: self.armed=True; self.reason='rearmed'
            else: self.reason='waiting_clearance'
            return
        if self.latched: return
        self.near=self.near+1 if d<=c['trigger'] else 0
        self.reason='confirming' if self.near else 'above_trigger'
        if self.near>=c['samples']: self.latched=True; self.reason='confirmed'
    def status(self,now):
        c=self.config or {}; fresh=now-self.last<=.8 and self.valid
        if not fresh: self.near=self.clear=0; self.latched=False
        emergency=fresh and self.distance<=min(.25,c.get('trigger',.5))
        return dict(session=c.get('session'),epoch=c.get('epoch'),fresh=fresh,distance=self.distance,near=self.near,clear=self.clear,armed=self.armed,detected=self.latched and fresh,emergency=emergency,duplicates=self.duplicates,reason=self.reason if fresh else 'stale_or_invalid',trigger=c.get('trigger'),samples=c.get('samples'))

