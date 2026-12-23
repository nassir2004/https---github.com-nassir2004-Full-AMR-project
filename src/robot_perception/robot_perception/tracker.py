import cv2
import numpy as np

class Tracker:
    def __init__(self):
        self.prev = None
        self.width = None
        self.error = 0.
        self.offset_px = 0.
        self.threshold_scale = 0.55
        self.threshold_min = 55
        self.threshold_max = 115
        self.canny_low = 50
        self.canny_high = 150
        self.hough_votes = 22
        self.min_length = 30
        self.max_gap = 30
        self.near_weight = 0.65
        self.smooth_alpha = 0.45
        self.blur_size = 5
        self.threshold_percentile = 65

    def update(self, frame, now):
        im = cv2.resize(frame, (400,300))
        gray = cv2.GaussianBlur(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY),(self.blur_size,self.blur_size),0)
        # Keep the familiar threshold, adapt gently to lighting.
        threshold = int(np.clip(np.percentile(gray,self.threshold_percentile)*self.threshold_scale,self.threshold_min,self.threshold_max))
        mask = cv2.threshold(gray,threshold,255,cv2.THRESH_BINARY_INV)[1]
        edges = cv2.Canny(mask,self.canny_low,self.canny_high)
        lines = cv2.HoughLinesP(edges,1,np.pi/180,self.hough_votes,minLineLength=self.min_length,maxLineGap=self.max_gap)
        candidates=[]
        for x,y,X,Y in ([] if lines is None else lines.reshape(-1,4)):
            if abs(Y-y)<15: continue
            a=(X-x)/(Y-y); b=x-a*y
            near=a*260+b; far=a*180+b
            if not (-120<near<520 and -120<far<520): continue
            if max(y,Y)<165: continue
            candidates.append((near,far,float(np.hypot(X-x,Y-y))))
        groups=[]
        for n,f,w in sorted(candidates):
            if groups and abs(n-groups[-1][0])<14 and abs(f-groups[-1][1])<22:
                N,F,W=groups[-1]; groups[-1]=((N*W+n*w)/(W+w),(F*W+f*w)/(W+w),W+w)
            else: groups.append((n,f,w))
        target=self.prev if self.prev is not None else (200.,200.)
        pairs=[]
        for i,l in enumerate(groups):
            for r in groups[i+1:]:
                width=r[0]-l[0]; fw=r[1]-l[1]
                if width<30 or fw<10: continue # distinct, noncrossing boundaries only
                center=((l[0]+r[0])/2,(l[1]+r[1])/2)
                if self.prev is None and not l[0]<200<r[0]:
                    if abs(center[0]-200)>125 or l[2]+r[2]<100: continue
                score=abs(center[0]-target[0])+0.6*abs(center[1]-target[1])-0.10*min(l[2]+r[2],350)
                if self.width is not None: score+=0.5*abs(width-self.width[0])+0.3*abs(fw-self.width[1])
                pairs.append((score,l,r,center,width,fw))
        mode='lost'; center=None
        if pairs:
            _,l,r,center,w,fw=min(pairs,key=lambda p:p[0]); self.width=(w,fw) if self.width is None else tuple(.85*a+.15*b for a,b in zip(self.width,(w,fw)))
            mode='pair'
        elif groups:
            n,f,w=max(groups,key=lambda g:g[2])
            if self.width is not None and self.prev is not None:
                left=self.prev[0]-self.width[0]/2
                right=self.prev[0]+self.width[0]/2
                mode='left_only' if abs(n-left)<abs(n-right) else 'right_only'
            else:
                mode='right_only' if n>=200 else 'left_only'
            cv2.line(im,(int(n),260),(int(f),180),(0,165,255),3)
        if center is not None:
            self.prev=center
            e=(self.near_weight*center[0]+(1-self.near_weight)*center[1]-200)/200
            self.error=(1-self.smooth_alpha)*self.error+self.smooth_alpha*e
            cv2.line(im,(int(center[0]+self.offset_px),260),(int(center[1]+self.offset_px),180),(0,255,0),3)
        elif mode=='lost':
            self.prev=None; self.width=None; self.error=0.
        cv2.putText(im,mode,(10,25),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,0,255),2)
        return mode,self.error,im
