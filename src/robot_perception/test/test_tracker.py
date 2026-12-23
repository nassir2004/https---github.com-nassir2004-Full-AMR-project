import cv2
import numpy as np
from robot_perception.tracker import Tracker

def frame(offset=0, single=False):
    a=np.full((300,400,3),220,np.uint8)
    cv2.line(a,(70+offset,299),(155+offset,100),(0,0,0),8)
    if not single: cv2.line(a,(330+offset,299),(245+offset,100),(0,0,0),8)
    return a

def test_tracking():
    t=Tracker(); m,e,_=t.update(frame(),0); assert m=='pair' and abs(e)<.05
    m,e,_=t.update(frame(35),.1); assert m=='pair' and e>0
    m,e,_=t.update(frame(35,True),.2); assert m=='left_only'
    blank=np.full((300,400,3),220,np.uint8)
    assert t.update(blank,.3)[0]=='lost'
    assert t.update(blank,.8)[0]=='lost'

def test_blank_start():
    assert Tracker().update(np.full((300,400,3),220,np.uint8),0)[0]=='lost'


def test_offset_start():
    assert Tracker().update(frame(115),0)[0]=="pair"

def test_extended_single():
    t=Tracker(); assert t.update(frame(),0)[0]=="pair"
    assert t.update(frame(20,True),1.5)[0]=="left_only"
    assert t.update(frame(20,True),2000)[0]=="left_only"


def test_recovery():
    t=Tracker()
    assert t.update(frame(single=True),0)[0]=='left_only'
    right=cv2.flip(frame(single=True),1)
    assert Tracker().update(right,0)[0]=='right_only'
    assert t.update(frame(),10000)[0]=='pair'
    assert t.update(right,20000)[0]=='right_only'
    assert t.update(frame(),30000)[0]=='pair'
