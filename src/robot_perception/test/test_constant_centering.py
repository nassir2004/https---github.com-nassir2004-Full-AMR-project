from robot_perception.centering import ConstantCentering

def test_calibrated_center():
    c=ConstantCentering()
    for px in (-56.5,-55,-53.3,-65,-45):
        assert c.command('pair',px/200,.4,1.5,True)==('follow',.4,0.)

def test_steering():
    c=ConstantCentering()
    assert c.command('pair',0,.4,1.5,True)[2]<0
    assert c.command('pair',-.5,.4,1.5,True)[2]>0
    assert c.command('pair',1,.8,1.5,True)==('follow',.4,-1.)

def test_recovery_stop():
    c=ConstantCentering()
    assert c.command('right_only',0,.4,1.5,True)==('right_only',0.,.5)
    assert c.command('left_only',0,.4,1.5,True)==('left_only',0.,-.5)
    assert c.command('lost',0,.4,1.5,True)==('stop',0.,0.)
    assert c.command('pair',0,.4,1.5,False)==('stop',0.,0.)
