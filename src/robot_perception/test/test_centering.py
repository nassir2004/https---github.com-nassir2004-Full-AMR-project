from robot_perception.centering import Centering

def test_hysteresis():
    c=Centering()
    assert c.command('pair',.16,.25,1.5,True)==('centering',0.,-.25)
    assert c.command('pair',.10,.25,1.5,True)[0]=='centering'
    assert c.command('pair',.07,.25,1.5,True)[0]=='follow'
    assert c.command('pair',-.16,.25,1.5,True)==('centering',0.,.25)

def test_recovery_and_stop():
    c=Centering()
    for _ in range(10000):
        assert c.command('right_only',0,.25,1.5,True)==('right_only',0.,.25)
    assert c.command('left_only',0,.25,1.5,True)==('left_only',0.,-.25)
    assert c.command('lost',0,.25,1.5,True)==('stop',0.,0.)
    assert c.command('pair',.2,.25,1.5,False)==('stop',0.,0.)
