import math
from robot_perception.task2_logic import Mission

def test_two_switches():
    m=Mission(); p=(0,0)
    for sign in (1,-1):
        for r in (-1,4,.51): m.obstacle(r)
        assert m.step(p,0,True)=='follow'
        for _ in range(3): m.obstacle(.5)
        assert m.step(p,0,True)=='turn' and m.direction==sign
        assert m.step(p,sign*math.radians(30),False)=='turn'
        assert m.step(p,sign*math.radians(16),False)=='cross'
        assert m.step((.59,0),0,False)=='cross'
        assert m.step((.61,0),0,False)=='align'
        assert m.step((.61,0),-sign*math.radians(46),False)=='acquire'
        assert m.step(p,0,False)=='acquire'
        assert m.step(p,0,True)=='follow'
    for _ in range(5): m.obstacle(.1)
    assert m.step(p,0,True)=='follow' and m.switches==2
