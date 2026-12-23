class Centering:
    def __init__(self):
        self.turning = False

    def reset(self):
        self.turning = False

    def command(self, mode, error, speed, gain, active):
        if not active or mode == 'lost':
            self.reset()
            return 'stop', 0., 0.
        if mode in ('right_only', 'left_only'):
            self.reset()
            return mode, 0., .25 if mode == 'right_only' else -.25
        if mode != 'pair':
            self.reset()
            return 'stop', 0., 0.
        pixels = 200 * error
        if abs(pixels) > 30:
            self.turning = True
        elif abs(pixels) < 15:
            self.turning = False
        if self.turning:
            return 'centering', 0., -.25 if pixels > 0 else .25
        return 'follow', min(max(speed, 0.), .25)*(1-.5*min(abs(error),1.)), max(-1.,min(1.,-gain*error))


class ConstantCentering:
    def __init__(self):
        self.offset_px=55.0
        self.deadband_px=10.0
        self.max_angular=1.0
        self.recovery_speed=0.5
        self.centering_speed=0.5
        self.centering_enabled=False
        self.centering_entry=30.0
        self.centering_exit=15.0
        self.turning=False

    def reset(self):
        self.turning=False

    def command(self, mode, error, speed, gain, active):
        if not active or mode == 'lost' or speed <= 0:
            self.reset()
            return 'stop', 0., 0.
        if mode in ('right_only','left_only'):
            self.reset()
            return mode, 0., min(self.recovery_speed,self.max_angular)*(1 if mode=='right_only' else -1)
        if mode != 'pair':
            self.reset()
            return 'stop', 0., 0.
        pixels=200*error+self.offset_px
        if not self.centering_enabled or abs(pixels)<=self.centering_exit:
            self.turning=False
        elif abs(pixels)>self.centering_entry:
            self.turning=True
        if self.turning:
            return 'centering',0.,min(self.centering_speed,self.max_angular)*(-1 if pixels>0 else 1)
        angular=0. if abs(pixels)<=self.deadband_px else -gain*pixels/200.
        v=min(max(speed,0.),0.65)
        # Nominal wheel-speed envelope: 250 RPM, radius .0325 m, track .293 m.
        limit=min(self.max_angular,max(0.,(0.85-v)*2/.293))
        return 'follow',v,max(-limit,min(limit,angular))
