import math

class Mission:
    def __init__(self):
        self.state='follow'; self.switches=0; self.direction=1
        self.angle=0.; self.origin=None; self.near=0
        self.heading=0.; self.visual_count=0; self.last_frame=None; self.alignment_frames=3; self.alignment_error=15.
        self.rotation_angle=45.; self.diagonal_distance=.60; self.trigger_distance=.50; self.confirm_samples=3; self.travel=0.
    def obstacle(self, distance):
        if self.state=='follow' and self.switches<2:
            self.near=self.near+1 if math.isfinite(distance) and 0<distance<=self.trigger_distance else 0
    def step(self, pose, yaw_delta, pair_ready, frame_id=None, distance=None, mode=None):
        s=self.state
        if s in ('turn','cross','align','acquire'): self.heading+=yaw_delta
        if s in ('align','acquire') and frame_id is not None and frame_id!=self.last_frame:
            self.last_frame=frame_id
            self.visual_count=self.visual_count+1 if pair_ready else 0
        if (not pair_ready) and s in ('align','acquire'): self.visual_count=0
        if s=='follow' and self.switches<2 and self.near>=self.confirm_samples:
            self.direction=1 if self.switches==0 else -1
            self.state='turn'; self.origin=pose; self.angle=0.; self.heading=0.; self.near=0; self.visual_count=0; self.last_frame=None
        elif s=='turn':
            self.angle+=yaw_delta
            if self.direction*self.angle>=math.radians(self.rotation_angle):
                self.state='cross'; self.origin=pose; self.travel=0.
        elif s=='cross' and pose is not None and self.origin is not None:
            self.travel=math.hypot(pose[0]-self.origin[0],pose[1]-self.origin[1])
            if self.travel>=self.diagonal_distance:
                self.state='align'; self.angle=0.; self.visual_count=0; self.last_frame=frame_id
        elif s=='align':
            self.angle+=yaw_delta
            if self.visual_count>=self.alignment_frames:
                self.state='follow'; self.switches+=1; self.near=0
        elif s=='acquire':
            self.angle+=yaw_delta
            if self.visual_count>=self.alignment_frames:
                self.state='follow'; self.switches+=1; self.near=0
            elif mode!='pair':
                self.state='align'; self.visual_count=0
        return self.state
