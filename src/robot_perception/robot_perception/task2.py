import time, math, json, uuid
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from .visual_follower import Follower, SETTINGS
from .tracker import Tracker
from .task2_logic import Mission

EXTRA = {
    'rotation_angle': (25.0, 10.0, 80.0),
    'diagonal_distance': (0.30, 0.10, 1.50),
    'trigger_distance': (0.55, 0.10, 2.0),
    'confirm_samples': (3, 1, 10),
    'rotation_speed': (1.2, 0.05, 1.5),
    'diagonal_speed': (0.4, 0.05, 0.40),
    'alignment_speed': (0.5, 0.05, 1.0),
    'alignment_error': (15.0, 1.0, 60.0),
    'alignment_frames': (3, 1, 10),
    'acquire_speed': (0.3, 0.05, 0.40),
}

class Task2(Follower):
    def __init__(self):
        super().__init__(task1=True)
        self.mission=Mission(); self.pose=None; self.odom_yaw=0.; self.maneuver_origin=None; self.maneuver_yaw=0.; self.odom_age=-1e9; self.range_age=-1e9
        self.remove_on_set_parameters_callback(self.tune)
        self.extra={}
        for name,(default,lo,hi) in EXTRA.items():
            self.extra[name]=self.declare_parameter(name,default).value
        self.apply_extra(self.extra)
        self.add_on_set_parameters_callback(self.tune)
        self.gyro_stamp=None; self.delta=0.; self.previous_rate=0.; self.fault=False; self.phase_started=time.monotonic()
        self.create_subscription(Odometry,'/odometry/filtered',self.odom,qos_profile_sensor_data)
        self.session=uuid.uuid4().hex; self.epoch=0; self.detection={}
        self.config_pub=self.create_publisher(String,'/ultrasonic/detection_config',10)
        self.create_subscription(String,'/ultrasonic/obstacle_status',self.range_cb,10)
    def apply_extra(self, values):
        for name,value in values.items():
            default,lo,hi=EXTRA[name]
            if type(value) is not type(default) or not math.isfinite(value) or not lo<=value<=hi:
                raise ValueError(name+' out of range')
        for name in ('rotation_angle','diagonal_distance','trigger_distance','confirm_samples','alignment_error','alignment_frames'):
            setattr(self.mission,name,values[name])
        self.mission.near=0
    def tune(self, params):
        changes={p.name:p.value for p in params if p.name in SETTINGS or p.name in EXTRA}
        if not changes: return SetParametersResult(successful=True)
        if self.enabled or self.mission.state in ('turn','cross','align','acquire'):
            return SetParametersResult(successful=False,reason='Stop motion outside maneuver before tuning')
        base={**self.settings,**{k:v for k,v in changes.items() if k in SETTINGS}}
        extra={**self.extra,**{k:v for k,v in changes.items() if k in EXTRA}}
        try:
            self.validate(base)
            self.apply_extra(extra)
        except ValueError as e: return SetParametersResult(successful=False,reason=str(e))
        self.apply_settings(base); self.settings=base; self.extra=extra; self.epoch+=1
        return SetParametersResult(successful=True)
    def odom(self,msg):
        p=msg.pose.pose.position
        if math.isfinite(p.x) and math.isfinite(p.y):
            self.pose=(p.x,p.y); self.odom_age=time.monotonic()
            q=msg.pose.pose.orientation
            self.odom_yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    def range_cb(self,msg):
        d=json.loads(msg.data)
        if d.get('session')==self.session and d.get('epoch')==self.epoch:
            self.range_age=time.monotonic(); self.detection=d
    def on_imu(self,msg):
        now=time.monotonic(); rate=msg.angular_velocity.z
        if not math.isfinite(rate): return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if self.gyro_stamp is not None and self.enabled and self.mission.state in ('turn','cross','align','acquire'):
            dt=stamp-self.gyro_stamp
            if 0<dt<=.2: self.delta+=.5*(rate+self.previous_rate)*dt
            elif dt<0 or dt>.2:
                if self.mission.state=='turn': self.fault=True
            elif dt==0: return
        self.gyro_stamp=stamp; self.previous_rate=rate; self.imu=now
    def enable(self,msg):
        if self.enabled!=msg.data: self.epoch+=1
        super().enable(msg)
        if not msg.data:
            self.mission.near=0
            if self.mission.state in ('turn','cross','align','acquire'): self.fault=True
    def tick(self):
        now=time.monotonic(); m=self.mission; cmd=Twist(); old=m.state
        active=self.enabled and self.speed>0 and not self.fault and (old in ('follow','turn','cross') or now-self.last<.5) and now-self.imu<.8 and now-self.odom_age<.5
        self.config_pub.publish(String(data=json.dumps(dict(session=self.session,epoch=self.epoch,enabled=self.enabled,state=old,switches=m.switches,trigger=m.trigger_distance,samples=m.confirm_samples))))
        d=self.detection
        ready=now-self.range_age<.3 and d.get('epoch')==self.epoch and d.get('fresh',False)
        m.near=m.confirm_samples if ready and d.get('detected') else 0
        # A confirmed maneuver owns rotation; detector handshake only gates translation/follow.
        if old=='follow': active=active and ready
        # A close reading must not interrupt a confirmed rotation; forward commands are gated below.
        # Pause forward travel during confirmation or when a previous obstacle has not cleared.
        hold=old=='follow' and m.switches<2 and ready and (not d.get('armed') or (d.get('near',0)>0 and not d.get('detected')))
        # While waiting for clearance, allow travel only when the current range is above trigger.
        if hold and not d.get('armed') and d.get('distance') is not None and d['distance']>m.trigger_distance: hold=False
        if not active and self.enabled and old in ('turn','cross','align','acquire') and (now-self.imu>=.8 or now-self.odom_age>=.5): self.fault=True
        # No permanent fault for visual reacquisition delay.
        lateral=0.
        if self.maneuver_origin is not None and self.pose is not None:
            dx=self.pose[0]-self.maneuver_origin[0]; dy=self.pose[1]-self.maneuver_origin[1]
            lateral=m.direction*(-math.sin(self.maneuver_yaw)*dx+math.cos(self.maneuver_yaw)*dy)
        if active:
            pair_ready=old in ('align','acquire') and self.mode=='pair' and now-self.last<.5
            s=m.step(self.pose,self.delta,pair_ready,self.last,d.get('distance'),self.mode)
            if s!=old:
                # Keep the detector epoch stable inside a confirmed maneuver.
                if s=='follow': self.epoch+=1
                if old not in ('align','acquire'): self.phase_started=now
                self.delta=0.; self.centering.reset()
                if s=='turn':
                    self.maneuver_origin=self.pose; self.maneuver_yaw=self.odom_yaw
                if s=='align' and old=='cross':
                    self.tracker=Tracker(); self.apply_settings(self.settings); self.mode='lost'
            if s=='turn':
                cmd.angular.z=self.extra['rotation_speed']*m.direction
            elif s in ('align','acquire'):
                if self.mode=='right_only': cmd.angular.z=self.extra['alignment_speed']
                elif self.mode=='left_only': cmd.angular.z=-self.extra['alignment_speed']
                elif self.mode=='pair':
                    pass  # Hold still while confirming distinct fresh pair frames.
                elif self.mode=='lost' and now-self.last<.5:
                    cmd.angular.z=-m.direction*self.extra['alignment_speed']
            elif s=='cross': cmd.linear.x=self.extra['diagonal_speed']
            elif s=='follow' and old=='follow' and not hold and now-self.last<.5:
                _,cmd.linear.x,cmd.angular.z=self.centering.command(self.mode,self.error,self.speed,self.gain,True)
        self.delta=0.
        if active and s!=old:
            cmd=Twist()
        if cmd.linear.x>0 and (not ready or d.get('emergency')):
            cmd=Twist()
        self.pub.publish(cmd)
        self.tuning_status.publish(String(data=json.dumps({**self.settings,**self.extra})))
        turn_direction = 1 if cmd.angular.z>0 and m.state in ('turn','align','acquire') else -1 if cmd.angular.z<0 and m.state in ('turn','align','acquire') else 0
        direction_label = 'CCW_LEFT' if turn_direction>0 else 'CW_RIGHT' if turn_direction<0 else 'NONE'
        signed_target = f'{turn_direction*m.rotation_angle:.1f}' if m.state=='turn' else 'visual' if m.state in ('align','acquire') else '0.0'
        self.status.publish(String(data=f'task2 state={m.state} switches={m.switches} mode={self.mode} error={self.error:.3f} error_px={self.error*200:.1f} corrected_px={self.error*200+self.centering.offset_px:.1f} speed_set={self.speed:.2f} angle_deg={math.degrees(m.angle):.1f} target_angle={m.rotation_angle:.1f} turn_direction={direction_label} signed_target_deg={signed_target} heading_error_deg={math.degrees(m.heading):.1f} lateral_m={lateral:.3f} alignment_frames={m.visual_count}/{m.alignment_frames} travel_m={m.travel:.3f} target_m={m.diagonal_distance:.3f} near_samples={m.near} v={cmd.linear.x:.3f} w={cmd.angular.z:.3f} fault={self.fault} enabled={self.enabled} detector_ready={ready} imu_age={now-self.imu:.3f} odom_age={now-self.odom_age:.3f}'))

def main():
    rclpy.init(); node=Task2()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.pub.publish(Twist())
        node.destroy_node(); rclpy.try_shutdown()
