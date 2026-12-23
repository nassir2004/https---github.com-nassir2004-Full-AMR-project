import time, math, json
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String
from cv_bridge import CvBridge
from .tracker import Tracker
from .centering import Centering, ConstantCentering

SETTINGS={'speed': (0.4, 0.0, 0.65, 'self', 'speed'), 'steering_gain': (1.5, 0.0, 5.0, 'self', 'gain'), 'center_offset_px': (55.0, -100.0, 100.0, 'centering', 'offset_px'), 'deadband_px': (10.0, 0.0, 30.0, 'centering', 'deadband_px'), 'max_angular': (1.0, 0.0, 2.0, 'centering', 'max_angular'), 'recovery_speed': (0.5, 0.0, 1.0, 'centering', 'recovery_speed'), 'centering_speed': (0.5, 0.0, 1.0, 'centering', 'centering_speed'), 'centering_enabled': (False, None, None, 'centering', 'centering_enabled'), 'centering_entry': (30.0, 1.0, 150.0, 'centering', 'centering_entry'), 'centering_exit': (15.0, 0.0, 149.0, 'centering', 'centering_exit'), 'threshold_scale': (0.55, 0.1, 1.0, 'tracker', 'threshold_scale'), 'threshold_min': (55, 0, 254, 'tracker', 'threshold_min'), 'threshold_max': (115, 1, 255, 'tracker', 'threshold_max'), 'canny_low': (50, 0, 254, 'tracker', 'canny_low'), 'canny_high': (150, 1, 255, 'tracker', 'canny_high'), 'hough_votes': (22, 1, 100, 'tracker', 'hough_votes'), 'min_length': (30, 5, 200, 'tracker', 'min_length'), 'max_gap': (30, 0, 100, 'tracker', 'max_gap'), 'near_weight': (0.65, 0.0, 1.0, 'tracker', 'near_weight'), 'smooth_alpha': (0.45, 0.05, 1.0, 'tracker', 'smooth_alpha'), 'blur_size': (5, 1, 15, 'tracker', 'blur_size'), 'threshold_percentile': (65, 1, 99, 'tracker', 'threshold_percentile')}

class Follower(Node):
    def __init__(self, task1=False):
        super().__init__('visual_follower')
        self.speed=float(self.declare_parameter('speed',0.4 if task1 else 0.25).value)
        self.gain=float(self.declare_parameter('steering_gain',1.5).value)
        self.centering=ConstantCentering() if task1 else Centering(); self.tracker=Tracker(); self.bridge=CvBridge(); self.mode='lost'; self.error=0.; self.last=-1e9; self.imu=-1e9; self.enabled=False
        self.task1=task1
        if task1:
            self.settings={}
            for name,(default,lo,hi,target,attr) in SETTINGS.items():
                self.settings[name]=self.get_parameter(name).value if self.has_parameter(name) else self.declare_parameter(name,default).value
            self.validate(self.settings)
            self.apply_settings(self.settings)
            self.add_on_set_parameters_callback(self.tune)
        self.pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.debug=self.create_publisher(Image,'/lane/debug_image',qos_profile_sensor_data)
        self.status=self.create_publisher(String,'/lane/status',10)
        self.tuning_status=self.create_publisher(String,'/lane/tuning',10) if task1 else None
        self.create_subscription(Image,'/camera/image_raw',self.frame,qos_profile_sensor_data)
        self.create_subscription(Imu,'/imu/data_raw',self.on_imu,qos_profile_sensor_data)
        self.create_subscription(Bool,'/lane/enable',self.enable,10)
        self.create_timer(.05,self.tick)
    def validate(self, values):
        for name,value in values.items():
            default,lo,hi,_,_=SETTINGS[name]
            if type(value) is not type(default) or (lo is not None and (not math.isfinite(value) or not lo<=value<=hi)):
                raise ValueError(name+' out of range or wrong type')
        if values['centering_exit']>=values['centering_entry']: raise ValueError('Centering exit must be below entry')
        if values['threshold_min']>=values['threshold_max']: raise ValueError('Threshold min must be below max')
        if values['canny_low']>=values['canny_high']: raise ValueError('Canny low must be below high')
        if values['blur_size']%2!=1: raise ValueError('Gaussian kernel must be odd')
    def apply_settings(self, values):
        for name,value in values.items():
            _,_,_,target,attr=SETTINGS[name]
            setattr(self if target=='self' else getattr(self,target),attr,value)
        self.tracker.offset_px=self.centering.offset_px
        self.centering.reset()
    def tune(self, params):
        changes={p.name:p.value for p in params if p.name in SETTINGS}
        if not changes: return SetParametersResult(successful=True)
        if self.enabled: return SetParametersResult(successful=False,reason='Disable motion first')
        values={**self.settings,**changes}
        try: self.validate(values)
        except ValueError as e: return SetParametersResult(successful=False,reason=str(e))
        self.apply_settings(values)
        self.settings=values
        return SetParametersResult(successful=True)
    def on_imu(self,msg): self.imu=time.monotonic()
    def enable(self,msg):
        self.enabled=msg.data
        if not self.enabled: self.centering.reset()
    def frame(self,msg):
        try:
            self.mode,self.error,im=self.tracker.update(self.bridge.imgmsg_to_cv2(msg,'bgr8'),time.monotonic())
            self.last=time.monotonic(); self.debug.publish(self.bridge.cv2_to_imgmsg(im,'bgr8'))
        except Exception as e:
            self.mode='lost'; self.get_logger().error(str(e))
    def tick(self):
        now=time.monotonic(); cmd=Twist()
        active=self.enabled and now-self.last<.5 and now-self.imu<.8
        state,cmd.linear.x,cmd.angular.z=self.centering.command(self.mode,self.error,self.speed,self.gain,active)
        if self.tuning_status is not None: self.tuning_status.publish(String(data=json.dumps(self.settings)))
        self.pub.publish(cmd); self.status.publish(String(data=f'{self.mode} state={state} error={self.error:.3f} error_px={200*self.error:.1f} corrected_px={200*self.error+self.tracker.offset_px:.1f} offset_px={self.tracker.offset_px:.1f} speed_set={self.speed:.2f} desired_v={cmd.linear.x:.3f} desired_w={cmd.angular.z:.3f} enabled={self.enabled} imu_age={now-self.imu:.2f}'))

def main():
    rclpy.init(); node=Follower(task1=True)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.pub.publish(Twist())
        node.destroy_node(); rclpy.try_shutdown()
