import json,time,threading,math
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from pathlib import Path
import cv2,rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,Range,Imu,JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from geometry_msgs.msg import Twist
FIELDS={'speed': 0.4, 'steering_gain': 1.5, 'center_offset_px': 55.0, 'deadband_px': 10.0, 'max_angular': 1.0, 'recovery_speed': 0.5, 'centering_speed': 0.5, 'centering_enabled': False, 'centering_entry': 30.0, 'centering_exit': 15.0, 'threshold_scale': 0.55, 'threshold_min': 55, 'threshold_max': 115, 'canny_low': 50, 'canny_high': 150, 'hough_votes': 22, 'min_length': 30, 'max_gap': 30, 'near_weight': 0.65, 'smooth_alpha': 0.45, 'blur_size': 5, 'threshold_percentile': 65}
FIELDS.update({'rotation_angle':45.0,'diagonal_distance':0.60,'trigger_distance':0.50,'confirm_samples':3,'rotation_speed':0.5,'diagonal_speed':0.15,'acquire_speed':0.15,'alignment_speed':0.5,'alignment_error':15.0,'alignment_frames':3})
lock=threading.Lock(); frames={}; data={}; bridge=CvBridge()
class Dashboard(Node):
 def __init__(self):
  super().__init__('amr_dashboard')
  self.client=AsyncParameterClient(self,'/visual_follower')
  for key,topic in [('raw','/camera/image_raw'),('debug','/lane/debug_image')]:
   self.create_subscription(Image,topic,lambda m,k=key:self.frame(k,m),qos_profile_sensor_data)
  self.create_subscription(String,'/lane/tuning',lambda m:self.put('tuning',json.loads(m.data)),10)
  self.create_subscription(String,'/ultrasonic/obstacle_status',lambda m:self.put('obstacle',json.loads(m.data)),10)
  self.create_subscription(String,'/lane/status',lambda m:self.put('status',m.data),10)
  self.create_subscription(Twist,'/cmd_vel',lambda m:self.put('command',{'v':m.linear.x,'w':m.angular.z}),10)
  self.create_subscription(Range,'/ultrasonic/front',lambda m:self.put('range',{'distance_m':m.range,'distance_cm':100*m.range,'min_m':m.min_range,'max_m':m.max_range,'at_max_or_no_echo':m.range>=m.max_range}),qos_profile_sensor_data)
  self.create_subscription(Imu,'/imu/data_raw',self.imu,qos_profile_sensor_data)
  self.create_subscription(JointState,'/joint_states',self.joints,qos_profile_sensor_data)
  for key,topic in [('wheel_odom','/odom/wheel'),('ekf','/odometry/filtered')]:
   self.create_subscription(Odometry,topic,lambda m,k=key:self.odom(k,m),qos_profile_sensor_data)
 def imu(self,m):
  a=m.linear_acceleration; g=m.angular_velocity
  self.put('imu',{'gyro_rad_s':[g.x,g.y,g.z],'accel_m_s2':[a.x,a.y,a.z]})
 def joints(self,m):
  self.put('wheels',{n:{'position_rad':m.position[i] if i<len(m.position) else None,'speed_rad_s':m.velocity[i] if i<len(m.velocity) else None,'rpm':m.velocity[i]*60/(2*math.pi) if i<len(m.velocity) else None} for i,n in enumerate(m.name)})
 def odom(self,k,m):
  p=m.pose.pose.position; q=m.pose.pose.orientation; t=m.twist.twist
  yaw=math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
  self.put(k,{'x_m':p.x,'y_m':p.y,'yaw_deg':yaw,'v_m_s':t.linear.x,'w_rad_s':t.angular.z})
 def put(self,k,v):
  def clean(x):
   if isinstance(x,float): return round(x,4) if math.isfinite(x) else None
   if isinstance(x,dict): return {a:clean(b) for a,b in x.items()}
   if isinstance(x,list): return [clean(a) for a in x]
   return x
  with lock:
   now=time.monotonic(); old=data.get(k); count=old['count']+1 if old else 1
   start=old['start'] if old else now
   rate=old['rate'] if old else 0.0
   if old and now-start>=1.0:
    rate=(count-old['base'])/(now-start); start=now; base=count
   else: base=old['base'] if old else 1
   data[k]={'value':clean(v),'time':now,'count':count,'start':start,'base':base,'rate':rate}
 def frame(self,k,m):
  try:
   im=bridge.imgmsg_to_cv2(m,'bgr8'); ok,b=cv2.imencode('.jpg',im,[cv2.IMWRITE_JPEG_QUALITY,75])
   if ok:
    with lock: frames[k]=(b.tobytes(),time.monotonic())
  except Exception as e: self.get_logger().warning(str(e))
class Handler(BaseHTTPRequestHandler):
 def do_POST(self):
  try:
   if self.path!='/tune' or self.headers.get('Content-Type')!='application/json': raise ValueError('Invalid request')
   n=int(self.headers.get('Content-Length','0'))
   if not 0<n<=4096: raise ValueError('Invalid size')
   v=json.loads(self.rfile.read(n))
   if not isinstance(v,dict) or not v or not set(v)<=set(FIELDS): raise ValueError('Invalid settings')
   params=[]
   for name,value in v.items():
    default=FIELDS[name]
    if type(default) is bool:
     if type(value) is not bool: raise ValueError(name+' must be boolean')
    elif type(default) is int:
     if type(value) is not int: raise ValueError(name+' must be integer')
    else:
     if type(value) not in (int,float) or not math.isfinite(value): raise ValueError(name+' must be finite')
     value=float(value)
    params.append(Parameter(name,value=value))
   if not node.client.services_are_ready(): raise ValueError('Controller not available')
   future=node.client.set_parameters_atomically(params)
   done=threading.Event(); future.add_done_callback(lambda _:done.set())
   if not done.wait(3): raise ValueError('No response; check live status')
   result=future.result().result
   if not result.successful: raise ValueError(result.reason)
   return self.send(200,'application/json',b'{"message":"Applied"}')
  except Exception as e: return self.send(400,'application/json',json.dumps({'message':str(e)}).encode())
 def do_GET(self):
  path=self.path.split('?')[0]
  if path=='/': return self.send(200,'text/html',Path(__file__).with_name('index.html').read_bytes())
  if path=='/metrics':
   with lock:
    now=time.monotonic(); result={k:{'value':v['value'],'age':round(now-v['time'],2),'hz':round(v['rate'],1),'count':v['count']} for k,v in data.items()}; result['frames']={k:round(now-v[1],2) for k,v in frames.items()}
   return self.send(200,'application/json',json.dumps(result).encode())
  if path in ('/raw.jpg','/debug.jpg'):
   with lock: f=frames.get(path[1:-4])
   if f and time.monotonic()-f[1]<2:return self.send(200,'image/jpeg',f[0])
  return self.send(404,'text/plain',b'No fresh data')
 def send(self,status,typ,body):
  self.send_response(status); self.send_header('Content-Type',typ); self.send_header('Cache-Control','no-store'); self.send_header('Content-Length',str(len(body))); self.end_headers(); self.wfile.write(body)
 def log_message(self,*args): pass
if __name__=='__main__':
 cv2.setNumThreads(1); rclpy.init(); node=Dashboard(); server=ThreadingHTTPServer(('0.0.0.0',8080),Handler); threading.Thread(target=server.serve_forever,daemon=True).start(); print('Dashboard port 8080',flush=True)
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:server.shutdown(); server.server_close(); node.destroy_node(); rclpy.try_shutdown()
