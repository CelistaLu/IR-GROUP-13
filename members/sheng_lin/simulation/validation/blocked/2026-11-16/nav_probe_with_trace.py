import sys,time,json,math,cv2,numpy as np,rclpy
from pathlib import Path
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose,ComputePathToPose
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from tf2_ros import Buffer,TransformListener
x,y,yaw=map(float,sys.argv[1:4]);label=sys.argv[4];p=Path('/tmp/map3_acceptance');p.mkdir(exist_ok=True)
rclpy.init();n=rclpy.create_node('map3_acceptance_nav',parameter_overrides=[Parameter('use_sim_time',value=True)])
b=Buffer();listener=TransformListener(b,n);images=[];speeds=[];fb={};out={'label':label,'goal_map':[x,y,yaw],'max_wall_seconds':90,'recovery_cancel_limit':3}
trace=[]
def image(m):
 a=np.frombuffer(m.data,dtype=np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3).copy()
 if m.encoding=='rgb8':a=cv2.cvtColor(a,cv2.COLOR_RGB2BGR)
 images[:]=[(a,m.header.stamp.sec+m.header.stamp.nanosec/1e9,m.header.frame_id)]
def odom(m):
 speeds.append((time.monotonic(),math.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y),abs(m.twist.twist.angular.z)))
 if trace and time.monotonic()-trace[-1]['wall_monotonic_s']<0.2:return
 try:
  tf=b.lookup_transform('map','base_link',rclpy.time.Time());t=tf.transform
  trace.append({'wall_monotonic_s':time.monotonic(),'sim_ns':n.get_clock().now().nanoseconds,'tf_stamp_ns':tf.header.stamp.sec*1000000000+tf.header.stamp.nanosec,'xy':[t.translation.x,t.translation.y]})
 except Exception:pass
def feedback(m):fb.update(distance=float(m.feedback.distance_remaining),recoveries=int(m.feedback.number_of_recoveries))
subs=[n.create_subscription(Image,'/inspection_camera/image',image,qos_profile_sensor_data),n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)]
def wait(f,seconds):
 end=time.monotonic()+seconds
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
 if not f.done():raise TimeoutError('Action future timeout')
 return f.result()
try:
 pc=ActionClient(n,ComputePathToPose,'/compute_path_to_pose');nc=ActionClient(n,NavigateToPose,'/navigate_to_pose')
 assert pc.wait_for_server(timeout_sec=8) and nc.wait_for_server(timeout_sec=8),'Action server unavailable'
 g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.header.stamp=n.get_clock().now().to_msg();g.pose.pose.position.x=x;g.pose.pose.position.y=y;g.pose.pose.orientation.z=math.sin(yaw/2);g.pose.pose.orientation.w=math.cos(yaw/2)
 pg=ComputePathToPose.Goal();pg.goal=g.pose;pg.use_start=False
 ph=wait(pc.send_goal_async(pg),10);pr=wait(ph.get_result_async(),15)
 out['plan']={'status':pr.status,'error':pr.result.error_code,'poses':len(pr.result.path.poses)}
 if not pr.result.path.poses or pr.result.error_code:raise RuntimeError('Preflight planning failed')
 last=pr.result.path.poses[-1].pose.position;out['plan']['endpoint_error']=math.hypot(last.x-x,last.y-y);out['plan']['xy']=[[v.pose.position.x,v.pose.position.y] for v in pr.result.path.poses]
 assert out['plan']['endpoint_error']<=.3,'Planner endpoint differs from request'
 h=wait(nc.send_goal_async(g,feedback_callback=feedback),10);assert h.accepted,'Navigation rejected';f=h.get_result_async();start=time.monotonic();out['cancel_reason']=None
 while not f.done():
  rclpy.spin_once(n,timeout_sec=.1)
  if time.monotonic()-start>90 or fb.get('recoveries',0)>=3:
   out['cancel_reason']='wall_timeout' if time.monotonic()-start>90 else 'recovery_limit';wait(h.cancel_goal_async(),5);break
 rr=wait(f,10);out['status']=rr.status;out['error_code']=rr.result.error_code;out['error_msg']=rr.result.error_msg;out['wall_seconds']=time.monotonic()-start;out['feedback']=fb
except Exception as e:out['exception']=str(e)
end=time.monotonic()+3
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
recent=[s[1:] for s in speeds if s[0]>time.monotonic()-1.5];out['stop_samples']=len(recent);out['stop_max_speed']=np.max(recent,axis=0).tolist() if recent else None
try:
 t=b.lookup_transform('map','base_link',rclpy.time.Time()).transform;out['final_map']=[t.translation.x,t.translation.y,2*math.atan2(t.rotation.z,t.rotation.w)]
except Exception as e:out['tf_error']=str(e)
if images:
 a,stamp,frame=images[0];cv2.imwrite(str(p/(label+'.png')),a);out['image']={'stamp':stamp,'frame':frame}
out['trajectory_map_latest_tf']=trace
(p/(label+'.json')).write_text(json.dumps(out,indent=2));print(json.dumps(out));n.destroy_node();rclpy.shutdown()
