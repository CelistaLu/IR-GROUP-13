"""Camera observations -> map estimates at the SAME image timestamp.

No truth file access. No multi-frame confirmation or final dedup here: C owns it.
TF is retried non-blockingly for a bounded period, never replaced with latest TF.
"""
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.clock import ClockType
from tf2_ros import Buffer, TransformListener, TransformException
from g13_interfaces.msg import SignDetection, MappedObservation
from .core import transform_pose, validate_detection


class TargetMapper(Node):
    def __init__(self):
        super().__init__('target_mapper')
        defaults = dict(map_frame='map', optical_frame='inspection_camera_optical_frame',
            input_topic='/inspection/detections', output_topic='/inspection/mapped_observations',
            max_age=1.0, tf_wait=0.4, max_reprojection_error=3.0, max_range=8.0,
            queue_size=50, required_ids=['sign_electric','sign_valve','sign_exit'],
            required_classes=['ELECTRIC','VALVE','EXIT'])
        self.cfg = {k:self.declare_parameter(k,v).value for k,v in defaults.items()}
        c = self.cfg
        if len(c['required_ids']) != len(c['required_classes']) or len(set(c['required_ids'])) != len(c['required_ids']):
            raise ValueError('required target IDs/classes mismatch')
        if not c['required_ids'] or c['queue_size'] < 1 or not 0 < c['tf_wait'] <= c['max_age']:
            raise ValueError('invalid queue or timing bounds')
        self.required = dict(zip(c['required_ids'],c['required_classes']))
        self.buffer = Buffer(cache_time=Duration(seconds=20.0), node=self)
        self.listener = TransformListener(self.buffer,self)
        self.pub = self.create_publisher(MappedObservation,c['output_topic'],10)
        self.sub = self.create_subscription(SignDetection,c['input_topic'],self.receive,10)
        self.pending = deque()
        self.last_clock = None
        self.timer = self.create_timer(0.02,self.flush)

    def now_seconds(self):
        return self.get_clock().now().nanoseconds/1e9

    def output(self,msg,reason='',mapped=None):
        out = MappedObservation()
        out.observation_header = msg.header
        out.header.stamp = msg.header.stamp; out.header.frame_id = self.cfg['map_frame']
        out.target_id = msg.target_id; out.class_label = msg.class_label; out.image_ref = msg.image_ref
        out.valid = not reason; out.invalid_reason = reason
        if mapped:
            p,q = mapped
            out.map_pose.position.x,out.map_pose.position.y,out.map_pose.position.z = map(float,p)
            out.map_pose.orientation.x,out.map_pose.orientation.y,out.map_pose.orientation.z,out.map_pose.orientation.w = map(float,q)
        self.pub.publish(out)

    def validate(self,msg,now):
        p,q = msg.camera_pose.position,msg.camera_pose.orientation
        validate_detection(msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,now,
            msg.header.frame_id,msg.target_id,msg.class_label,[p.x,p.y,p.z],[q.x,q.y,q.z,q.w],
            msg.reprojection_error_px,msg.image_ref,msg.valid,self.required,self.cfg['optical_frame'],
            self.cfg['max_age'],self.cfg['max_reprojection_error'],self.cfg['max_range'])

    def receive(self,msg):
        now = self.now_seconds()
        try:
            self.validate(msg,now)
        except ValueError as exc:
            self.output(msg,str(exc)); return
        if len(self.pending) >= self.cfg['queue_size']:
            old,_ = self.pending.popleft(); self.output(old,'tf_queue_overflow')
        self.pending.append((msg,now))

    def flush(self):
        now = self.now_seconds()
        if self.last_clock is not None and now < self.last_clock:
            while self.pending:
                msg,_ = self.pending.popleft(); self.output(msg,'clock_reversed_restart_run')
        self.last_clock = now
        for _ in range(len(self.pending)):
            msg,queued = self.pending.popleft()
            try:
                self.validate(msg,now)
            except ValueError as exc:
                self.output(msg,str(exc)); continue
            try:
                tf = self.buffer.lookup_transform(self.cfg['map_frame'],msg.header.frame_id,
                    Time.from_msg(msg.header.stamp,clock_type=ClockType.ROS_TIME))
            except TransformException:
                if now-queued >= self.cfg['tf_wait']:
                    self.output(msg,'tf_unavailable_at_image_stamp')
                else:
                    self.pending.append((msg,queued))
                continue
            t,r = tf.transform.translation,tf.transform.rotation
            p,q = msg.camera_pose.position,msg.camera_pose.orientation
            try:
                mapped = transform_pose([t.x,t.y,t.z],[r.x,r.y,r.z,r.w],
                    [p.x,p.y,p.z],[q.x,q.y,q.z,q.w])
                self.output(msg,mapped=mapped)
            except ValueError as exc:
                self.output(msg,str(exc))


def main(args=None):
    rclpy.init(args=args); node = TargetMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
