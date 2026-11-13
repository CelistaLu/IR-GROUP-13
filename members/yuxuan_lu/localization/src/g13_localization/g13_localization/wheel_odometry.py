"""Publish odometry from JointState.position only; never subscribe to cmd_vel."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster
from .core import WheelOdometry


class WheelOdometryNode(Node):
    def __init__(self):
        super().__init__('wheel_odometry')
        defaults = dict(wheel_radius=0.033, wheel_separation=0.287,
            max_encoder_gap=0.5, max_wheel_speed=40.0, wrapped_encoders=False,
            distance_noise=0.002, relative_noise=0.01,
            left_joint='wheel_left_joint', right_joint='wheel_right_joint',
            left_sign=1.0, right_sign=1.0, odom_frame='odom', base_frame='base_footprint',
            joint_topic='/joint_states', odom_topic='/odom', stale_timeout=0.5)
        self.cfg = {k:self.declare_parameter(k,v).value for k,v in defaults.items()}
        c = self.cfg
        if c['left_sign'] not in (-1.,1.) or c['right_sign'] not in (-1.,1.):
            raise ValueError('encoder signs must be +1 or -1')
        if c['stale_timeout'] <= 0 or c['left_joint'] == c['right_joint']:
            raise ValueError('invalid timeout or joint names')
        self.core = WheelOdometry(c['wheel_radius'],c['wheel_separation'],
            c['max_encoder_gap'],c['max_wheel_speed'],c['wrapped_encoders'],
            c['distance_noise'],c['relative_noise'])
        self.pub = self.create_publisher(Odometry,c['odom_topic'],10)
        self.diag = self.create_publisher(DiagnosticArray,'/diagnostics',10)
        self.tf = TransformBroadcaster(self)
        self.sub = self.create_subscription(JointState,c['joint_topic'],self.receive,qos_profile_sensor_data)
        self.last_good = None
        self.last_error = 'waiting_for_encoders'
        self.timer = self.create_timer(0.2,self.health)

    def health(self):
        now = self.get_clock().now()
        age = None if self.last_good is None else now.nanoseconds/1e9-self.last_good
        if self.core.fault:
            level,message = DiagnosticStatus.ERROR,self.core.fault
        elif self.last_error:
            level,message = DiagnosticStatus.ERROR,self.last_error
        elif age is None or age > self.cfg['stale_timeout'] or age < 0:
            level,message = DiagnosticStatus.ERROR,'encoder_stream_stale_or_clock_reset'
        else:
            level,message = DiagnosticStatus.OK,'measured_wheel_odometry_ok'
        msg = DiagnosticArray(); msg.header.stamp = now.to_msg()
        status = DiagnosticStatus(); status.name = 'g13/wheel_odometry'
        status.hardware_id = 'simulated_wheel_encoders'; status.level = level; status.message = message
        msg.status = [status]; self.diag.publish(msg)

    def receive(self,msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        now = self.get_clock().now().nanoseconds/1e9
        try:
            if now <= 0 or stamp > now+0.02 or now-stamp > self.cfg['stale_timeout']:
                raise ValueError('encoder_stamp_not_current')
            if len(set(msg.name)) != len(msg.name) or len(msg.position) != len(msg.name):
                raise ValueError('malformed_joint_state')
            joints = dict(zip(msg.name,msg.position))
            left = joints[self.cfg['left_joint']]*self.cfg['left_sign']
            right = joints[self.cfg['right_joint']]*self.cfg['right_sign']
            result = self.core.update(stamp,left,right)
        except (ValueError,KeyError) as exc:
            self.last_error = str(exc)
            return
        self.last_good = stamp; self.last_error = ''
        if result is None:
            return
        odom = Odometry(); odom.header = msg.header; odom.header.frame_id = self.cfg['odom_frame']
        odom.child_frame_id = self.cfg['base_frame']
        odom.pose.pose.position.x = float(result.x); odom.pose.pose.position.y = float(result.y)
        odom.pose.pose.orientation.z = math.sin(result.yaw/2)
        odom.pose.pose.orientation.w = math.cos(result.yaw/2)
        odom.twist.twist.linear.x = float(result.linear)
        odom.twist.twist.angular.z = float(result.angular)
        # Planar pose: x,y,yaw; unobserved z/roll/pitch have large uncertainty.
        for i in (2,3,4):
            odom.pose.covariance[6*i+i] = 1e6
        for a,i in enumerate((0,1,5)):
            for b,j in enumerate((0,1,5)):
                odom.pose.covariance[6*i+j] = float(result.covariance[a,b])
        for i in (1,2,3,4):
            odom.twist.covariance[6*i+i] = 1e6
        for a,i in enumerate((0,5)):
            for b,j in enumerate((0,5)):
                odom.twist.covariance[6*i+j] = float(result.twist_covariance[a,b])
        tf = TransformStamped(); tf.header = odom.header; tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x = float(result.x); tf.transform.translation.y = float(result.y)
        tf.transform.rotation = odom.pose.pose.orientation
        self.pub.publish(odom); self.tf.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args); node = WheelOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
