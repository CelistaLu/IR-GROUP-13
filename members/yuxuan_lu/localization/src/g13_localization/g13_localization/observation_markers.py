"""Orange, temporary observation previews. These are NOT confirmed targets.

C owns confirmation. No target is counted or marked as inspected here.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from visualization_msgs.msg import Marker, MarkerArray
from g13_interfaces.msg import MappedObservation


class ObservationMarkers(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__('observation_markers', parameter_overrides=parameter_overrides)
        ids = self.declare_parameter('required_ids', ['sign_electric', 'sign_valve', 'sign_exit']).value
        classes = self.declare_parameter('required_classes', ['ELECTRIC', 'VALVE', 'EXIT']).value
        if len(ids) != len(classes) or len(set(ids)) != len(ids):
            raise ValueError('target inventory mismatch')
        self.targets = dict(zip(ids, classes))
        self.indices = {key: i for i, key in enumerate(ids)}
        self.pub = self.create_publisher(MarkerArray, '/inspection/observation_markers', 10)
        self.sub = self.create_subscription(MappedObservation, '/inspection/mapped_observations', self.receive, 10)
        self.last_clock = None
        self.last_stamps = {}
        self.timer = self.create_timer(0.1, self.check_clock)

    def check_clock(self):
        now = self.get_clock().now().nanoseconds
        if self.last_clock is not None and now < self.last_clock:
            m = Marker(); m.action = Marker.DELETEALL
            self.pub.publish(MarkerArray(markers=[m]))
            self.last_stamps.clear()
        self.last_clock = now

    def receive(self, msg):
        self.check_clock()
        p = msg.map_pose.position
        if (not msg.valid or msg.header.frame_id != 'map' or
                self.targets.get(msg.target_id) != msg.class_label or
                not all(math.isfinite(x) for x in (p.x, p.y, p.z))):
            return
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp <= self.last_stamps.get(msg.target_id, -1):
            return
        self.last_stamps[msg.target_id] = stamp
        markers = []
        for offset, kind in enumerate((Marker.SPHERE, Marker.TEXT_VIEW_FACING)):
            m = Marker()
            m.header = msg.header
            m.ns = 'unconfirmed_observations'
            m.id = self.indices[msg.target_id] * 2 + offset
            m.type, m.action = kind, Marker.ADD
            m.pose.position.x, m.pose.position.y = p.x, p.y
            m.pose.position.z = p.z + (0.2 if offset else 0.0)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.12
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 0.9
            m.lifetime.sec = 5  # fade when no fresh evidence arrives (simulation time)
            m.text = f'OBS {msg.target_id} (unconfirmed)'
            markers.append(m)
        self.pub.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = ObservationMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
