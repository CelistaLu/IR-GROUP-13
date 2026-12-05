"""Estimated poses, grid area and mapped observations with explicit validity.

TF retries use the original odometry stamp. No truth input or mission scoring.
"""
from collections import Counter
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.clock import ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from g13_interfaces.msg import MappedObservation
from tf2_ros import Buffer, TransformListener, TransformException
from .core import map_area
from .telemetry import PendingTransforms, RunLog


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


class TraceRecorder(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__('trace_recorder', parameter_overrides=parameter_overrides)
        root = self.declare_parameter('output_root', 'results').value
        run = self.declare_parameter('run_id', '').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        context = json.loads(self.declare_parameter('run_context', '{}').value)
        if not isinstance(context, dict):
            raise ValueError('run_context must be a JSON object')
        wait = self.declare_parameter('pose_tf_wait', 0.4).value
        capacity = self.declare_parameter('pose_queue_size', 500).value
        self.pending = PendingTransforms(wait, capacity)
        context.update(pose_tf_wait=wait, pose_queue_size=capacity)
        self.log = RunLog(root, run, context)
        self.path = self.log.path
        self.status, self.reason = 'closed', 'recorder_shutdown'
        self.counts = Counter()
        self.last_stamp = {}
        self.last_clock = None
        self.start_sim = None
        self.poses = self.log.writer('poses.csv', [
            'stamp', 'odom_x', 'odom_y', 'odom_qz', 'odom_qw', 'linear', 'angular',
            'map_valid', 'map_x', 'map_y', 'map_qz', 'map_qw', 'invalid_reason'])
        self.areas = self.log.writer('map_area.csv', ['stamp', 'known_area_m2', 'known_free_area_m2'])
        self.observations = self.log.writer('mapped_observations.csv', [
            'image_stamp', 'received_sim_stamp', 'latency_sim_s', 'target_id', 'class_label',
            'map_frame', 'camera_frame', 'valid', 'invalid_reason',
            'map_x', 'map_y', 'map_z', 'map_qx', 'map_qy', 'map_qz', 'map_qw', 'image_ref'])
        self.buffer = Buffer(cache_time=Duration(seconds=20.0), node=self)
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(Odometry, '/odom', self.pose, 10)
        self.create_subscription(OccupancyGrid, '/map', self.grid, QoSProfile(depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(MappedObservation, '/inspection/mapped_observations', self.observation, 10)
        self.timer = self.create_timer(0.02, self.flush_pending)

    def now_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def clock_check(self):
        now = self.now_seconds()
        if self.last_clock is not None and now < self.last_clock:
            self.invalidate_clock()
        self.last_clock = now
        if self.start_sim is None and now > 0:
            self.start_sim = now
        return now

    def invalidate_clock(self):
        self.status, self.reason = 'invalid', 'clock_reversed_restart_run'
        (self.path / 'CLOCK_RESET_INVALID').write_text('Restart all nodes and use a new run ID.\n')
        raise RuntimeError(self.reason)

    def check_stamp(self, key, stamp):
        previous = self.last_stamp.get(key)
        if previous is not None and stamp < previous:
            self.invalidate_clock()
        self.last_stamp[key] = stamp

    def pose(self, msg):
        now = self.clock_check()
        self.check_stamp('odom', seconds(msg.header.stamp))
        self.write_poses(self.pending.add(msg, now))
        self.flush_pending()

    def lookup(self, msg):
        try:
            return self.buffer.lookup_transform('map', self.base_frame,
                Time.from_msg(msg.header.stamp, clock_type=ClockType.ROS_TIME)).transform
        except TransformException:
            return None

    def write_poses(self, results):
        for msg, tf, reason in results:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            row = [seconds(msg.header.stamp), p.x, p.y, q.z, q.w,
                   msg.twist.twist.linear.x, msg.twist.twist.angular.z]
            if tf is not None:
                row += [True, tf.translation.x, tf.translation.y, tf.rotation.z, tf.rotation.w, '']
                self.counts['pose_map_valid'] += 1
            else:
                row += [False, '', '', '', '', reason]
                self.counts['pose_map_invalid'] += 1
            self.poses.writerow(row)
        self.log.flush()

    def flush_pending(self):
        self.write_poses(self.pending.poll(self.clock_check(), self.lookup))

    def grid(self, msg):
        self.clock_check()
        stamp = seconds(msg.header.stamp)
        self.check_stamp('map', stamp)
        try:
            a = map_area(msg.info.width, msg.info.height, msg.info.resolution, msg.data)
        except ValueError as exc:
            self.counts['invalid_grids'] += 1
            self.get_logger().error(str(exc))
            return
        self.areas.writerow([stamp, a['known_area_m2'], a['known_free_area_m2']])
        self.counts['maps'] += 1
        self.log.flush()

    def observation(self, msg):
        now = self.clock_check()
        stamp = seconds(msg.observation_header.stamp)
        # Mapped observations can arrive out of timestamp order after TF retries.
        # Never treat that as a simulation reset; check /clock instead.
        p, q = msg.map_pose.position, msg.map_pose.orientation
        coordinates = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        valid, reason = bool(msg.valid), msg.invalid_reason
        if valid and (msg.header.frame_id != 'map' or
                      not all(math.isfinite(x) for x in coordinates)):
            valid, reason = False, 'invalid_mapped_pose_or_frame'
        self.observations.writerow([stamp, now, now - stamp, msg.target_id, msg.class_label,
            msg.header.frame_id, msg.observation_header.frame_id, valid, reason,
            *(coordinates if valid else [''] * 7), msg.image_ref])
        self.counts['observations_valid' if valid else 'observations_invalid'] += 1
        self.log.flush()

    def destroy_node(self):
        if not self.log.closed:
            self.write_poses(self.pending.drain('recorder_stopped_before_tf'))
            self.log.finish(self.status, stop_reason=self.reason,
                start_sim_stamp=self.start_sim, end_sim_stamp=self.now_seconds(),
                counts=dict(self.counts))
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TraceRecorder()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if node is not None and node.status != 'invalid':
            node.status, node.reason = 'error', 'recorder_exception'
        raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
