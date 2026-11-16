#!/usr/bin/env python3
"""Bounded simulated navigation check; not autonomous exploration or perception scoring."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Image, CameraInfo, LaserScan
from tf2_ros import Buffer, TransformListener, TransformException


class Probe(Node):
    def __init__(self, output):
        super().__init__('b_map_runtime_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.output = output
        self.values = {}
        self.counts = {}
        self.received = {}
        self.odom_history = []
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        transient = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, topic, kind, qos in [
            ('odom', '/odom', Odometry, 10), ('map', '/map', OccupancyGrid, transient),
            ('image', '/inspection_camera/image', Image, qos_profile_sensor_data),
            ('camera_info', '/inspection_camera/camera_info', CameraInfo, qos_profile_sensor_data),
            ('scan', '/scan', LaserScan, qos_profile_sensor_data)]:
            self.create_subscription(kind, topic, lambda m, k=key: self.receive(k, m), qos)

    def receive(self, key, msg):
        self.values[key] = msg
        self.counts[key] = self.counts.get(key, 0) + 1
        self.received[key] = time.monotonic()
        if key == 'odom':
            t = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            v = msg.twist.twist
            self.odom_history.append((t, math.hypot(v.linear.x, v.linear.y), abs(v.angular.z)))
            self.odom_history = self.odom_history[-2000:]

    def wait(self, predicate, timeout, label):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return
        raise RuntimeError('timeout: ' + label)

    def future(self, future, timeout, label):
        self.wait(future.done, timeout, label)
        return future.result()

    def active(self, name):
        client = self.create_client(GetState, name + '/get_state')
        self.wait(client.service_is_ready, 90, name + ' service')
        end = time.monotonic() + 90
        while time.monotonic() < end:
            result = self.future(client.call_async(GetState.Request()), 5, name + ' state')
            if result.current_state.id == 3:
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(name + ' is not active')

    def tf_ready(self):
        try:
            self.buffer.lookup_transform('map', 'base_footprint', Time())
            self.buffer.lookup_transform('map', 'inspection_camera_optical_frame', Time())
            return True
        except TransformException:
            return False

    def save_image(self, name):
        msg = self.values['image']
        if msg.encoding not in ('rgb8', 'bgr8'):
            raise RuntimeError('unsupported RGB evidence encoding: ' + msg.encoding)
        data = bytes(msg.data)
        rows = [data[y * msg.step:y * msg.step + msg.width * 3] for y in range(msg.height)]
        pixels = bytearray(b''.join(rows))
        if len(pixels) != msg.width * msg.height * 3:
            raise RuntimeError('incomplete image payload')
        if msg.encoding == 'bgr8':
            for i in range(0, len(pixels), 3):
                pixels[i], pixels[i + 2] = pixels[i + 2], pixels[i]
        (self.output / name).write_bytes(f'P6\n{msg.width} {msg.height}\n255\n'.encode() + pixels)

    def goal(self):
        tf = self.buffer.lookup_transform('map', 'base_footprint', Time()).transform
        p, q = tf.translation, tf.rotation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        grid = self.values['map']; info = grid.info
        oq = info.origin.orientation
        oyaw = math.atan2(2*(oq.w*oq.z+oq.x*oq.y), 1-2*(oq.y*oq.y+oq.z*oq.z))
        def free(x, y):
            dx, dy = x-info.origin.position.x, y-info.origin.position.y
            gx = math.floor((math.cos(oyaw)*dx+math.sin(oyaw)*dy)/info.resolution)
            gy = math.floor((-math.sin(oyaw)*dx+math.cos(oyaw)*dy)/info.resolution)
            return 0 <= gx < info.width and 0 <= gy < info.height and grid.data[gy*info.width+gx] == 0
        # A short goal in observed free space; never use world target truth.
        for angle in (yaw, yaw+math.pi/2, yaw-math.pi/2, yaw+math.pi):
            x, y = p.x+0.8*math.cos(angle), p.y+0.8*math.sin(angle)
            if all(free(p.x+t*(x-p.x)+dx, p.y+t*(y-p.y)+dy)
                   for t in (0.25, 0.5, 0.75, 1.0)
                   for dx in (-0.20, 0, 0.20) for dy in (-0.20, 0, 0.20)):
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = 'map'; goal.pose.header.stamp = self.get_clock().now().to_msg()
                goal.pose.pose.position.x = x; goal.pose.pose.position.y = y
                goal.pose.pose.orientation.z = math.sin(angle/2); goal.pose.pose.orientation.w = math.cos(angle/2)
                return goal
        raise RuntimeError('no short goal with observed free clearance')

    def run(self):
        self.wait(lambda: all(k in self.values for k in ('odom','map','image','camera_info','scan'))
                  and self.counts.get('image', 0) >= 3, 180, 'sensor and map streams')
        if self.count_publishers('/odom') != 1:
            raise RuntimeError('expected exactly one /odom publisher')
        for name in ('/slam_toolbox', '/controller_server', '/bt_navigator'):
            self.active(name)
        self.wait(self.tf_ready, 60, 'map/base/camera TF')
        image = self.values['image']; camera = self.values['camera_info']
        if image.header.frame_id != 'inspection_camera_optical_frame' or camera.header.frame_id != image.header.frame_id:
            raise RuntimeError('camera frame mismatch')
        if (image.width, image.height) != (camera.width, camera.height) or camera.k[0] <= 0:
            raise RuntimeError('camera calibration mismatch')
        self.save_image('camera_before.ppm')
        self.wait(self.nav.server_is_ready, 60, 'navigation action')
        goal = self.goal()
        start = self.values['odom'].pose.pose.position
        x0, y0 = start.x, start.y
        sent_sim = self.get_clock().now().nanoseconds/1e9
        handle = self.future(self.nav.send_goal_async(goal), 15, 'goal acceptance')
        if not handle.accepted:
            raise RuntimeError('navigation goal rejected')
        try:
            result = self.future(handle.get_result_async(), 150, 'goal result')
        except Exception:
            self.future(handle.cancel_goal_async(), 10, 'cancel timed-out goal')
            raise
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('navigation did not succeed: ' + str(result.status))
        stop_start = self.values['odom'].header.stamp
        stop_time = stop_start.sec + stop_start.nanosec/1e9
        def stopped():
            samples = [s for s in self.odom_history if s[0] >= stop_time]
            if not samples or samples[-1][0]-samples[0][0] < 2.0:
                return False
            recent = [s for s in samples if s[0] >= samples[-1][0]-2.0]
            return (time.monotonic()-self.received['odom'] < 1.0 and len(recent) >= 5
                    and all(v < 0.02 and w < 0.05 for _,v,w in recent))
        self.wait(stopped, 45, 'two seconds of fresh stopped odometry')
        end = self.values['odom'].pose.pose.position
        displacement = math.hypot(end.x-x0, end.y-y0)
        if displacement < 0.2:
            raise RuntimeError('goal succeeded without sufficient measured movement')
        self.save_image('camera_after.ppm')
        grid = self.values['map']
        pixels = bytes(205 if v < 0 else (254 if v == 0 else 0) for v in grid.data)
        (self.output/'map.pgm').write_bytes(f'P5\n{grid.info.width} {grid.info.height}\n255\n'.encode()+pixels)
        return {'status':'passed', 'scope':'startup, sensors, TF, short navigation and measured stop',
                'goal_map_xy':[goal.pose.pose.position.x, goal.pose.pose.position.y],
                'odom_displacement_m':displacement, 'counts':self.counts,
                'elapsed_sim_s':self.get_clock().now().nanoseconds/1e9-sent_sim,
                'camera_size':[image.width,image.height],
                'not_tested':['full-map exploration','real sign detection','all-target completion','blocked-route detour']}


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--output', required=True)
    args = parser.parse_args(); output = Path(args.output); output.mkdir(parents=True, exist_ok=True)
    rclpy.init(); node = Probe(output); result = {}
    try:
        result = node.run()
    except Exception as exc:
        result = {'status':'failed','reason':str(exc),'counts':node.counts}
    finally:
        (output/'probe.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps(result), flush=True)
        node.destroy_node(); rclpy.shutdown()
    return 0 if result.get('status') == 'passed' else 1

if __name__ == '__main__':
    raise SystemExit(main())
