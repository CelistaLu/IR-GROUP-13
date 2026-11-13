"""Exclusive run directory; measured odom + map TF + known-area traces.

Known area is NOT ground-truth coverage. Invalid TF produces explicit empty fields.
"""
import csv
import json
import re
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from tf2_ros import Buffer, TransformListener, TransformException
from .core import map_area


class TraceRecorder(Node):
    def __init__(self):
        super().__init__('trace_recorder')
        root = self.declare_parameter('output_root','results').value
        run = self.declare_parameter('run_id','').value
        self.base_frame = self.declare_parameter('base_frame','base_footprint').value
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,79}',run):
            raise ValueError('supply a new simple run_id')
        self.path = Path(root).expanduser()/run
        self.path.mkdir(parents=True,exist_ok=False)
        (self.path/'metadata.json').write_text(json.dumps({'run_id':run,'status':'recording',
            'note':'B telemetry only; not independent mission scoring or truth coverage'},indent=2))
        self.files = []
        self.poses = self.writer('poses.csv',['stamp','odom_x','odom_y','odom_qz','odom_qw',
            'linear','angular','map_valid','map_x','map_y','map_qz','map_qw'])
        self.areas = self.writer('map_area.csv',['stamp','known_area_m2','known_free_area_m2'])
        self.buffer = Buffer(cache_time=Duration(seconds=20.0),node=self)
        self.listener = TransformListener(self.buffer,self)
        self.create_subscription(Odometry,'/odom',self.pose,10)
        self.create_subscription(OccupancyGrid,'/map',self.grid,QoSProfile(depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE))
        self.last_stamp = {}

    def writer(self,name,fields):
        f = (self.path/name).open('x',newline=''); self.files.append(f)
        writer = csv.writer(f); writer.writerow(fields); f.flush(); return writer

    def check_stamp(self,key,stamp):
        previous = self.last_stamp.get(key)
        if previous is not None and stamp < previous:
            (self.path/'CLOCK_RESET_INVALID').write_text('Restart all nodes and use a new run ID.\n')
            raise RuntimeError('simulation clock reversed; run invalid')
        self.last_stamp[key] = stamp

    def pose(self,msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.check_stamp('odom',stamp)
        p,q = msg.pose.pose.position,msg.pose.pose.orientation
        row = [stamp,p.x,p.y,q.z,q.w,msg.twist.twist.linear.x,msg.twist.twist.angular.z]
        try:
            t = self.buffer.lookup_transform('map',self.base_frame,Time.from_msg(msg.header.stamp)).transform
            row += [True,t.translation.x,t.translation.y,t.rotation.z,t.rotation.w]
        except TransformException:
            row += [False,'','','','']
        self.poses.writerow(row)
        for f in self.files: f.flush()

    def grid(self,msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.check_stamp('map',stamp)
        try:
            a = map_area(msg.info.width,msg.info.height,msg.info.resolution,msg.data)
        except ValueError as exc:
            self.get_logger().error(str(exc)); return
        self.areas.writerow([stamp,a['known_area_m2'],a['known_free_area_m2']])
        for f in self.files: f.flush()

    def destroy_node(self):
        for f in self.files: f.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args); node = TraceRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
