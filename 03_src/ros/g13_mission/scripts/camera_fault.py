#!/usr/bin/env python3
"""Live fault fixture: drop actual camera delivery to C, never fabricate images."""
import argparse
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


class CameraGate(Node):
    def __init__(self, output):
        super().__init__('mission_camera_fault_fixture', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.output = output
        self.started = self.ended = None
        self.triggered = False
        self.recovered = False
        self.latest_state = None
        self.publisher = self.create_publisher(Image, '/mission_test/camera', qos_profile_sensor_data)
        self.create_subscription(Image, '/inspection_camera/image', self.image, qos_profile_sensor_data)
        self.create_subscription(String, '/mission/state', self.state,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def log(self, event, **data):
        with self.output.open('a') as stream:
            stream.write(json.dumps({'at': self.now(), 'event': event, **data})+'\n')

    def state(self, message):
        row = json.loads(message.data)
        self.latest_state = row
        if row['phase'] == 'NAVIGATING' and not self.triggered:
            self.triggered = True
            self.started = self.now()+3.
            self.ended = self.started+6.
            self.log('scheduled_drop', start=self.started, end=self.ended)
        if self.triggered:
            self.log('observed_mission_state', state=row['state'], phase=row['phase'])
        if self.ended and self.now() > self.ended and row['state'] == 'EXPLORE':
            self.recovered = True

    def image(self, message):
        now = self.now()
        if self.started is not None and self.started <= now < self.ended:
            return
        self.publisher.publish(message)

    def tick(self):
        if self.recovered:
            self.output.with_suffix('.json').write_text(json.dumps({'recovered': True, 'start': self.started,
                'end': self.ended, 'scope': 'actual camera stream delivery withheld only from C for six simulation seconds'}))
            self.recovered = False


parser = argparse.ArgumentParser()
parser.add_argument('--output', type=Path, required=True)
args = parser.parse_args()
rclpy.init()
node = CameraGate(args.output)
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
