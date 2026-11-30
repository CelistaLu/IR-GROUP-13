"""Read-only validation recorder. Match cmd_vel receipt times to Spin action intervals."""
import csv
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data


def main():
    rclpy.init()
    node = Node('c_motion_validation', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        with open(sys.argv[1], 'x', newline='', buffering=1) as stream:
            writer = csv.writer(stream)
            writer.writerow(('sim_s', 'linear_x_m_s', 'angular_z_rad_s'))

            def observe(message):
                writer.writerow((node.get_clock().now().nanoseconds / 1e9,
                                 message.linear.x, message.angular.z))

            node.create_subscription(Twist, '/cmd_vel', observe, qos_profile_sensor_data)
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
