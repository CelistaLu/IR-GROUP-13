#!/usr/bin/env python3
"""Passive A/B observation and TF recorder; never publishes perception or motion."""
import argparse
import json
import os
from pathlib import Path
import signal
import time
from collections import Counter


def proc_stat(text):
    # comm can contain spaces or parentheses: fields after its final ')' are stable.
    fields = text[text.rfind(')') + 2:].split()
    return dict(state=fields[0], utime_ticks=int(fields[11]), stime_ticks=int(fields[12]),
                threads=int(fields[17]), start_ticks=int(fields[19]), rss_pages=int(fields[21]))


def publisher_gid(info):
    # Jazzy rclpy exposes MessageInfo as a TypedDict; other bindings use objects.
    value = info.get('publisher_gid') if isinstance(info, dict) else getattr(info, 'publisher_gid', None)
    return [int(x) for x in value] if value is not None else None


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from sensor_msgs.msg import LaserScan, Image
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener, TransformException
    from rclpy.duration import Duration
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from g13_interfaces.msg import SignDetection, MappedObservation

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('abc_integration_probe', parameter_overrides=[Parameter('use_sim_time', value=True)])
    buffer = Buffer(cache_time=Duration(seconds=30.), node=node)
    listener = TransformListener(buffer, node)
    stream = (args.output / 'events.jsonl').open('x', buffering=1024 * 1024)
    running = True
    last_image_mono = -1.
    pending_image = None
    last_endpoints = -1.
    slam_pid = None
    metadata_logged = False
    counts = Counter()

    def write(kind, **fields):
        counts[kind] += 1
        stream.write(json.dumps(dict(kind=kind, monotonic_s=time.monotonic(),
            wall_ns=time.time_ns(), sim_s=node.get_clock().now().nanoseconds / 1e9, **fields)) + '\n')

    def stamp(header):
        return header.stamp.sec + header.stamp.nanosec / 1e9

    def receive_tf(msg, info):
        nonlocal metadata_logged
        if not metadata_logged:
            write('tf_metadata_capability', keys=sorted(info) if isinstance(info, dict) else [],
                  publisher_gid_available=publisher_gid(info) is not None)
            metadata_logged = True
        for tf in msg.transforms:
            parent, child = tf.header.frame_id.lstrip('/'), tf.child_frame_id.lstrip('/')
            if (parent, child) not in [('map', 'odom'), ('odom', 'base_footprint')]:
                continue
            t, q = tf.transform.translation, tf.transform.rotation
            write('tf', edge=parent + '->' + child, stamp_s=stamp(tf.header),
                  publisher_gid=publisher_gid(info), xyz=[t.x, t.y, t.z], quat=[q.x, q.y, q.z, q.w])

    def receive_scan(msg):
        write('scan', stamp_s=stamp(msg.header), frame=msg.header.frame_id, beams=len(msg.ranges))

    def receive_pose(msg):
        write('slam_pose', stamp_s=stamp(msg.header))

    def receive_clock(msg):
        write('clock', clock_s=msg.clock.sec + msg.clock.nanosec / 1e9)

    def pose_fields(pose):
        p, q = pose.position, pose.orientation
        return dict(xyz=[p.x, p.y, p.z], quat=[q.x, q.y, q.z, q.w])

    def receive_detection(msg):
        if msg.valid:
            counts['valid_detection'] += 1
        write('detection', stamp_s=stamp(msg.header), frame=msg.header.frame_id,
              target_id=msg.target_id, class_label=msg.class_label, valid=msg.valid,
              error_px=msg.reprojection_error_px, image_ref=msg.image_ref,
              **pose_fields(msg.camera_pose))

    def receive_mapped(msg):
        if msg.valid:
            counts['valid_mapped'] += 1
            if msg.target_id == '':
                counts['valid_anonymous_mapped'] += 1
        write('mapped', stamp_s=stamp(msg.header), frame=msg.header.frame_id,
              observation_stamp_s=stamp(msg.observation_header),
              observation_frame=msg.observation_header.frame_id,
              target_id=msg.target_id, class_label=msg.class_label, valid=msg.valid,
              invalid_reason=msg.invalid_reason, image_ref=msg.image_ref,
              **pose_fields(msg.map_pose))

    def receive_image(msg):
        nonlocal last_image_mono, pending_image
        now = time.monotonic()
        counts['camera_images'] += 1
        if now - last_image_mono < .5:
            return
        last_image_mono = now
        # Original image time only. A deferred non-blocking query gives TF a chance to arrive.
        pending_image = (msg.header, now)

    def sample():
        nonlocal slam_pid, last_endpoints, pending_image
        now = time.monotonic()
        write('heartbeat')
        if pending_image and now - pending_image[1] >= .2:
            header, received = pending_image
            pending_image = None
            checks = {}
            for target in ('map', 'odom'):
                try:
                    tf = buffer.lookup_transform(target, header.frame_id, Time.from_msg(header.stamp),
                                                 timeout=Duration(seconds=0.))
                    checks[target] = {'ok': True, 'stamp_s': stamp(tf.header)}
                except TransformException as error:
                    checks[target] = {'ok': False, 'error': str(error)}
            write('image_tf', image_stamp_s=stamp(header), frame=header.frame_id,
                  wait_wall_s=now-received, checks=checks)
        if slam_pid is None or not Path('/proc', str(slam_pid)).exists():
            slam_pid = None
            for path in Path('/proc').iterdir():
                if not path.name.isdigit():
                    continue
                try:
                    command = (path / 'cmdline').read_bytes().split(b'\0')
                    if command and Path(os.fsdecode(command[0])).name == 'async_slam_toolbox_node':
                        slam_pid = int(path.name)
                        write('slam_process', pid=slam_pid)
                        break
                except (OSError, ValueError):
                    continue
        if slam_pid is not None:
            base = Path('/proc', str(slam_pid))
            try:
                tasks = []
                for task in (base / 'task').iterdir():
                    try:
                        row = proc_stat((task / 'stat').read_text())
                        row.update(tid=int(task.name), wchan=(task / 'wchan').read_text().strip(),
                                   comm=(task / 'comm').read_text().strip())
                        tasks.append(row)
                    except (OSError, ValueError, IndexError):
                        continue
                write('cpu', pid=slam_pid, process=proc_stat((base / 'stat').read_text()),
                      tasks=tasks, loadavg=Path('/proc/loadavg').read_text().strip())
            except (OSError, ValueError, IndexError) as error:
                write('proc_error', error=str(error))
        if now - last_endpoints >= 10.:
            last_endpoints = now
            for topic in ('/tf', '/scan', '/pose'):
                endpoints = []
                for info in node.get_publishers_info_by_topic(topic):
                    endpoints.append(dict(node=info.node_name, namespace=info.node_namespace,
                        gid=list(info.endpoint_gid), reliability=str(info.qos_profile.reliability),
                        durability=str(info.qos_profile.durability)))
                write('publishers', topic=topic, endpoints=endpoints)
        stream.flush()
        progress = args.output/'progress.tmp'
        progress.write_text(json.dumps(dict(counts=counts,
            sim_s=node.get_clock().now().nanoseconds/1e9, monotonic_s=now)))
        progress.replace(args.output/'progress.json')

    def stop(signum, frame):
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    subscriptions = [
        node.create_subscription(TFMessage, '/tf', receive_tf,
            QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT)),
        node.create_subscription(LaserScan, '/scan', receive_scan, qos_profile_sensor_data),
        node.create_subscription(PoseWithCovarianceStamped, '/pose', receive_pose, 100),
        node.create_subscription(Image, '/inspection_camera/image', receive_image, qos_profile_sensor_data),
        node.create_subscription(Clock, '/clock', receive_clock, qos_profile_sensor_data),
        node.create_subscription(SignDetection, '/inspection/detections', receive_detection, 100),
        node.create_subscription(MappedObservation, '/inspection/mapped_observations', receive_mapped, 100),
    ]
    # Wall-driven spin loop: diagnostic sampling must continue if simulation time stops.
    next_sample = time.monotonic()
    write('start', clock_ticks=os.sysconf('SC_CLK_TCK'), cpu_count=os.cpu_count())
    try:
        while rclpy.ok() and running:
            rclpy.spin_once(node, timeout_sec=.02)
            now = time.monotonic()
            if now >= next_sample:
                sample()
                next_sample = now + .2
    finally:
        write('stop')
        stream.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
