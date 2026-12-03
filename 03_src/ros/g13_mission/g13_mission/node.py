"""Single-dispatch-thread ROS 2 adapter. No runtime world/truth subscriptions."""
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, fields, replace
import hashlib
import json
import math
from pathlib import Path
import signal
import time
from functools import partial

import numpy as np
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer, TransformListener, TransformException
from g13_interfaces.msg import MappedObservation
from g13_mission_logic.state_machine import MissionMachine, Config, State, Phase, Event, EventKind as E, ActionKind as A, TERMINAL
from g13_mission_logic.strategies import BaselineStrategy, Goal, ProposedStrategy
from g13_mission_logic.sign_motion import SignAttempts, aim_yaw, compensated_turn, relative_yaw, retry_yaw
from g13_frontiers.frontier_selector import FrontierSelector, FrontierSettings, visible_unknown_area
from g13_frontiers.revisit import revisit_viewpoints, view_incidence_deg
from g13_frontiers.wall_view import WallSettings, WallViews
from g13_target_register import TargetRegister, Confirmation
from .support import Association, Observation, ConfirmationEvidence, HealthMonitor, StopDetector, core_slot_busy
from .output import Output, plain
from .proposed import ProposedReassessment
from .localization_guard import LocalizationGuard
from .slam_jump import SE2


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


class MissionNode(Node):
    def __init__(self):
        super().__init__("g13_mission", parameter_overrides=[Parameter("use_sim_time", value=True)])
        if not self.get_parameter("use_sim_time").value:
            raise ValueError("use_sim_time must be true")
        self.values = {}
        def param(name, default):
            value = self.declare_parameter(name, default).value
            self.values[name] = value
            return value
        self.p = param
        self.run_id = param("run_id", "")
        if not self.run_id or Path(self.run_id).name != self.run_id:
            raise ValueError("run_id must be a nonempty new directory name")
        self.configure_strategy(param)
        self.localization = LocalizationGuard(param)
        self.map_odom_stamp = None
        self.scene = param("scene", "branch")
        bshare = Path(get_package_share_directory("g13_localization"))
        inventory_path = Path(param("scenarios_file", str(bshare / "config/scenarios.yaml")))
        scene = yaml.safe_load(inventory_path.read_text())[self.scene]
        self.spawn = scene["spawn"]
        inventory = scene["targets"]
        self.declare_parameter("required_target_ids", [], ParameterDescriptor(dynamic_typing=True))
        subset = self.get_parameter("required_target_ids").value or []
        if subset:
            if len(set(subset)) != len(subset) or not set(subset) <= set(inventory):
                raise ValueError("required_target_ids must be a unique subset of the scenario inventory")
            inventory = {key: inventory[key] for key in subset}
        self.association = Association(inventory, param("association_mode", "trust_id"),
                                       param("association_radius_m", .5), param("association_hold_s", 2.))
        self.minimum = param("min_valid_detections", 3)
        self.spread = param("confirmation_spread_m", .3)
        self.register = TargetRegister(self.association.required, min_valid_detections=self.minimum,
                                       required_classes=self.association.required)
        self.config = Config(**{f.name: param("core." + f.name, getattr(Config(), f.name)) for f in fields(Config)})
        self.selector = FrontierSelector(FrontierSettings(**{f.name: param("frontier." + f.name, getattr(FrontierSettings(), f.name)) for f in fields(FrontierSettings)}))
        self.tick_hz = param("tick_hz", 5.)
        self.candidate_limit = param("candidates_per_request", 3)
        self.plan_timeout = param("planner_attempt_timeout_s", 2.)
        self.map_wait = param("fresh_map_wait_s", 6.)
        self.sweep_angle = param("sweep_angle_rad", 2*math.pi)
        self.attempts = SignAttempts(radius=self.association.radius,
            cooldown_s=param("sign.cooldown_s", 2.), movement_m=param("sign.movement_m", .2),
            max_attempts=param("sign.max_attempts", 4),
            max_range_m=param("sign.max_confirm_range_m", 2.5),
            max_far_attempts=param("sign.max_far_attempts", 4))
        # Steeper candidates wait for a square-on revisit instead (no attempt used).
        self.max_incidence = param("sign.max_confirm_incidence_deg", 60.)
        self.turn_threshold = math.radians(param("sign.turn_threshold_deg", 8.))
        self.retry_offset = math.radians(param("sign.retry_offset_deg", 8.))
        self.camera_x = param("camera.forward_m", .064)
        self.camera_y = param("camera.left_m", -.047)
        wall_defaults = WallSettings()
        wall_parameters = {f.name: param("wall."+f.name, getattr(wall_defaults, f.name))
                           for f in fields(wall_defaults) if f.name not in ("cam_x", "cam_y")}
        self.wall_settings = WallSettings(**wall_parameters, cam_x=self.camera_x, cam_y=self.camera_y)
        self.walls = WallViews(self.wall_settings) if self.wall_settings.enabled else None
        # Measured Spin overshoot (11-29 motionfix runs, about 5.5 deg); applied
        # to sign turns and arc-start resets, not to 360 deg sweeps or arcs.
        self.turn_overshoot = math.radians(param("motion.spin_overshoot_deg", 5.))
        # 2 deg was below the residual Spin could reach (median 5.8 deg).
        self.wall_start_tolerance = math.radians(param("wall.start_tolerance_deg", 4.))
        self.retry_camera = dict(cam_x=self.camera_x, cam_y=self.camera_y,
            hfov_rad=math.radians(param("camera.horizontal_fov_deg", 60.)),
            vfov_rad=math.radians(param("camera.vertical_fov_deg", 47.)),
            sign_width=param("sign.width_m", .48), sign_height=param("sign.height_m", .32),
            center_above_camera=param("sign.center_above_camera_m", .22),
            fit_margin_rad=math.radians(param("sign.retry_fit_margin_deg", 5.)))
        self.revisit_shift = param("sign.revisit_shift_m", .2)
        # Must equal Nav2 general_goal_checker.xy_goal_tolerance in B's
        # tb3_demo.yaml (0.25 m); the displaced revisit pose is planned for it.
        self.revisit_arrival_tolerance = param("sign.revisit_arrival_tolerance_m", .25)
        self.revisit_min_range = param("sign.revisit_min_range_m", 1.)
        self.startup_timeout = param("startup_timeout_s", 90.)
        self.seed = param("seed", 0)
        self.health = HealthMonitor({k: param(k + "_stale_s", v) for k, v in
                                    {"scan": 2., "odom": 1., "tf": 2., "camera": 2., "map": 10.}.items()})
        self.stop = StopDetector(param("stop_dwell_s", 1.), self.health.limits["odom"], param("stop_max_gap_s", .25))
        if self.tick_hz <= 0 or self.candidate_limit < 1 or self.plan_timeout <= 0 or self.map_wait <= 0:
            raise ValueError("invalid timer/planning limits")
        if self.config.cancel_timeout_s <= self.stop.dwell + 2/self.tick_hz:
            raise ValueError("cancel timeout must allow stop dwell plus timer margin")
        self.output = Output(Path(param("output_root", "results")) / self.run_id)
        slam_path = Path(param("slam_params_file", "") or bshare / "config/slam.yaml")
        slam_bytes = slam_path.read_bytes()
        self.output.submit((self.output.directory / "slam_params_used.yaml").write_bytes, slam_bytes)
        self.output.json("run_context.json", {"parameters": self.values, "required_target_ids": subset,
            "inventory": inventory, "spawn_pose": self.spawn, "scenarios_file": str(inventory_path),
            "scenarios_sha256": hashlib.sha256(inventory_path.read_bytes()).hexdigest(),
            "slam_params_file": str(slam_path), "slam_sha256": hashlib.sha256(slam_bytes).hexdigest(),
            "runtime_truth_inputs": False, **self.evaluator_contract()})
        self.compute = ThreadPoolExecutor(max_workers=1, thread_name_prefix="frontier_compute")
        self.jobs = []
        self.events = deque()
        self.machine = None
        self.started_waiting = None
        self.map_msg = None
        self.grid = None
        self.map_seq = 0
        self.robot_xy = None
        self.robot_pose = None
        self.revisit_goals = {}
        self.revisit_work = None
        self.wall_map_seq = -1
        self.wall_image_stamp = None
        self.wall_images = deque(maxlen=max(2, math.ceil(10*self.health.limits["camera"])))
        self.wall_summary_future = None
        self.wall_gain = None
        self.wall_counts = Counter(issued=0, arrived=0, rejected=0)
        self.wall_reasons = Counter()
        self.wall_issued_ids = set()
        self.wall_nav_errors = {}
        self.last_sign_turn = None
        self.distance = 0.
        self.previous_odom = None
        self.last_odom_stamp = -1.
        self.operations = []
        self.plans = []
        self.selection = None
        self.validation = None
        self.finish_pending = []
        self.cancel_request = None
        self.stop_generation = 0
        self.stop_pending = False
        self.confirm = None
        self.confirm_token = None
        self.provisional_ids = []
        self.pending_save = None
        self.save_future = None
        self.done = False
        self.final_stop_verified = False
        self.confirm_attempts = self.goal_count = self.goal_switches = self.sweep_failures = 0
        self.last_state = None
        self.last_now = 0.
        self.last_telemetry = -1.
        self.gain_key = None
        self.current_gain = None
        self.final_frontier = {}
        self.shutdown_requested = False
        self.health_was_stale = False
        self.tf = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf, self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, "/mission/state", map_qos)
        self.marker_pub = self.create_publisher(MarkerArray, "/mission/confirmed_markers", map_qos)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(LaserScan, "/scan", lambda m: self.sample("scan", m), qos_profile_sensor_data)
        self.create_subscription(Image, "/inspection_camera/image", lambda m: self.sample("camera", m), qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, "/diagnostics", self.on_diagnostics, 10)
        self.create_subscription(MappedObservation, "/inspection/mapped_observations", self.on_observation, 10)
        self.nav = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.planner = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.spin_client = ActionClient(self, Spin, "/spin")
        self.lifecycle = {name: {"client": self.create_client(GetState, f"/{name}/get_state"),
                                  "future": None, "active": False}
                          for name in ("bt_navigator", "planner_server", "controller_server", "behavior_server")}
        self.lifecycle_poll_at = -1.
        self.timer = self.create_timer(1/self.tick_hz, self.tick)
        self.get_logger().info("Waiting for healthy inputs and Nav2; no mission budget consumed yet")

    def configure_strategy(self, param):
        self.strategy_name = param("strategy", "baseline")
        if self.strategy_name == "baseline":
            self.strategy = BaselineStrategy()
            self.proposed = None
        elif self.strategy_name == "proposed":
            defaults = ProposedStrategy()
            self.strategy = ProposedStrategy(**{f.name: param("proposed." + f.name, getattr(defaults, f.name))
                                                for f in fields(defaults)})
            self.proposed = ProposedReassessment(self, self.strategy, param("proposed.retry_interval_s", 5.))
            self.switched_away = []
            self.switched_goal_reselections = 0
        else:
            raise ValueError("strategy must be 'baseline' or 'proposed'")

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def sample(self, sensor, message):
        stamp, now = seconds(message.header.stamp), self.now()
        previous = self.health.samples.get(sensor)
        self.health.observe(sensor, stamp, now)
        if (sensor == "camera" and self.walls is not None and self.health.samples.get(sensor) != previous):
            self.wall_images.append((stamp, now))

    def on_map(self, message):
        if message.header.frame_id != "map" or message.info.resolution <= 0:
            return
        self.map_msg = message
        self.map_seq += 1
        q = message.info.origin.orientation
        self.grid = (np.asarray(message.data, dtype=np.int16).reshape(message.info.height, message.info.width),
                     message.info.resolution, (message.info.origin.position.x, message.info.origin.position.y, yaw(q)))
        self.sample("map", message)

    def on_odom(self, message):
        now, stamp = self.now(), seconds(message.header.stamp)
        self.sample("odom", message)
        v, w = message.twist.twist.linear, message.twist.twist.angular
        self.stop.observe(stamp, now, math.hypot(v.x, v.y, v.z), math.hypot(w.x, w.y, w.z))
        p = message.pose.pose.position
        if stamp > self.last_odom_stamp and all(math.isfinite(x) for x in (p.x, p.y)):
            if self.previous_odom is not None:
                self.distance += math.dist(self.previous_odom, (p.x, p.y))
            self.previous_odom, self.last_odom_stamp = (p.x, p.y), stamp

    def on_diagnostics(self, message):
        for status in message.status:
            if status.name == "g13/wheel_odometry":
                self.health.odometry_error = status.level >= DiagnosticStatus.ERROR

    def enqueue(self, kind, token=None, **data):
        data.setdefault("received_sim_s", self.now())
        self.events.append((kind, token, data))

    def on_observation(self, message):
        now = self.now()
        if self.machine is None or self.machine.state in TERMINAL:
            return
        stamp_ns = message.observation_header.stamp.sec * 10**9 + message.observation_header.stamp.nanosec
        # Never even read a default pose from invalid B output.
        position = None
        if message.valid:
            p = message.map_pose.position
            position = (p.x, p.y, p.z)
        obs = Observation(stamp_ns, now, message.target_id, message.class_label, message.valid,
            position, message.image_ref, message.header.frame_id, message.observation_header.frame_id, message.invalid_reason)
        if not 0 <= now - stamp_ns/1e9 <= 1. or seconds(message.header.stamp) != seconds(message.observation_header.stamp):
            self.output.log("adapter", {"at": now, "event": "observation_rejected", "reason": "stamp_mismatch_or_age"})
            return
        reason = self.localization.observation_rejection(obs, self.association)
        if reason:
            self.output.log("adapter", {"at": now, "event": "observation_rejected", "reason": reason,
                                       "image_stamp_ns": stamp_ns, "class_label": obs.class_label})
            return
        # A rejected sighting must not repeatedly refresh the reusable quota hold
        # of an exhausted sign and prevent a different sign from claiming it.
        if self.machine.candidate is None and (obs.usable() or self.association.mode == "trust_id"):
            entry = self.attempts.match(obs.class_label, obs.position, obs.target_id)
            reason = self.attempts.trigger_reason(entry, self.robot_pose, now, obs.position)
            incidence = None
            if not reason and not self.confirmed_nearby(obs):
                incidence = self.view_incidence(obs.position)
                if incidence is not None and incidence > self.max_incidence + 1.e-9:
                    reason = "sign_too_oblique"
                    self.attempts.defer(obs.class_label, obs.position, self.robot_pose)
            if reason:
                self.output.log("adapter", {"at": now, "event": "trigger_rejected", "reason": reason,
                    "position": obs.position, "class_label": obs.class_label,
                    "attempts": entry.attempts if entry else 0, "robot_pose": self.robot_pose,
                    "incidence_deg": incidence})
                return
        key = self.association.associate(obs, busy=lambda slot: core_slot_busy(self.machine, slot, now))
        if key is None or key in self.association.registered:
            return
        if self.confirm is not None and self.machine.state == State.CONFIRM and self.confirm_token == self.machine.operation_token:
            if self.confirm.add(key, obs, now):
                self.output.log("observations", {"at": now, "associated_id": key,
                    "confirmation_token": self.confirm_token, "observation": obs})
                evidence = self.confirm.result()
                if evidence:
                    evidence["confirmed_at"] = now
                    self.enqueue(E.CONFIRM_SUCCEEDED, self.confirm_token, evidence=evidence)
                    self.confirm = None
        elif obs.usable() or (not obs.valid and self.association.mode == "trust_id"):
            self.enqueue(E.CANDIDATE, target_id=key, class_label=obs.class_label,
                         position=obs.position, robot_pose=self.robot_pose,
                         fallback_id=key if self.association.mode == "trust_id" else None)

    def confirmed_nearby(self, obs):
        """A confirmed sign of this class is here already; never defer it for a revisit."""
        return obs.position is not None and any(
            label == obs.class_label and math.dist(position, obs.position) <= self.association.radius
            for label, position in self.association.instances.values())

    def view_incidence(self, position):
        """Camera angle off the board's normal, or None (no map, pose or single wall line)."""
        if position is None or self.grid is None or self.robot_pose is None:
            return None
        x, y, heading = self.robot_pose
        camera = (x + math.cos(heading) * self.camera_x - math.sin(heading) * self.camera_y,
                  y + math.sin(heading) * self.camera_x + math.cos(heading) * self.camera_y)
        return view_incidence_deg(*self.grid, camera, position[:2])

    def submit(self, function, args, callback):
        # Workers receive snapshots only. They NEVER call ROS or the mission core.
        self.jobs.append((self.compute.submit(function, *args), callback))

    def pump_jobs(self):
        pending, self.jobs = self.jobs, []
        for future, callback in pending:
            if future.done():
                try:
                    callback(future.result())
                except Exception as error:
                    self.output.log("adapter", {"at": self.now(), "event": "worker_error", "error": str(error)})
                    self.enqueue(E.FATAL, error=str(error))
            else:
                self.jobs.append((future, callback))

    def refresh_tf(self, now):
        if self.pending_save is None:
            self.observe_map_odom(now)
        try:
            transform = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            self.robot_xy = (transform.transform.translation.x, transform.transform.translation.y)
            self.robot_pose = (*self.robot_xy, yaw(transform.transform.rotation))
            self.health.observe("tf", seconds(transform.header.stamp), now)
        except TransformException:
            self.robot_xy = None
            self.robot_pose = None

    def observe_map_odom(self, now):
        try:
            sample = self.tf.lookup_transform("map", "odom", rclpy.time.Time())
            stamp = seconds(sample.header.stamp)
            if abs(now - stamp) <= self.health.limits["tf"]:
                if self.map_odom_stamp is not None and stamp <= self.map_odom_stamp:
                    return  # A cached sample cannot establish a fresh settling interval.
                t = sample.transform
                self.map_odom_stamp = stamp
                self.localization.observe(self, now, SE2(t.translation.x, t.translation.y, yaw(t.rotation)))
                return
        except TransformException:
            pass
        self.map_odom_stamp = None
        self.localization.observe(self, now, None)  # Existing TF health policy handles outages.

    def update_wall_coverage(self, now):
        if self.walls is None or self.grid is None or self.robot_pose is None:
            return
        if self.wall_map_seq != self.map_seq:
            self.wall_map_seq = self.map_seq
            self.submit(self.walls.update_map, (*self.grid, self.robot_xy), lambda _: None)
        # Associate each fresh image with its actual camera pose. A stopped camera
        # cannot credit newly rotated views. Retain frames briefly when their TF
        # is still in flight; a newer image must not erase an unprocessed one.
        for _ in range(len(self.wall_images)):
            stamp, receipt = self.wall_images.popleft()
            if (stamp < self.machine.start_time or not 0 <= now-stamp <= self.health.limits["camera"]
                    or not 0 <= now-receipt <= self.health.limits["camera"]):
                continue
            try:
                tf = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time(nanoseconds=round(stamp*1e9)))
            except TransformException:
                self.wall_images.append((stamp, receipt))
                continue
            self.wall_image_stamp = stamp
            pose = (tf.transform.translation.x, tf.transform.translation.y, yaw(tf.transform.rotation))
            self.output.log("telemetry", {"event": "camera_view_pose", "image_stamp": stamp,
                "at": now, "receipt": receipt, "robot_pose": pose, "map_seq": self.map_seq})
            self.submit(self.walls.observe, (pose, True), lambda _: None)

    def tick(self):
        if self.done:
            return
        now = self.now()
        if now < self.last_now:
            # The pure core forbids reversing time. Terminate at its last time,
            # cancel actions, and never reinterpret new-epoch odometry as a stop.
            self.enqueue(E.FATAL, error="simulation_clock_reversed_restart_required")
            self.stop.reset(self.last_now)
            now = self.last_now
        self.last_now = now
        self.refresh_tf(now)
        self.pump_jobs()
        health_reasons = self.health.reasons(now)
        if self.robot_xy is None and "tf:missing" not in health_reasons:
            health_reasons.append("tf:unavailable")
        if self.machine is None:
            self.poll_lifecycle(now)
            if self.started_waiting is None and now > 0:
                self.started_waiting = now
            ready = (not health_reasons and all(s["active"] for s in self.lifecycle.values()) and
                     all(c.server_is_ready() for c in (self.nav, self.planner, self.spin_client)))
            if ready:
                self.machine = MissionMachine(self.association.required, self.config, self.strategy,
                                              start_time=now, attempts=self.attempts)
                self.distance = 0.
                self.enqueue(E.SYSTEM_READY)
                self.get_logger().info(f"Ready at simulation time {now:.3f}")
            elif self.pending_save is None and self.started_waiting is not None and now-self.started_waiting >= self.startup_timeout:
                self.begin_stop()
                self.pending_save = {"completed": False, "reason": "startup_not_ready", "health": health_reasons}
                self.save_deadline = now + self.config.cancel_timeout_s
            elif self.pending_save is None and self.shutdown_requested:
                self.begin_stop()
                self.pending_save = {"completed": False, "reason": "operator_shutdown_before_ready"}
                self.save_deadline = now + self.config.cancel_timeout_s
            if not ready and self.pending_save is None:
                return
        self.update_finish(now)
        self.update_plans(now)
        self.update_cancel(now)
        if self.machine is not None and self.machine.state not in TERMINAL:
            self.update_wall_coverage(now)
            if self.shutdown_requested:
                self.enqueue(E.FATAL, error="operator_shutdown")
                self.shutdown_requested = False
            # Repeated high-priority SENSOR_STALE would suppress TICK/cancel
            # receipts. Report edges so recovery remains bounded.
            if health_reasons and not self.health_was_stale:
                self.enqueue(E.SENSOR_STALE, reasons=health_reasons)
            elif not health_reasons and self.machine.state == State.HALT_RECOVER and not self.machine.recovery_healthy:
                self.enqueue(E.SENSOR_RECOVERED)
            self.health_was_stale = bool(health_reasons)
            if self.confirm and now >= self.confirm.deadline:
                self.enqueue(E.CONFIRM_FAILED, self.confirm_token, reason="insufficient_or_inconsistent_evidence",
                             robot_pose=self.robot_pose)
                self.confirm = None
            for op in self.operations:
                if (op["kind"] == "nav" and not op["terminal"] and not op["cancel_requested"] and
                        not op["timeout_reported"] and now >= op["deadline"]):
                    op["timeout_reported"] = True
                    self.enqueue(E.NAV_TIMEOUT, op["token"])
            self.update_gain()
            self.enqueue(E.TICK, current_gain_m2=self.current_gain, robot_pose=self.robot_pose,
                current_wall_length_m=self.wall_gain, wall_gain_goal_id=self.gain_key[1] if self.gain_key else None,
                wall_gain_nav_token=self.gain_key[2] if self.gain_key else None,
                **(self.proposed.tick_data(now) if self.proposed is not None else {}))
            batch = [Event(kind, now, token, data) for kind, token, data in self.events]
            self.events.clear()
            for event in batch:
                self.output.log("events", event)
            old_goal = self.machine.goal
            step = self.machine.dispatch_many(batch)  # ONLY dispatch site/thread.
            for record in step.records:
                self.output.log("transitions", record)
                if record.reason == "strategy_requested_switch":
                    self.goal_switches += 1
            if self.proposed is not None:
                self.proposed.observe(step, now)
                self.update_switch_history(step, old_goal, now)
                self.proposed.schedule(now)
            self.publish_state(now)
            for action in step.actions:  # Never inside dispatch.
                self.execute(action)
        else:
            self.events.clear()
        if now-self.last_telemetry >= 1. and self.grid is not None:
            self.last_telemetry = now
            self.output.log("telemetry", {"at": now, "robot_xy": self.robot_xy, "robot_pose": self.robot_pose,
                "distance_m": self.distance,
                "known_area_m2": float(np.count_nonzero(self.grid[0] >= 0)*self.grid[1]**2), "health": health_reasons})
        if self.pending_save is not None and self.save_future is None:
            verified = self.all_terminal() and self.stop.stopped(now)
            if verified or now >= self.save_deadline:
                if self.proposed is not None and self.proposed.computing:
                    return  # Account for the last worker result before freezing summary.
                if self.walls is not None:
                    if self.wall_summary_future is None:
                        self.wall_summary_future = self.compute.submit(self.walls.summary)
                    if not self.wall_summary_future.done():
                        return
                    self.output.log("adapter", {"at": now, "event": "wall_coverage_summary",
                        **self.wall_summary_future.result(), "counts": dict(self.wall_counts),
                        "rejection_reasons": dict(self.wall_reasons)})
                self.final_stop_verified = verified
                self.output.log("nav_goals", {"at": now, "event": "final_stop_check", "verified": verified,
                    "all_terminal": self.all_terminal(), "dwell_start": self.stop.since, "odom_stamp": self.stop.last})
                self.save_future = self.output.final(self.summary(now), self.register, self.grid)
        if self.save_future is not None and self.save_future.done():
            try:
                self.save_future.result()
            except Exception as error:
                self.get_logger().error(f"Result save failed: {error}")
            self.done = True

    def update_switch_history(self, step, old_goal, now):
        for record in step.records:
            if record.reason == "strategy_requested_switch":
                # Mark the outgoing operation before STOP can cancel it. Its
                # result callback can precede the measured-stop acknowledgement.
                cancel = next(a for a in record.actions if a.kind == A.CANCEL_NAV)
                for op in reversed(self.operations):
                    if op["kind"] == "nav" and op["token"] == cancel.data["nav_token"]:
                        op["switch_cancel"] = True
                        break
            elif record.reason == "strategy_switch_applied":
                self.submit(self.selector.defer, (old_goal.data, now), lambda _: None)
                self.switched_away.append(old_goal)
            elif record.reason == "goal_selected" and self.switched_away:
                goal = next(a.data["goal"] for a in record.actions if a.kind == A.SEND_NAV)
                if goal.data.kind != "frontier":
                    continue
                # A normal selection assigns a fresh goal_id even at the same
                # position. Use the shared cooldown neighbourhood for attribution.
                for previous in reversed(self.switched_away):
                    separation = math.hypot(goal.data.x-previous.data.x, goal.data.y-previous.data.y)
                    if separation < self.selector.settings.visit_radius:
                        self.switched_goal_reselections += 1
                        self.output.log("adapter", {"event": "switched_goal_reselected", "at": now,
                            "goal": goal, "previous_goal": previous, "count": self.switched_goal_reselections})
                        break

    def poll_lifecycle(self, now):
        if now < self.lifecycle_poll_at:
            return
        self.lifecycle_poll_at = now + 1.
        for state in self.lifecycle.values():
            client = state["client"]
            if client.service_is_ready() and (state["future"] is None or state["future"].done()):
                state["future"] = client.call_async(GetState.Request())
                def done(future, state=state):
                    state["active"] = future.exception() is None and future.result().current_state.id == 3
                state["future"].add_done_callback(done)

    def execute(self, action):
        kind, token, data = action.kind, action.token, action.data
        if kind == A.SELECT_GOAL:
            request = {"token": token, "deadline": self.now()+self.config.selection_timeout_s-2/self.tick_hz,
                       "candidates": None, "index": 0, "planning": False}
            self.selection = request
            failed = data.get("failed_goal")
            if failed and failed.data.kind == "wall_view":
                self.wall_reject(failed.data, self.wall_nav_errors.pop(failed.goal_id, "navigation_timeout"))
            elif failed and failed.data.kind != "revisit":
                self.submit(self.selector.defer, (failed.data, self.now()), lambda _: None)
            self.start_selection(request)
        elif kind == A.SEND_NAV:
            self.start_navigation(token, data["goal"])
        elif kind == A.START_SWEEP:
            goal = Spin.Goal()
            viewpoint = data.get("goal")
            wall_arc = viewpoint is not None and viewpoint.data.kind == "wall_view"
            goal.target_yaw = float(viewpoint.data.arc_rad if wall_arc else self.sweep_angle)
            goal.time_allowance = Duration(seconds=max(.1, data["deadline"]-self.now()-2/self.tick_hz)).to_msg()
            self.send_motion("spin", token, goal, data.get("goal"))
        elif kind == A.START_TURN:
            if data["mode"] == "wall_start":
                self.restore_wall_start(token, data)
            else:
                self.start_turn(token, data)
        elif kind == A.FINISH_WALL_VIEW:
            self.submit(self.walls.finish, (data["goal"].data, data["swept"]), lambda _: None)
            self.output.log("adapter", {"at": self.now(), "event": "wall_sweep_finished", **data})
            if not data["swept"]:
                self.wall_reject(data["goal"].data, data["reason"])
        elif kind == A.STOP:
            self.begin_stop()
        elif kind == A.CANCEL_NAV:
            self.begin_stop()
            self.cancel_request = (token, self.now()+self.config.cancel_timeout_s)
        elif kind == A.START_CONFIRM:
            self.confirm_token = token
            self.confirm_attempts += 1
            self.log_confirm_heading(token, data)
            self.confirm = ConfirmationEvidence(data["target_id"], self.association.required[data["target_id"]],
                self.now(), data["deadline"], self.minimum, self.spread)
        elif kind == A.STORE_PROVISIONAL:
            key = data["target_id"]
            evidence = data["evidence"]
            self.association.mark_provisional(key, evidence["position"])
            self.provisional_ids.append(key)
            self.output.log("nav_goals", {"at": self.now(), "event": "provisional_stored",
                "target_id": key, "confirmed_at": evidence["confirmed_at"], "position": evidence["position"],
                "confirm_distance_m": data["confirm_distance_m"]})
        elif kind == A.DISCARD_PROVISIONAL:
            self.output.log("nav_goals", {"at": self.now(), "event": "provisional_discarded",
                "target_id": data["target_id"]})
        elif kind == A.SUBMIT_REGISTRATION:
            evidence = data["evidence"]
            key, source = data["target_id"], data["confirm_source"]
            if source == "far_fallback" and key in self.association.registered:
                # A near registration can already be accepted when a
                # terminal event takes priority over its acknowledgement in the core.
                self.output.log("nav_goals", {"at": self.now(), "event": "provisional_discarded",
                    "target_id": key, "reason": "near_registration_already_accepted"})
                return
            position = evidence["position"]
            jump = self.localization.detector.active
            active_jump_corrected = source == "far_fallback" and self.localization.enabled and jump is not None
            if active_jump_corrected:
                # Settled jumps have already reframed the evidence in the core.
                # A terminal event can arrive before this jump settles.
                position = jump.correction.position(position)
            x, y, z = position
            result = self.register.register(Confirmation(key, evidence["count"],
                evidence["transform_valid"], "map", x, y, evidence["confirmed_at"],
                evidence["class_label"], z, evidence["image_refs"][-1], tuple(evidence["image_refs"]),
                confirm_source=source, confirm_distance_m=data["confirm_distance_m"]))
            if result.accepted:
                self.association.mark_registered(key, (x, y, z))
                self.publish_markers()
            if source == "far_fallback":
                self.output.log("nav_goals", {"at": self.now(), "event":
                    "far_fallback_registered" if result.accepted else "far_fallback_rejected",
                    "target_id": key, "reason": result.reason, "position": position,
                    "active_jump_corrected": active_jump_corrected, "localization_epoch": self.register.localization_epoch,
                    "confirmed_at": evidence["confirmed_at"], "confirm_distance_m": data["confirm_distance_m"]})
            else:
                self.enqueue(E.REGISTRATION_RESULT, token, accepted=result.accepted, reason=result.reason,
                             robot_pose=self.robot_pose)
        elif kind == A.VALIDATE_GOAL:
            self.start_validation(token, data["goal"])
        elif kind == A.SAVE_RESULT:
            self.pending_save = dict(data)
            self.save_deadline = self.now()+self.config.cancel_timeout_s
            self.begin_stop()

    def selection_alive(self, request):
        return (self.selection is request and self.machine is not None and self.machine.selection_token == request["token"] and
                self.machine.state == State.EXPLORE and self.machine.phase == Phase.SELECTING and
                self.machine.cancel_token is None and self.pending_save is None)

    def start_turn(self, token, data):
        mode, position = data["mode"], data["position"]
        pose = self.robot_pose
        desired = None
        reason = None
        if pose is None or position is None:
            reason = "pose_or_sign_position_missing"
        elif mode == "retry":
            desired = retry_yaw(pose, position, self.retry_offset, **self.retry_camera)
            if desired is None:
                reason = "full_sign_would_not_fit"
        else:
            desired = aim_yaw(pose, position, self.camera_x, self.camera_y)
            if desired is None:
                reason = "aim_geometry_unavailable"
        delta = None if desired is None else relative_yaw(desired, pose[2])
        if mode == "align" and delta is not None and abs(delta) < self.turn_threshold:
            reason = "within_alignment_tolerance"
        command = None if reason else compensated_turn(delta, self.turn_overshoot)
        self.last_sign_turn = {"token": token, "mode": mode, "target_id": data["target_id"],
            "position": position, "start_pose": pose, "requested_yaw": desired, "relative_yaw": delta,
            "commanded_yaw": command, "outcome": "skipped" if reason else "pending"}
        self.output.log("nav_goals", {"at": self.now(), "event": "sign_turn", **self.last_sign_turn,
                                     "reason": reason})
        if reason:
            self.enqueue(E.TURN_SKIPPED, token, reason=reason)
            return
        goal = Spin.Goal()
        goal.target_yaw = float(command)
        goal.time_allowance = Duration(seconds=max(.1, data["deadline"]-self.now()-2/self.tick_hz)).to_msg()
        self.send_motion("turn", token, goal, self.machine.goal)

    def restore_wall_start(self, token, data):
        if self.robot_pose is None:
            self.enqueue(E.TURN_FAILED, token, reason="wall_start_tf_unavailable")
            return
        goal = data["goal"]
        delta = relative_yaw(goal.data.yaw, self.robot_pose[2])
        skip = abs(delta) <= self.wall_start_tolerance
        command = None if skip else compensated_turn(delta, self.turn_overshoot)
        self.output.log("nav_goals", {"at": self.now(), "event": "restore_arc_start",
                                     "token": token, "goal": goal, "relative_yaw": delta,
                                     "commanded_yaw": command})
        if skip:
            self.enqueue(E.TURN_SKIPPED, token, reason="already_at_arc_start")
            return
        request = Spin.Goal()
        request.target_yaw = float(command)
        request.time_allowance = Duration(seconds=max(.1, data["deadline"]-self.now()-2/self.tick_hz)).to_msg()
        self.send_motion("arc_reset", token, request, goal)

    def revisit_displacement(self, candidate, entry):
        """Where the robot actually stopped, relative to the failed view and the sign."""
        pose, failed = self.robot_pose, entry.failed_pose
        planned = None if failed is None else math.dist((candidate.x, candidate.y), failed[:2])
        moved = None if pose is None or failed is None else math.dist(pose[:2], failed[:2])
        displaced = planned is not None and planned > 1.e-6  # Else the original-pose fallback.
        return {"planned_displacement_m": planned, "arrival_displacement_m": moved,
                "arrival_sign_range_m": None if pose is None else math.dist(pose[:2], entry.position[:2]),
                "original_pose_fallback": not displaced,
                "displacement_short": displaced and moved is not None and moved + 1.e-9 < self.revisit_shift}

    def log_confirm_heading(self, token, data):
        position = data.get("position")
        pose = self.robot_pose
        bearing = None if pose is None or position is None else aim_yaw(pose, position, self.camera_x, self.camera_y)
        entry = self.attempts.match(data["class_label"], position, data["target_id"])
        self.output.log("nav_goals", {"at": self.now(), "event": "confirmation_started",
            "token": token, "target_id": data["target_id"], "class_label": data["class_label"],
            "attempt": entry.attempts if entry else None, "mode": data["mode"],
            "far": data.get("far"), "far_attempts": entry.far_attempts if entry else None,
            "position": position, "robot_pose": pose, "deadline": data["deadline"],
            "alignment_error_deg": None if bearing is None else math.degrees(relative_yaw(bearing, pose[2])),
            "preceding_turn": self.last_sign_turn})
        self.last_sign_turn = None

    def start_selection(self, request):
        if self.grid is None or self.robot_xy is None:
            self.enqueue(E.NO_GOAL, request["token"])
            return
        if self.finish_pending:
            request["waiting_finish"] = True
            return
        request["waiting_finish"] = False
        snapshot = self.grid
        self.submit(self.selector.select, (*snapshot, self.robot_xy, self.now()),
                    lambda result: self.selected_candidates(request, result))

    def selected_candidates(self, request, result):
        if not self.selection_alive(request):
            return
        candidates, info = result
        self.final_frontier = info
        self.output.log("adapter", {"at": self.now(), "event": "frontier_selection", "token": request["token"], "info": info})
        request["candidates"] = candidates[:self.candidate_limit]
        request["additional_frontiers"] = len(candidates) > self.candidate_limit
        self.next_candidate(request)

    def selection_done(self, request, more=False):
        if self.selection_alive(request):
            self.selection = None
            self.enqueue(E.SELECT_MORE if more else E.NO_GOAL, request["token"])

    def selection_has_more(self, request):
        return bool(self.revisit_work or self.attempts.pending_revisit() or
                    request.get("additional_frontiers") or request.get("wall_search"))

    def wall_reject(self, candidate, reason):
        self.wall_counts["rejected"] += 1
        self.wall_reasons[reason] += 1
        self.output.log("adapter", {"at": self.now(), "event": "wall_view_rejected",
                                    "candidate": candidate, "reason": reason})

    def select_wall(self, request):
        if self.walls is None:
            self.selection_done(request)
            return
        request["wall_search"] = True
        asked_wall, asked_sim = time.monotonic(), self.now()
        def search(robot_xy, clearance):
            started = time.perf_counter()
            found = self.walls.candidates(robot_xy, clearance)
            return found, time.perf_counter() - started
        def ranked(result):
            candidates, compute_s = result
            wanted = self.selection_alive(request)
            # Latency includes queueing behind camera-coverage updates on the
            # single compute worker; it must fit the selection deadline.
            self.output.log("adapter", {"at": self.now(), "event": "wall_selection",
                "token": request.get("token"), "compute_wall_s": compute_s,
                "latency_wall_s": time.monotonic()-asked_wall, "latency_sim_s": self.now()-asked_sim,
                "candidates": len(candidates), "still_wanted": wanted})
            if not wanted:
                return
            if self.revisit_work or self.attempts.pending_revisit():
                self.selection_done(request, more=True)
            elif candidates:
                request.update(candidates=candidates[:self.candidate_limit], index=0)
                self.next_candidate(request)
            else:
                self.selection_done(request)
        self.submit(search, (self.robot_xy, self.selector.settings.clearance), ranked)

    def supplement(self, request):
        """Ordinary frontiers and laser cleanup have first claim on selection."""
        if self.revisit_work is not None or self.attempts.pending_revisit():
            if self.now()+1/self.tick_hz >= request["deadline"]:
                self.selection_done(request, more=True)
                return
            if self.revisit_work is None:
                entry = self.attempts.next_revisit()
                self.revisit_work = {"entry": entry, "rejected": set()}
                self.output.log("adapter", {"at": self.now(), "event": "revisit_requested", "entry": entry})
            work = self.revisit_work
            entry = work["entry"]
            if self.attempts.match(entry.class_label, entry.position, entry.fallback_id) is not entry or not self.attempts.can_attempt(entry):
                self.revisit_work = None
                self.selection_done(request, more=True)
                return
            request["revisit"] = entry
            request["revisit_frame"] = self.localization.stable_stamp_ns
            def candidates_ready(candidates):
                if not self.selection_alive(request):
                    return
                if request["revisit_frame"] != self.localization.stable_stamp_ns:
                    self.selection_done(request, more=True)
                    return
                candidates = [c for c in candidates if (c.x, c.y) not in work["rejected"]]
                request.update(candidates=candidates, index=0)
                if not candidates:
                    self.revisit_work = None
                    self.output.log("adapter", {"at": self.now(), "event": "revisit_skipped",
                        "reason": "all_plans_rejected" if work["rejected"] else "no_safe_reachable_pose",
                        "entry": entry})
                self.next_candidate(request)
            generate = partial(revisit_viewpoints, clearance=self.selector.settings.clearance,
                shift_m=self.revisit_shift, arrival_tolerance_m=self.revisit_arrival_tolerance,
                min_range_m=self.revisit_min_range, cam_x=self.camera_x, cam_y=self.camera_y,
                max_range_m=self.attempts.max_range_m)
            # A settlement can reframe the live entry while this job is running.
            self.submit(generate, (*self.grid, self.robot_xy, replace(entry)), candidates_ready)
        else:
            self.select_wall(request)

    def next_candidate(self, request):
        if not self.selection_alive(request):
            return
        if self.now() >= request["deadline"]:
            self.selection_done(request, self.selection_has_more(request))
            return
        if request["index"] >= len(request["candidates"]):
            if request.get("additional_frontiers") or request.get("wall_search"):
                self.selection_done(request, more=True)
            else:
                self.supplement(request)
            return
        candidate = request["candidates"][request["index"]]
        request["index"] += 1
        request["planning"] = True
        if candidate.kind == "wall_view":
            if self.now()+1/self.tick_hz >= request["deadline"]:
                self.selection_done(request, more=True)
                return
            def claimed(ok):
                if not self.selection_alive(request):
                    if ok:
                        self.wall_reject(candidate, "selection_interrupted_before_plan")
                    return
                if not ok:
                    self.next_candidate(request)
                    return
                if self.now() >= request["deadline"]:
                    self.wall_reject(candidate, "selection_deadline_before_plan")
                    self.selection_done(request, more=True)
                    return
                def wall_plan(ok, distance, reason):
                    if not self.selection_alive(request):
                        self.wall_reject(candidate, "selection_interrupted_during_plan")
                        return
                    if ok:
                        self.selection = None
                        goal = Goal(f"wall_view_{request['token']}_{request['index']}", candidate)
                        self.enqueue(E.GOAL_SELECTED, request["token"], goal=goal)
                    else:
                        self.wall_reject(candidate, reason or "planner_rejected")
                        self.next_candidate(request)
                self.plan(candidate, min(request["deadline"], self.now()+self.plan_timeout), wall_plan)
            self.submit(self.walls.claim, (candidate,), claimed)
            return
        def planned(ok, distance, reason):
            if not self.selection_alive(request):
                return
            request["planning"] = False
            if candidate.kind == "revisit":
                entry = request["revisit"]
                if request["revisit_frame"] != self.localization.stable_stamp_ns:
                    self.selection_done(request, more=True)
                    return
                if ok:
                    self.revisit_work = None
                    self.selection = None
                    goal = Goal(f"revisit_{request['token']}", candidate)
                    self.revisit_goals[goal.goal_id] = entry
                    self.enqueue(E.GOAL_SELECTED, request["token"], goal=goal)
                else:
                    self.revisit_work["rejected"].add((candidate.x, candidate.y))
                    self.output.log("adapter", {"at": self.now(), "event": "revisit_pose_rejected",
                        "entry": entry, "pose": candidate, "reason": reason})
                    self.next_candidate(request)
                return
            def checked(cost_reason):
                if not self.selection_alive(request):
                    return
                if ok and cost_reason is None:
                    self.selection = None
                    self.enqueue(E.GOAL_SELECTED, request["token"], goal=Goal(f"frontier_{request['token']}_{request['index']}", candidate))
                else:
                    self.output.log("adapter", {"at": self.now(), "event": "candidate_rejected", "reason": reason or cost_reason})
                    self.submit(self.selector.defer, (candidate, self.now()), lambda _: self.next_candidate(request))
            self.submit(self.selector.cleanup_cost_reason, (candidate, distance), checked)
        self.plan(candidate, min(request["deadline"], self.now()+self.plan_timeout), planned)

    def target(self, candidate):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = float(candidate.x), float(candidate.y)
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(candidate.yaw/2), math.cos(candidate.yaw/2)
        return pose

    def plan(self, candidate, deadline, callback):
        request = {"deadline": deadline, "callback": callback, "handle": None, "done": False}
        self.plans.append(request)
        goal = ComputePathToPose.Goal()
        goal.goal, goal.planner_id = self.target(candidate), "GridBased"
        def accepted(future):
            try:
                handle = future.result()
                request["handle"] = handle
                if not handle.accepted:
                    self.plan_done(request, False, None, "planner_rejected")
                elif request["done"]:
                    handle.cancel_goal_async()
                else:
                    handle.get_result_async().add_done_callback(finished)
            except Exception as error:
                self.plan_done(request, False, None, str(error))
        def finished(future):
            try:
                response = future.result()
                poses = response.result.path.poses
                ok = response.status == 4 and response.result.error_code == 0 and bool(poses)
                distance = sum(math.hypot(b.pose.position.x-a.pose.position.x, b.pose.position.y-a.pose.position.y)
                               for a, b in zip(poses, poses[1:])) if ok else None
                self.plan_done(request, ok, distance, None if ok else "path_failed")
            except Exception as error:
                self.plan_done(request, False, None, str(error))
        self.planner.send_goal_async(goal).add_done_callback(accepted)

    def plan_done(self, request, ok, distance, reason):
        if request["done"]:
            return
        request["done"] = True
        if self.now() >= request["deadline"]:
            ok, reason = False, "planner_timeout"
        request["callback"](ok, distance, reason)

    def update_plans(self, now):
        for request in self.plans:
            if not request["done"] and now >= request["deadline"]:
                if request["handle"] and request["handle"].accepted:
                    request["handle"].cancel_goal_async()
                self.plan_done(request, False, None, "planner_timeout")
        self.plans = [p for p in self.plans if not p["done"]]
        request = self.selection
        if request and self.selection_alive(request):
            if now >= request["deadline"]:
                self.selection_done(request, self.selection_has_more(request))
            elif request.get("waiting_finish") and not self.finish_pending:
                self.start_selection(request)

    def start_validation(self, token, goal):
        self.validation = token
        def gained(gain):
            if self.machine.validation_token != token:
                return
            if gain < self.selector.settings.minimum_gain_m2:
                self.enqueue(E.GOAL_VALIDATED, token, valid=False)
                return
            def planned(ok, distance, reason):
                if self.machine.validation_token == token:
                    self.enqueue(E.GOAL_VALIDATED, token, valid=bool(ok))
            self.plan(goal.data, self.machine.validation_deadline-1/self.tick_hz, planned)
        if self.grid is None:
            self.enqueue(E.GOAL_VALIDATED, token, valid=False)
        elif goal.data.kind == "wall_view":
            def remaining(length):
                if self.machine.validation_token != token:
                    return
                # Same threshold as when the viewpoint was first chosen.
                if length <= 0. or length + 1.e-9 < self.wall_settings.min_gain_m:
                    self.enqueue(E.GOAL_VALIDATED, token, valid=False)
                    return
                self.plan(goal.data, self.machine.validation_deadline-1/self.tick_hz,
                    lambda ok, distance, reason: self.enqueue(E.GOAL_VALIDATED, token, valid=ok))
            self.submit(self.walls.remaining_gain, (goal.data,), remaining)
        elif goal.data.kind == "revisit":
            entry = self.revisit_goals.get(goal.goal_id)
            if not entry or self.attempts.match(entry.class_label, entry.position, entry.fallback_id) is not entry or not self.attempts.can_attempt(entry):
                self.enqueue(E.GOAL_VALIDATED, token, valid=False)
            else:
                self.plan(goal.data, self.machine.validation_deadline-1/self.tick_hz,
                    lambda ok, distance, reason: self.enqueue(E.GOAL_VALIDATED, token, valid=ok))
        else:
            self.submit(visible_unknown_area, (*self.grid, (goal.data.x, goal.data.y), self.selector.settings.gain_radius), gained)

    def update_gain(self):
        goal = self.machine.goal
        if goal is None or self.grid is None or self.machine.phase != Phase.NAVIGATING or goal.data.kind == "revisit":
            self.current_gain = self.wall_gain = self.gain_key = None
            return
        is_wall = goal.data.kind == "wall_view"
        key = (self.map_seq, goal.goal_id, self.machine.nav_token, self.wall_image_stamp if is_wall else None)
        if key != self.gain_key:
            same_goal = self.gain_key is not None and self.gain_key[1:3] == key[1:3]
            if not same_goal:
                self.wall_gain = self.current_gain = None
            self.gain_key = key
            if is_wall:
                def wall_gain(gain):
                    if self.gain_key is not None and self.gain_key[1:3] == key[1:3]:
                        self.wall_gain = gain
                self.submit(self.walls.remaining_gain, (goal.data,), wall_gain)
            else:
                self.submit(visible_unknown_area, (*self.grid, (goal.data.x, goal.data.y), self.selector.settings.gain_radius),
                            lambda gain: setattr(self, "current_gain", gain) if self.gain_key == key else None)

    def start_navigation(self, token, goal):
        def begun(before):
            if self.machine.nav_token != token or self.machine.cancel_token is not None or self.machine.state in TERMINAL:
                return
            request = NavigateToPose.Goal()
            request.pose = self.target(goal.data)
            self.send_motion("nav", token, request, goal, before)
        if goal.data.kind in ("wall_view", "revisit"):
            begun(None)
        else:
            self.submit(self.selector.begin, (goal.data, *self.grid), begun)

    def send_motion(self, kind, token, request, goal, before=None):
        if any(not op["terminal"] for op in self.operations):
            self.enqueue(E.FATAL, error="overlapping_motion_prevented")
            return
        # STOP can be emitted immediately before a resumed sweep. Defer sending
        # that new motion until the measured stop barrier has really completed.
        op = {"kind": kind, "token": token, "goal": goal, "before": before,
              "distance": self.distance, "handle": None, "terminal": False,
              "cancel_requested": False, "cancel_sent": False, "sent": False, "request": request,
              "deadline": self.machine.goal_started_at+self.config.navigation_timeout_s,
              "timeout_reported": False,
              "generation": self.stop_generation}
        self.operations.append(op)
        if not self.stop_pending:
            self.launch_motion(op)

    def launch_motion(self, op):
        op["sent"] = True
        self.stop_pending = False
        if op["kind"] == "nav":
            self.goal_count += 1
            if op["goal"].data.kind == "wall_view" and op["goal"].goal_id not in self.wall_issued_ids:
                self.wall_issued_ids.add(op["goal"].goal_id)
                self.wall_counts["issued"] += 1
        self.output.log("nav_goals", {"at": self.now(), "event": "sent", "kind": op["kind"], "token": op["token"],
            "goal": op["goal"], "target_yaw": getattr(op["request"], "target_yaw", None)})
        client = self.nav if op["kind"] == "nav" else self.spin_client
        def accepted(future):
            try:
                handle = future.result()
                op["handle"] = handle
                if not handle.accepted:
                    self.motion_finished(op, 6, "goal_rejected")
                    return
                handle.get_result_async().add_done_callback(finished)
                if op["cancel_requested"] or op["generation"] != self.stop_generation:
                    self.cancel_motion(op)
            except Exception as error:
                self.output.log("nav_goals", {"at": self.now(), "event": "acceptance_unknown", "error": str(error), "token": op["token"]})
                self.enqueue(E.FATAL, error="motion_acceptance_unknown")
        def finished(future):
            try:
                response = future.result()
                self.motion_finished(op, response.status, getattr(response.result, "error_code", 0))
            except Exception as error:
                # A lost result is NOT proof of terminal action state.
                self.output.log("nav_goals", {"at": self.now(), "event": "result_unavailable", "error": str(error), "token": op["token"]})
                self.enqueue(E.FATAL, error="motion_result_unavailable")
        client.send_goal_async(op["request"]).add_done_callback(accepted)

    def motion_finished(self, op, status, error):
        if op["terminal"]:
            return
        op["terminal"] = True
        success = status == 4 and error == 0
        self.output.log("nav_goals", {"at": self.now(), "event": "finished", "kind": op["kind"],
            "token": op["token"], "goal": op["goal"], "status": status, "error": error,
            "cancel_requested": op["cancel_requested"]})
        if op["kind"] == "nav" and op["goal"].data.kind == "wall_view":
            if not op["cancel_requested"]:
                if success:
                    self.wall_counts["arrived"] += 1
                else:
                    self.wall_nav_errors[op["goal"].goal_id] = f"navigation_status_{status}_error_{error}"
                self.enqueue(E.NAV_ARRIVED if success else E.NAV_FAILED, op["token"])
            self.output.log("adapter", {"at": self.now(), "event": "wall_navigation_finished",
                "goal": op["goal"], "status": status, "error": error, "cancel_requested": op["cancel_requested"]})
        elif op["kind"] == "nav" and op["goal"].data.kind == "revisit":
            entry = self.revisit_goals[op["goal"].goal_id]
            if not op["cancel_requested"]:
                key, reason = None, error
                if success:
                    incidence = self.view_incidence(entry.position)
                    if self.localization.reject_trigger():
                        reason = "localization_unstable"
                    elif (self.attempts.match(entry.class_label, entry.position, entry.fallback_id) is not entry
                            or not self.attempts.can_attempt(entry, self.robot_pose)):
                        reason = "entry_released_or_attempt_limit"
                    elif incidence is not None and incidence > self.max_incidence + 1.e-9:
                        reason = "sign_too_oblique"
                    else:
                        key = self.association.claim_revisit(entry.class_label, entry.position, entry.fallback_id,
                            self.now(), lambda slot: core_slot_busy(self.machine, slot, self.now()))
                        reason = self.association.last_reason or (None if key is not None else "no_slot")
                self.output.log("adapter", {"at": self.now(), "event": "revisit_arrival" if success else "revisit_navigation_failed",
                    "entry": entry, "target_id": key, "reason": reason, **self.revisit_displacement(op["goal"].data, entry)})
                data = dict(position=entry.position, class_label=entry.class_label, robot_pose=self.robot_pose)
                if key is not None:
                    # Without a live slot the core must see no target at all:
                    # a None value could match a legacy None ID.
                    data.update(target_id=key, fallback_id=key if self.association.mode == "trust_id" else None)
                self.enqueue(E.NAV_ARRIVED if success else E.NAV_FAILED, op["token"], **data)
        elif op["kind"] == "nav":
            if not op.get("switch_cancel"):
                self.finish_pending.append({"op": op, "seq": self.map_seq, "deadline": self.now()+self.map_wait,
                                            "success": success, "travel": self.distance-op["distance"]})
            if not op["cancel_requested"]:
                self.enqueue(E.NAV_ARRIVED if success else E.NAV_FAILED, op["token"])
        elif op["kind"] in ("turn", "arc_reset"):
            if op["kind"] == "turn" and self.last_sign_turn and self.last_sign_turn["token"] == op["token"]:
                self.last_sign_turn["outcome"] = "cancelled" if op["cancel_requested"] else ("success" if success else "failed")
            if not op["cancel_requested"]:
                self.enqueue(E.TURN_DONE if success else E.TURN_FAILED, op["token"], status=status, error=error)
        elif success and not op["cancel_requested"]:
            self.enqueue(E.SWEEP_DONE, op["token"])
        elif not op["cancel_requested"]:
            # Refused/aborted rotation (e.g. Spin 703 collision ahead): the core
            # moves on to another goal instead of waiting for its timeout.
            self.sweep_failures += 1
            self.enqueue(E.SWEEP_FAILED, op["token"], status=status, error=error)

    def update_finish(self, now):
        waiting = []
        for item in self.finish_pending:
            if self.map_seq > item["seq"] or now >= item["deadline"]:
                op = item["op"]
                if self.grid is not None:
                    args = (op["goal"].data, op["before"], *self.grid, now, item["success"], self.map_seq > item["seq"], item["travel"])
                    self.submit(self.selector.finish, args, lambda gain, item=item: self.output.log("nav_goals",
                        {"at": self.now(), "event": "viewpoint_observed", "token": item["op"]["token"],
                         "observed_gain_m2": gain, "fresh_map": gain is not None, "travel_m": item["travel"]}))
            else:
                waiting.append(item)
        self.finish_pending = waiting

    def begin_stop(self):
        if not self.stop_pending:
            self.stop_generation += 1
            self.stop.reset(self.now())
            self.stop_pending = True
        self.confirm = None
        for op in self.operations:
            if not op["terminal"]:
                self.cancel_motion(op)

    def cancel_motion(self, op):
        first = not op["cancel_requested"]
        op["cancel_requested"] = True
        if not op["sent"]:
            op["terminal"] = True  # Never submitted to a server; cannot move.
        elif op["handle"] is not None and op["handle"].accepted and not op["cancel_sent"]:
            op["cancel_sent"] = True
            future = op["handle"].cancel_goal_async()
            future.add_done_callback(lambda f: self.output.log("nav_goals", {"at": self.now(), "event": "cancel_response",
                "token": op["token"], "return_code": f.result().return_code if f.exception() is None else str(f.exception())}))
        if first:
            self.output.log("nav_goals", {"at": self.now(), "event": "cancel_requested", "kind": op["kind"], "token": op["token"]})

    def all_terminal(self):
        return all(op["terminal"] for op in self.operations)

    def update_cancel(self, now):
        # Unsent operations do not count as active while waiting for an earlier STOP.
        active = any(op["sent"] and not op["terminal"] for op in self.operations)
        stopped = not active and self.stop.stopped(now)
        if self.cancel_request is not None:
            token, deadline = self.cancel_request
            if now >= deadline:
                self.enqueue(E.CANCEL_FAILED, token, reason="terminal_and_measured_stop_not_verified")
                self.cancel_request = None
            elif self.all_terminal() and stopped:
                self.output.log("nav_goals", {"at": now, "event": "verified_stop", "token": token,
                    "dwell_start": self.stop.since, "odom_stamp": self.stop.last})
                self.enqueue(E.CANCEL_ACK, token)
                self.cancel_request = None
                self.stop_pending = False
        elif stopped and self.stop_pending and self.pending_save is None:
            self.stop_pending = False
            for op in self.operations:
                if not op["sent"] and not op["terminal"]:
                    self.launch_motion(op)
        elif (self.stop_pending and self.pending_save is None and
              now-self.stop.requested_at >= self.config.cancel_timeout_s):
            self.enqueue(E.FATAL, error="standalone_stop_deadline_expired")

    def publish_state(self, now):
        value = (self.machine.state, self.machine.phase)
        if value != self.last_state:
            self.last_state = value
            row = {"at": now, "state": value[0].value, "phase": value[1].value if value[1] else None,
                   "registered_ids": list(self.machine.registered_ids), "association_mode": self.association.mode}
            self.state_pub.publish(String(data=json.dumps(row)))
            self.get_logger().info(json.dumps(row))

    def publish_markers(self):
        array = MarkerArray()
        for i, record in enumerate(self.register.records):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns, marker.id, marker.type = "confirmed_targets", i, Marker.TEXT_VIEW_FACING
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = record.x, record.y, record.z + .15
            marker.pose.orientation.w = 1.
            marker.scale.z, marker.color.g, marker.color.a = .18, 1., 1.
            marker.text = f"CONFIRMED {record.target_id} {record.class_label}"
            array.markers.append(marker)
        self.marker_pub.publish(array)

    def summary(self, now):
        data = self.pending_save
        counts = Counter(r.class_label for r in self.register.records)
        fallbacks = [r.target_id for r in self.register.records if r.confirm_source == "far_fallback"]
        return {"run_id": self.run_id, "strategy": self.strategy_name, "scene": self.scene,
            "association_mode": self.association.mode, **self.evaluator_contract(),
            "spawn_pose": self.spawn, "seed": None, "requested_seed_metadata": self.seed,
            "seed_controlled": False,
            "start_sim_time": self.machine.start_time if self.machine else None,
            "end_sim_time": now, "termination_reason": data["reason"] if self.final_stop_verified else "final_stop_unverified",
            "core_termination_reason": data["reason"], "core_completed": bool(data["completed"]),
            "completed": bool(data["completed"]) and self.final_stop_verified,
            "registered_ids": [r.target_id for r in self.register.records], "missing_ids": self.register.missing_ids,
            "provisional_count": len(self.provisional_ids), "provisional_ids": list(self.provisional_ids),
            "far_fallback_count": len(fallbacks), "far_fallback_ids": fallbacks,
            **self.localization.summary(self.register.records),
            "required_class_counts": dict(self.association.counts), "registered_class_counts": dict(counts),
            "missing_class_counts": {c: max(0, n-counts[c]) for c, n in self.association.counts.items()},
            "recoveries": self.machine.recovery_count if self.machine else 0,
            "confirmation_attempts": self.confirm_attempts,
            "sign_stop_s": round(self.machine.sign_stop_s, 3) if self.machine else 0.,
            "goal_switches": self.goal_switches,
            "goal_switches_definition": "goal_switches counts strategy_requested_switch requests",
            "goal_switch_requests": self.goal_switches,
            "effective_goal_switches": self.machine.effective_switches if self.machine else 0,
            "switched_goal_reselections": self.switched_goal_reselections if self.proposed is not None else 0,
            **(self.proposed.summary() if self.proposed is not None else {}),
            "navigation_goals": self.goal_count, "sweeps_failed": self.sweep_failures, "distance_m": self.distance,
            "known_area_m2": float(np.count_nonzero(self.grid[0] >= 0)*self.grid[1]**2) if self.grid else None,
            "verified_stop": self.final_stop_verified, "all_actions_terminal": self.all_terminal(),
            "final_frontier_diagnostics": self.final_frontier,
            "wall_view_enabled": self.walls is not None, "wall_view_counts": dict(self.wall_counts),
            "wall_view_rejection_reasons": dict(self.wall_reasons),
            **(self.wall_summary_future.result() if self.wall_summary_future else {}),
            "elapsed_sim_s": now-self.machine.start_time if self.machine else None,
            "identity_rule_open": "Group decision pending; B's offline class/position matching exists on an unmerged branch"}

    def evaluator_contract(self):
        """Which B scorer can read this CSV. No runtime truth is involved either way."""
        if self.association.mode == "trust_id":
            return {"b_evaluator_compatible": True, "b_evaluator_matching": "id",
                    "b_evaluator_min_revision": None}
        # Generated C_<CLASS>_<n> IDs need B's offline one-to-one class/position
        # matcher (default since 7ca8486); B's integration branch f688e69 lacks it.
        return {"b_evaluator_compatible": True, "b_evaluator_matching": "class_position",
                "b_evaluator_min_revision": "7ca8486 (feature/b-runtime-id-evaluation)"}

    def close_workers(self):
        self.compute.shutdown(wait=True)
        if self.proposed is not None:
            self.proposed.close(self.last_now)
        self.output.close()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = MissionNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    def request_shutdown(signum, frame):
        node.shutdown_requested = True
    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    try:
        while rclpy.ok() and not node.done:
            executor.spin_once(timeout_sec=.1)
    finally:
        executor.shutdown()
        node.close_workers()
        node.destroy_node()
        rclpy.try_shutdown()
