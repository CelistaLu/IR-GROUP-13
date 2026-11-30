"""Single-dispatch-thread ROS 2 adapter. No runtime world/truth subscriptions."""
from collections import Counter, deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict, fields
import hashlib
import json
import math
from pathlib import Path
import signal
import time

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
from g13_mission_logic.strategies import BaselineStrategy, Goal
from g13_frontiers.frontier_selector import FrontierSelector, FrontierSettings, visible_unknown_area
from g13_target_register import TargetRegister, Confirmation
from .support import Association, Observation, ConfirmationEvidence, HealthMonitor, StopDetector, core_slot_busy
from .output import Output, plain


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
        self.strategy_name = param("strategy", "baseline")
        if self.strategy_name != "baseline":
            raise ValueError("Only baseline is implemented; live Proposed is not available")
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

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def sample(self, sensor, message):
        self.health.observe(sensor, seconds(message.header.stamp), self.now())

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
            self.enqueue(E.CANDIDATE, target_id=key)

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
        try:
            transform = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
            self.robot_xy = (transform.transform.translation.x, transform.transform.translation.y)
            self.health.observe("tf", seconds(transform.header.stamp), now)
        except TransformException:
            self.robot_xy = None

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
                self.machine = MissionMachine(self.association.required, self.config, BaselineStrategy(), start_time=now)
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
            if self.confirm and now >= self.confirm.deadline - 1/self.tick_hz:
                self.enqueue(E.CONFIRM_FAILED, self.confirm_token, reason="insufficient_or_inconsistent_evidence")
                self.confirm = None
            for op in self.operations:
                if (op["kind"] == "nav" and not op["terminal"] and not op["cancel_requested"] and
                        not op["timeout_reported"] and now >= op["deadline"]):
                    op["timeout_reported"] = True
                    self.enqueue(E.NAV_TIMEOUT, op["token"])
            self.update_gain()
            self.enqueue(E.TICK, current_gain_m2=self.current_gain)
            batch = [Event(kind, now, token, data) for kind, token, data in self.events]
            self.events.clear()
            for event in batch:
                self.output.log("events", event)
            step = self.machine.dispatch_many(batch)  # ONLY dispatch site/thread.
            for record in step.records:
                self.output.log("transitions", record)
                if record.reason == "strategy_requested_switch":
                    self.goal_switches += 1
            self.publish_state(now)
            for action in step.actions:  # Never inside dispatch.
                self.execute(action)
        else:
            self.events.clear()
        if now-self.last_telemetry >= 1. and self.grid is not None:
            self.last_telemetry = now
            self.output.log("telemetry", {"at": now, "robot_xy": self.robot_xy, "distance_m": self.distance,
                "known_area_m2": float(np.count_nonzero(self.grid[0] >= 0)*self.grid[1]**2), "health": health_reasons})
        if self.pending_save is not None and self.save_future is None:
            verified = self.all_terminal() and self.stop.stopped(now)
            if verified or now >= self.save_deadline:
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
            if failed:
                self.submit(self.selector.defer, (failed.data, self.now()), lambda _: None)
            self.start_selection(request)
        elif kind == A.SEND_NAV:
            self.start_navigation(token, data["goal"])
        elif kind == A.START_SWEEP:
            goal = Spin.Goal()
            goal.target_yaw = float(self.sweep_angle)
            goal.time_allowance = Duration(seconds=max(.1, data["deadline"]-self.now()-2/self.tick_hz)).to_msg()
            self.send_motion("spin", token, goal, data["goal"])
        elif kind == A.STOP:
            self.begin_stop()
        elif kind == A.CANCEL_NAV:
            self.begin_stop()
            self.cancel_request = (token, self.now()+self.config.cancel_timeout_s)
        elif kind == A.START_CONFIRM:
            self.confirm_token = token
            self.confirm_attempts += 1
            self.confirm = ConfirmationEvidence(data["target_id"], self.association.required[data["target_id"]],
                self.now(), data["deadline"], self.minimum, self.spread)
        elif kind == A.SUBMIT_REGISTRATION:
            evidence = data["evidence"]
            x, y, z = evidence["position"]
            result = self.register.register(Confirmation(data["target_id"], evidence["count"],
                evidence["transform_valid"], "map", x, y, evidence["confirmed_at"],
                evidence["class_label"], z, evidence["image_refs"][-1], tuple(evidence["image_refs"])))
            if result.accepted:
                self.association.mark_registered(data["target_id"], (x, y, z))
                self.publish_markers()
            self.enqueue(E.REGISTRATION_RESULT, token, accepted=result.accepted, reason=result.reason)
        elif kind == A.VALIDATE_GOAL:
            self.start_validation(token, data["goal"])
        elif kind == A.SAVE_RESULT:
            self.pending_save = dict(data)
            self.save_deadline = self.now()+self.config.cancel_timeout_s
            self.begin_stop()

    def selection_alive(self, request):
        return (self.machine is not None and self.machine.selection_token == request["token"] and
                self.machine.state == State.EXPLORE and self.machine.phase == Phase.SELECTING and
                self.machine.cancel_token is None and self.pending_save is None)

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
        self.next_candidate(request)

    def next_candidate(self, request):
        if not self.selection_alive(request):
            return
        if request["index"] >= len(request["candidates"]) or self.now() >= request["deadline"]:
            self.enqueue(E.NO_GOAL, request["token"])
            self.selection = None
            return
        candidate = request["candidates"][request["index"]]
        request["index"] += 1
        request["planning"] = True
        def planned(ok, distance, reason):
            if not self.selection_alive(request):
                return
            request["planning"] = False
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
                self.enqueue(E.NO_GOAL, request["token"])
                self.selection = None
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
        else:
            self.submit(visible_unknown_area, (*self.grid, (goal.data.x, goal.data.y), self.selector.settings.gain_radius), gained)

    def update_gain(self):
        goal = self.machine.goal
        if goal is None or self.grid is None or self.machine.phase != Phase.NAVIGATING:
            self.current_gain = None
            return
        key = (self.map_seq, goal.goal_id)
        if key != self.gain_key:
            self.gain_key = key
            self.submit(visible_unknown_area, (*self.grid, (goal.data.x, goal.data.y), self.selector.settings.gain_radius),
                        lambda gain: setattr(self, "current_gain", gain) if self.gain_key == key else None)

    def start_navigation(self, token, goal):
        def begun(before):
            if self.machine.nav_token != token or self.machine.cancel_token is not None or self.machine.state in TERMINAL:
                return
            request = NavigateToPose.Goal()
            request.pose = self.target(goal.data)
            self.send_motion("nav", token, request, goal, before)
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
        self.output.log("nav_goals", {"at": self.now(), "event": "sent", "kind": op["kind"], "token": op["token"], "goal": op["goal"]})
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
        if op["kind"] == "nav":
            self.finish_pending.append({"op": op, "seq": self.map_seq, "deadline": self.now()+self.map_wait,
                                        "success": success, "travel": self.distance-op["distance"]})
            if not op["cancel_requested"]:
                self.enqueue(E.NAV_ARRIVED if success else E.NAV_FAILED, op["token"])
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
        return {"run_id": self.run_id, "strategy": self.strategy_name, "scene": self.scene,
            "association_mode": self.association.mode, **self.evaluator_contract(),
            "spawn_pose": self.spawn, "seed": None, "requested_seed_metadata": self.seed,
            "seed_controlled": False,
            "start_sim_time": self.machine.start_time if self.machine else None,
            "end_sim_time": now, "termination_reason": data["reason"] if self.final_stop_verified else "final_stop_unverified",
            "core_termination_reason": data["reason"], "core_completed": bool(data["completed"]),
            "completed": bool(data["completed"]) and self.final_stop_verified,
            "registered_ids": [r.target_id for r in self.register.records], "missing_ids": self.register.missing_ids,
            "required_class_counts": dict(self.association.counts), "registered_class_counts": dict(counts),
            "missing_class_counts": {c: max(0, n-counts[c]) for c, n in self.association.counts.items()},
            "recoveries": self.machine.recovery_count if self.machine else 0,
            "confirmation_attempts": self.confirm_attempts, "goal_switches": self.goal_switches,
            "navigation_goals": self.goal_count, "sweeps_failed": self.sweep_failures, "distance_m": self.distance,
            "known_area_m2": float(np.count_nonzero(self.grid[0] >= 0)*self.grid[1]**2) if self.grid else None,
            "verified_stop": self.final_stop_verified, "all_actions_terminal": self.all_terminal(),
            "final_frontier_diagnostics": self.final_frontier,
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
