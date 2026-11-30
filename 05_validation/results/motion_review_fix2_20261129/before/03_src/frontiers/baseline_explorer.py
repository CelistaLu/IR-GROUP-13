"""Minimal sequential Baseline harness, not the project's mission state machine.

Only online /map, /scan, /odom and TF are inputs. A goal is never switched
mid-navigation. Bounds, cancellation and input-health checks are test guards.
"""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import time
import signal
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
from frontier_selector import FrontierSelector


class Explorer(Node):
    def __init__(self, args):
        super().__init__('frontier_baseline_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.args=args; self.output=Path(args.output); self.output.mkdir(parents=True,exist_ok=False)
        self.start=time.monotonic(); self.deadline=self.start+args.budget
        self.map=None; self.scan_received=0; self.map_received=0; self.map_seq=0
        self.samples=[]; self.events=[]; self.last_sample=0; self.path_length=0
        self.selector=FrontierSelector()
        self.previous_odom=None; self.active_handle=None; self.cancel_ok=True
        self.tf_stamps={}
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,qos)
        self.create_subscription(LaserScan,'/scan',lambda m:setattr(self,'scan_received',time.monotonic()),qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,10)
        self.create_subscription(TFMessage,'/tf',self.on_tf,100)
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose')
        self.planner=ActionClient(self,ComputePathToPose,'/compute_path_to_pose')
        self.markers=self.create_publisher(MarkerArray,'/frontier_candidates',qos)

    def event(self,event_type,**fields):
        row={'elapsed_wall_s':round(time.monotonic()-self.start,3),'event':event_type,**fields}
        self.events.append(row); print(json.dumps(row),flush=True)

    def on_map(self,m):
        self.map=m; self.map_received=time.monotonic(); self.map_seq+=1

    def on_odom(self,m):
        p=m.pose.pose.position
        if self.previous_odom:
            d=math.hypot(p.x-self.previous_odom[0],p.y-self.previous_odom[1])
            if d<1: self.path_length+=d
        self.previous_odom=(p.x,p.y)

    def on_tf(self,message):
        # Diagnostics only: do not restamp or republish someone else's TF.
        for transform in message.transforms:
            pair=(transform.header.frame_id,transform.child_frame_id)
            if pair in [('map','odom'),('odom','base_footprint')]:
                stamp=transform.header.stamp
                self.tf_stamps[pair]=stamp.sec+stamp.nanosec/1e9

    def pose(self):
        tf=self.tf.lookup_transform('map','base_footprint',rclpy.time.Time())
        age=(self.get_clock().now()-rclpy.time.Time.from_msg(tf.header.stamp)).nanoseconds/1e9
        if age>2 or age<-.5: raise RuntimeError('stale TF')
        return tf.transform.translation.x,tf.transform.translation.y

    def health(self):
        if self.map is None or self.map.header.frame_id!='map': return False
        if time.monotonic()-self.scan_received>5 or time.monotonic()-self.map_received>15: return False
        try: self.pose(); return True
        except Exception: return False

    def spin(self):
        rclpy.spin_once(self,timeout_sec=.1)
        if self.map is not None and time.monotonic()-self.last_sample>1:
            self.last_sample=time.monotonic()
            try: p=self.pose()
            except Exception: return
            a=np.asarray(self.map.data)
            self.samples.append({'elapsed_wall_s':time.monotonic()-self.start,
                                 'sim_time_s':self.get_clock().now().nanoseconds/1e9,
                                 'map_to_odom_stamp_s':self.tf_stamps.get(('map','odom')),
                                 'odom_to_base_stamp_s':self.tf_stamps.get(('odom','base_footprint')),
                                 'x':p[0],'y':p[1], 'known_area_m2':float((a>=0).sum()*self.map.info.resolution**2),
                                 'free_area_m2':float(((a>=0)&(a<=20)).sum()*self.map.info.resolution**2)})
            if len(self.samples)%30==0: self.snapshot('checkpoint')

    def wait(self,future,seconds,check_health=True):
        end=min(self.deadline,time.monotonic()+seconds)
        while not future.done() and time.monotonic()<end:
            self.spin()
            if check_health and not self.health(): return False
        return future.done()

    def cancel(self):
        if self.active_handle:
            future=self.active_handle.cancel_goal_async()
            end=time.monotonic()+5
            while not future.done() and time.monotonic()<end: self.spin()
            self.cancel_ok=future.done() and future.result().return_code==0
            self.event('cancel',acknowledged=self.cancel_ok)
            self.active_handle=None

    def target(self,c):
        p=PoseStamped(); p.header.frame_id='map'
        p.pose.position.x=c.x; p.pose.position.y=c.y
        p.pose.orientation.z=math.sin(c.yaw/2); p.pose.orientation.w=math.cos(c.yaw/2)
        return p

    def show(self,candidates):
        array=MarkerArray(); clear=Marker(); clear.action=Marker.DELETEALL; array.markers.append(clear)
        for i,c in enumerate(candidates):
            m=Marker(); m.header.frame_id='map'; m.ns='frontiers'; m.id=i; m.type=Marker.SPHERE
            m.pose=self.target(c).pose; m.pose.position.z=.12
            m.scale.x=m.scale.y=m.scale.z=.16
            m.color.g=1.; m.color.a=1.; array.markers.append(m)
        self.markers.publish(array)

    def run(self):
        while time.monotonic()-self.start<30:
            self.spin()
            if self.health() and self.nav.server_is_ready() and self.planner.server_is_ready(): break
        if not self.health() or not self.nav.server_is_ready() or not self.planner.server_is_ready():
            return 'startup_not_ready'
        self.snapshot('initial')
        empty_checks=0; empty_seq=-1; no_candidate_since=None
        while time.monotonic()<self.deadline:
            self.spin()
            if not self.health(): return 'stale_sensor_map_or_tf'
            m=self.map; a=np.asarray(m.data).reshape(m.info.height,m.info.width)
            q=m.info.origin.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            origin=(m.info.origin.position.x,m.info.origin.position.y,yaw)
            candidates,info=self.selector.select(a,m.info.resolution,origin,self.pose(),time.monotonic())
            self.last_frontier_info=info
            self.show(candidates)
            if not info['robot_in_safe_free_space']: return 'robot_not_in_safe_free_space'
            if info['clusters']==0 and not candidates:
                if self.map_seq!=empty_seq:
                    empty_checks+=1; empty_seq=self.map_seq; self.event('empty_recheck',count=empty_checks,**info)
                if empty_checks>=3:
                    return info.get('cleanup_stop_reason', 'frontiers_exhausted_after_cleanup'
                                    if self.selector.cleanup_attempts else 'frontiers_exhausted_under_filter')
                self.pause(2); continue
            empty_checks=0
            now=time.monotonic()
            available=candidates
            if not available:
                if no_candidate_since is None: no_candidate_since=now
                if now-no_candidate_since>35: return 'remaining_frontiers_unreachable_or_no_progress'
                self.pause(2); continue
            no_candidate_since=None
            c=available[0]
            if c.kind=='cleanup' and info['clusters']==0 and not hasattr(self,'terminal_cleanup_started'):
                self.terminal_cleanup_started=True
                self.snapshot('pre_terminal_cleanup')
                self.event('terminal_cleanup_started',distance_m=self.path_length,**info)
            if c.kind=='cleanup' and not hasattr(self,'cleanup_started'):
                self.cleanup_started=True
                self.snapshot('pre_cleanup')
                self.event('cleanup_started',distance_m=self.path_length,
                           clearance=self.selector.settings.cleanup_view_clearance,**info)
            before=self.selector.begin(c,a,m.info.resolution,origin)
            sequence_before=self.map_seq
            distance_before=self.path_length
            plan=ComputePathToPose.Goal(); plan.goal=self.target(c); plan.planner_id='GridBased'
            sent=self.planner.send_goal_async(plan)
            if not self.wait(sent,5): return 'planner_accept_timeout'
            ph=sent.result()
            if not ph.accepted:
                self.selector.defer(c,time.monotonic()); continue
            planned=ph.get_result_async()
            if not self.wait(planned,8):
                self.active_handle=ph; self.cancel(); return 'planner_result_timeout'
            pr=planned.result()
            if pr.status!=4 or pr.result.error_code!=0 or not pr.result.path.poses:
                self.event('path_rejected',x=c.x,y=c.y,error=pr.result.error_code)
                self.selector.defer(c,time.monotonic()); continue
            poses=pr.result.path.poses
            planned_distance=sum(math.hypot(b.pose.position.x-a.pose.position.x,
                b.pose.position.y-a.pose.position.y) for a,b in zip(poses,poses[1:]))
            cost_reason=self.selector.cleanup_cost_reason(c,planned_distance)
            if cost_reason:
                self.event('cleanup_cost_rejected',x=c.x,y=c.y,reason=cost_reason,
                           planned_distance_m=planned_distance,expected_gain_m2=c.expected_gain_m2)
                self.selector.defer(c,time.monotonic()); continue
            goal=NavigateToPose.Goal(); goal.pose=self.target(c)
            send=self.nav.send_goal_async(goal)
            if not self.wait(send,5):
                # A late acceptance must be cancelled rather than left driving.
                end=time.monotonic()+5
                while not send.done() and time.monotonic()<end: self.spin()
                if send.done() and send.result().accepted: self.active_handle=send.result(); self.cancel()
                return 'navigation_accept_timeout'
            handle=send.result()
            if not handle.accepted:
                self.event('goal_rejected'); self.selector.defer(c,time.monotonic()); continue
            self.active_handle=handle
            self.event('goal_sent',**asdict(c))
            result=handle.get_result_async()
            succeeded=False
            # Baseline: no extraction, rescoring or replacement while this goal is active.
            if not self.wait(result,self.args.goal_timeout):
                self.cancel()
                self.event('goal_timeout_or_input_loss')
                if not self.cancel_ok: return 'cancel_not_acknowledged'
                if not self.health(): return 'stale_sensor_map_or_tf'
            else:
                self.active_handle=None
                self.event('goal_result',status=result.result().status,error=result.result().result.error_code)
                succeeded=result.result().status==4 and result.result().result.error_code==0
            # Await a fresh map (bounded by the existing health/deadline guards)
            # before attributing observed growth to this completed viewpoint.
            old_seq=self.map_seq; until=min(self.deadline,time.monotonic()+6)
            while self.map_seq==old_seq and time.monotonic()<until:
                self.spin()
                if not self.health(): return 'stale_sensor_map_or_tf'
            m=self.map; q=m.info.origin.orientation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            gain=self.selector.finish(c,before,np.asarray(m.data).reshape(m.info.height,m.info.width),
                m.info.resolution,(m.info.origin.position.x,m.info.origin.position.y,yaw),
                time.monotonic(),succeeded,observation_valid=self.map_seq>sequence_before,
                travel_m=self.path_length-distance_before)
            self.event('viewpoint_observed',x=c.x,y=c.y,succeeded=succeeded,
                kind=c.kind,observed_gain_m2=gain,travel_m=self.path_length-distance_before,
                opportunistic=c.opportunistic,
                protects_open_unknown=c.protects_open_unknown,
                fresh_map=self.map_seq>sequence_before,post_arrival_map=self.map_seq!=old_seq)
        return 'time_budget'

    def pause(self,seconds):
        end=min(self.deadline,time.monotonic()+seconds)
        while time.monotonic()<end: self.spin()

    def snapshot(self,name):
        if self.map is None: return
        m=self.map; a=np.asarray(m.data,dtype=np.int16).reshape(m.info.height,m.info.width)
        np.save(self.output/(name+'_map.npy'),a)
        origin=m.info.origin
        (self.output/(name+'_map.json')).write_text(json.dumps({
            'resolution':m.info.resolution,'origin':[origin.position.x,origin.position.y],
            'orientation':[origin.orientation.x,origin.orientation.y,origin.orientation.z,origin.orientation.w],
            'frame_id':m.header.frame_id},indent=2))
        pixels=np.where(a<0,205,np.where(a>=65,0,254)).astype(np.uint8)
        (self.output/(name+'_map.pgm')).write_bytes(f'P5\n{m.info.width} {m.info.height}\n255\n'.encode()+np.flipud(pixels).tobytes())

    def save(self,reason):
        self.snapshot('final')
        (self.output/'run.json').write_text(json.dumps({
            'reason':reason,'parameters':vars(self.args),'distance_m':self.path_length,
            'shared_frontier_settings':asdict(self.selector.settings),
            'cancel_acknowledged':self.cancel_ok,'samples':self.samples,'events':self.events,
            'final_frontier_diagnostics':getattr(self,'last_frontier_info',None),
            'baseline_rule':'keep active goal until result or timeout; no mid-goal reassessment',
            'scope':'exploration harness only; no target detection or mission state machine'
        },indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(); parser.add_argument('--output',required=True)
    parser.add_argument('--budget',type=float,default=180); parser.add_argument('--goal-timeout',type=float,default=45)
    args=parser.parse_args()
    # Keep ROS alive on Ctrl+C long enough to cancel the active goal and save.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT,signal.default_int_handler)
    node=Explorer(args); reason='interrupted'
    try: reason=node.run()
    except KeyboardInterrupt: pass
    except Exception as exc: reason='exception: '+str(exc); raise
    finally:
        node.cancel(); node.save(reason); print('STOP: '+reason,flush=True)
        node.destroy_node(); rclpy.try_shutdown()
