"""ROS-independent mathematics. All wheel positions are measured radians.

Exact constant-curvature SE(2) integration of differential wheel increments.
Wheel uncertainty is a configurable approximation, not an accuracy guarantee.
"""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class Step:
    x: float
    y: float
    yaw: float
    linear: float
    angular: float
    covariance: np.ndarray
    twist_covariance: np.ndarray


def finite(*values):
    if not all(math.isfinite(float(v)) for v in values):
        raise ValueError('non_finite')


def sinc_and_derivative(angle):
    # sinc(angle/2), derivative with respect to angle
    if abs(angle) < 1e-5:
        return 1-angle*angle/24+angle**4/1920, -angle/12+angle**3/480
    h = angle/2
    return math.sin(h)/h, (h*math.cos(h)-math.sin(h))/(2*h*h)


class WheelOdometry:
    def __init__(self, radius=0.033, separation=0.287, max_gap=0.5,
                 max_wheel_speed=40.0, wrapped=False,
                 distance_noise=0.002, relative_noise=0.01):
        finite(radius, separation, max_gap, max_wheel_speed, distance_noise, relative_noise)
        if min(radius, separation, max_gap, max_wheel_speed) <= 0:
            raise ValueError('non_positive_geometry_or_limits')
        if min(distance_noise, relative_noise) < 0:
            raise ValueError('negative_noise')
        if wrapped and max_gap*max_wheel_speed >= math.pi:
            raise ValueError('wrapped_encoders_need_unambiguous_sampling')
        self.radius, self.separation = radius, separation
        self.max_gap, self.max_wheel_speed = max_gap, max_wheel_speed
        self.wrapped = wrapped
        self.distance_noise, self.relative_noise = distance_noise, relative_noise
        self.pose = np.zeros(3)
        self.P = np.diag([1e-6, 1e-6, 1e-6])
        self.previous = None
        self.fault = None

    def update(self, stamp, left, right):
        finite(stamp, left, right)
        if stamp <= 0:
            raise ValueError('clock_not_started')
        if self.fault:
            raise ValueError(self.fault)
        if self.previous is None:
            self.previous = (stamp, left, right)
            return None  # anchor encoder offsets; never interpret absolute angles as motion
        t, l, r = self.previous
        dt = stamp-t
        if dt == 0:
            raise ValueError('duplicate_stamp')
        if dt < 0 or dt > self.max_gap:
            self.fault = 'clock_reversed_restart_run' if dt < 0 else 'encoder_gap_restart_run'
            raise ValueError(self.fault)
        angles = np.array([left-l, right-r])
        if self.wrapped:
            angles = (angles+math.pi) % (2*math.pi)-math.pi
        if np.any(np.abs(angles)/dt > self.max_wheel_speed):
            self.fault = 'encoder_jump_restart_run'
            raise ValueError(self.fault)
        dl, dr = self.radius*angles
        distance, turn = (dl+dr)/2, (dr-dl)/self.separation
        s, derivative = sinc_and_derivative(turn)
        heading = self.pose[2]+turn/2
        c, sn = math.cos(heading), math.sin(heading)
        travel = distance*s
        dx, dy = travel*c, travel*sn
        F = np.array([[1,0,-dy],[0,1,dx],[0,0,1]], dtype=float)
        H = np.array([[s*c, distance*derivative*c-0.5*travel*sn],
                      [s*sn, distance*derivative*sn+0.5*travel*c], [0,1]])
        W = np.array([[0.5,0.5],[-1/self.separation,1/self.separation]])
        Q = np.diag(self.distance_noise*np.abs([dl,dr])
                    +self.relative_noise*np.square([dl,dr]))
        G = H@W
        self.P = F@self.P@F.T+G@Q@G.T
        self.P = (self.P+self.P.T)/2
        self.pose += [dx, dy, turn]
        self.pose[2] = math.atan2(math.sin(self.pose[2]), math.cos(self.pose[2]))
        self.previous = (stamp,left,right)
        return Step(*self.pose, distance/dt, turn/dt, self.P.copy(), W@Q@W.T/dt**2)


def quaternion_product(a,b):
    ax,ay,az,aw = a; bx,by,bz,bw = b
    return np.array([aw*bx+ax*bw+ay*bz-az*by,
                     aw*by-ax*bz+ay*bw+az*bx,
                     aw*bz+ax*by-ay*bx+az*bw,
                     aw*bw-ax*bx-ay*by-az*bz])


def unit_quaternion(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (4,):
        raise ValueError('invalid_quaternion_shape')
    finite(*q)
    norm = np.linalg.norm(q)
    if norm < 1e-9:
        raise ValueError('zero_quaternion')
    return q/norm


def transform_pose(translation, rotation, position, orientation):
    """T_map_camera times T_camera_target. Quaternion order is x,y,z,w."""
    translation, position = np.asarray(translation), np.asarray(position)
    if translation.shape != (3,) or position.shape != (3,):
        raise ValueError('invalid_position_shape')
    finite(*translation, *position)
    q, p = unit_quaternion(rotation), unit_quaternion(orientation)
    conjugate = np.array([-q[0],-q[1],-q[2],q[3]])
    rotated = quaternion_product(quaternion_product(q, [*position,0]), conjugate)[:3]
    return translation+rotated, unit_quaternion(quaternion_product(q,p))


def validate_detection(stamp, now, frame, target_id, class_label, position,
                       orientation, error, image_ref, valid, required,
                       optical_frame, max_age=1.0, max_error=3.0, max_range=8.0):
    """Accept anonymous observations by scene class; named IDs keep strict matching.

    An empty ID is forwarded unchanged. C owns class/position association and
    assigns instance IDs after mapping; B never invents a scene or runtime ID.
    """
    if not valid:
        raise ValueError('detector_invalid')
    finite(stamp, now, error, *position)
    if stamp <= 0 or now <= 0:
        raise ValueError('clock_not_started')
    if stamp > now+0.02:
        raise ValueError('future_observation')
    if now-stamp > max_age:
        raise ValueError('stale_observation')
    if frame != optical_frame:
        raise ValueError('unexpected_optical_frame')
    identity_allowed = (class_label in required.values() if target_id == '' else
                        target_id in required and required[target_id] == class_label)
    if not identity_allowed:
        raise ValueError('unexpected_target_or_class')
    if not image_ref:
        raise ValueError('missing_image_reference')
    if error < 0 or error > max_error:
        raise ValueError('reprojection_error')
    if position[2] <= 0 or np.linalg.norm(position) > max_range:
        raise ValueError('invalid_camera_range')
    unit_quaternion(orientation)


def map_area(width, height, resolution, cells, free_threshold=25):
    finite(resolution)
    if width <= 0 or height <= 0 or resolution <= 0 or len(cells) != width*height:
        raise ValueError('invalid_occupancy_grid')
    a = np.asarray(cells)
    if np.any((a < -1) | (a > 100)):
        raise ValueError('invalid_occupancy_value')
    return {'known_area_m2': float(np.sum(a >= 0)*resolution**2),
            'known_free_area_m2': float(np.sum((a >= 0)&(a <= free_threshold))*resolution**2)}
