"""Replaceable observation-line viewpoint policy for a failed confirmation."""
import math

try:
    from .frontier_core import Candidate, reachable_geometry, world_to_grid
except ImportError:
    from frontier_core import Candidate, reachable_geometry, world_to_grid

try:
    from g13_mission_logic.sign_motion import aim_yaw
except ImportError:
    from mission_control.sign_motion import aim_yaw


def revisit_viewpoints(data, resolution, origin, robot_xy, entry, *, clearance=.23,
                      shift_m=.2, arrival_tolerance_m=.25, min_range_m=1., cam_x=.064, cam_y=-.047):
    """Grid-safe candidates in preference order; the node checks each with Nav2.

    Move along the original sightline towards the sign if the resulting view
    has sufficient range. Otherwise move back. The original pose is the final
    fallback and obeys the same range, clearance and connectivity checks.

    Nav2 reports arrival anywhere within its xy goal tolerance
    (`arrival_tolerance_m`, 0.25 m in B's general_goal_checker). A planned
    shift of only `shift_m` can therefore end where the robot already was.
    The displaced pose is planned for the worst arrival point instead: at
    least `shift_m` from the failed pose and `min_range_m` from the sign.
    """
    if entry.failed_pose is None or entry.position is None:
        return []
    if not (math.isfinite(arrival_tolerance_m) and arrival_tolerance_m >= 0.):
        raise ValueError("arrival tolerance must be finite and nonnegative")
    x, y = entry.failed_pose[:2]
    tx, ty = entry.position[:2]
    dx, dy = x - tx, y - ty
    distance = math.hypot(dx, dy)
    if distance < 1.e-9:
        return []
    # Keep both the base and the offset, centered camera outside the minimum.
    min_distance = max(min_range_m, math.hypot(min_range_m + cam_x, cam_y))
    move = shift_m + arrival_tolerance_m
    shifted = distance - move
    if shifted < min_distance + arrival_tolerance_m:
        shifted = max(distance + move, min_distance + arrival_tolerance_m)
    choices = [(tx + dx / distance * shifted, ty + dy / distance * shifted)]
    if distance + 1.e-9 >= min_distance:
        choices.append((x, y))
    _, _, distances = reachable_geometry(data, resolution, origin, robot_xy, clearance)
    result = []
    for vx, vy in choices:
        c, r = world_to_grid(vx, vy, resolution, origin)
        if not (0 <= r < distances.shape[0] and 0 <= c < distances.shape[1]):
            continue
        if distances[r, c] < 0:
            continue
        yaw = aim_yaw((vx, vy), entry.position, cam_x, cam_y)
        if yaw is not None:
            result.append(Candidate(vx, vy, yaw, 0, float(distances[r, c] * resolution),
                                    0., kind="revisit"))
    return result
