"""Viewpoints for retrying a failed confirmation or improving a far one."""
import math

import numpy as np

try:
    from .frontier_core import Candidate, reachable_geometry, world_to_grid
    from .frontier_cleanup import clear_view
except ImportError:
    from frontier_core import Candidate, reachable_geometry, world_to_grid
    from frontier_cleanup import clear_view

try:
    from g13_mission_logic.sign_motion import aim_yaw
except ImportError:
    from mission_control.sign_motion import aim_yaw


def sign_surface(data, resolution, origin, sign_xy, seen_from_xy, radius_m=.35, max_flatness=.2):
    """Unit normal of the mapped wall behind a sign, towards the side it was seen from.

    Fits a line to the occupied cells within `radius_m` of the sign. Returns
    (normal, nearest occupied cell as (row, col)), or None when fewer than three
    cells are found or they do not lie along one line (a corner or clutter:
    smaller/larger spread ratio above `max_flatness`).
    """
    col, row = world_to_grid(*sign_xy, resolution, origin)
    reach = math.ceil(radius_m / resolution) + 1
    rows = np.arange(max(0, row - reach), min(data.shape[0], row + reach + 1))
    cols = np.arange(max(0, col - reach), min(data.shape[1], col + reach + 1))
    if not len(rows) or not len(cols):
        return None
    rr, cc = np.meshgrid(rows, cols, indexing="ij")
    occupied = data[rr, cc] >= 65
    rr, cc = rr[occupied], cc[occupied]
    co, si = math.cos(origin[2]), math.sin(origin[2])
    gx, gy = (cc + .5) * resolution, (rr + .5) * resolution
    points = np.column_stack((origin[0] + co * gx - si * gy, origin[1] + si * gx + co * gy))
    distance = np.hypot(points[:, 0] - sign_xy[0], points[:, 1] - sign_xy[1])
    near = distance <= radius_m
    if near.sum() < 3:
        return None
    points, rr, cc, distance = points[near], rr[near], cc[near], distance[near]
    centred = points - points.mean(axis=0)
    spread, axes = np.linalg.eigh(centred.T @ centred)
    if spread[1] <= 0 or spread[0] > max_flatness * spread[1]:
        return None
    nx, ny = -axes[1, 1], axes[0, 1]
    if nx * (seen_from_xy[0] - sign_xy[0]) + ny * (seen_from_xy[1] - sign_xy[1]) < 0:
        nx, ny = -nx, -ny
    nearest = int(np.argmin(distance))
    return (float(nx), float(ny)), (int(rr[nearest]), int(cc[nearest]))


def view_incidence_deg(data, resolution, origin, camera_xy, sign_xy):
    """Angle between the board's facing direction and the line to the camera, in degrees.

    The facing direction is the mapped wall's normal (`sign_surface`), so the
    result is None where the wall behind the sign is not a single mapped line.
    """
    surface = sign_surface(data, resolution, origin, sign_xy, camera_xy)
    dx, dy = camera_xy[0] - sign_xy[0], camera_xy[1] - sign_xy[1]
    distance = math.hypot(dx, dy)
    if surface is None or distance < 1.e-9:
        return None
    (nx, ny), _ = surface
    return math.degrees(math.acos(max(-1., min(1., (dx * nx + dy * ny) / distance))))


def revisit_viewpoints(data, resolution, origin, robot_xy, entry, *, clearance=.23,
                      shift_m=.2, arrival_tolerance_m=.25, min_range_m=1., cam_x=.064, cam_y=-.047,
                      frontal_angles_deg=(0., 20., -20., 40., -40.), frontal_extra_m=(0., .3),
                      max_range_m=math.inf):
    """Grid-safe candidates in preference order; the node checks each with Nav2.

    Square-on views first. Loop runs 11-29 to 12-01: the confirmations of
    one ELECTRIC board failed at 1.4-1.8 m and a 73-76 deg angle to the board,
    and the revisit moved along that same sightline, so the angle stayed. When
    the occupied cells behind the sign fit a wall line, the robot goes in
    front of the board instead: directions within `frontal_angles_deg` of the
    wall normal, at the minimum range plus `frontal_extra_m`, with a clear
    line of sight to the wall. Poses too close to the failed one are skipped.

    Then the original policy: move along the original sightline towards the
    sign if the resulting view has sufficient range, otherwise move back. The
    original pose is the final fallback and obeys the same range, clearance
    and connectivity checks.

    Nav2 reports arrival anywhere within its xy goal tolerance
    (`arrival_tolerance_m`, 0.25 m in B's general_goal_checker). A planned
    shift of only `shift_m` can therefore end where the robot already was.
    Every displaced pose is planned for the worst arrival point instead: at
    least `shift_m` from the failed pose and `min_range_m` from the sign.

    Near views before far ones: the sightline poses are first kept within
    `max_range_m` of the sign for every arrival point. 12-03 runs: after a
    failure from 3.7 m or 4.7 m the sightline revisit stopped 3.2 m and
    4.4 m away. The far shift and a far original pose come last, for signs
    that can only be reached from far. A provisional sign already has far
    evidence, so every candidate for it must allow a near arrival.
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
    _, _, distances = reachable_geometry(data, resolution, origin, robot_xy, clearance)

    near_limit = max_range_m - arrival_tolerance_m
    near_only = getattr(entry, "provisional", False)

    def reachable(vx, vy):
        if near_only and math.hypot(vx - tx, vy - ty) > near_limit + 1.e-9:
            return None, None
        c, r = world_to_grid(vx, vy, resolution, origin)
        if 0 <= r < distances.shape[0] and 0 <= c < distances.shape[1] and distances[r, c] >= 0:
            return (r, c), float(distances[r, c] * resolution)
        return None, None

    result = []
    surface = sign_surface(data, resolution, origin, (tx, ty), (x, y))
    if surface is not None:
        (nx, ny), wall_cell = surface
        frontal = []
        for order, angle in enumerate(frontal_angles_deg):
            co, si = math.cos(math.radians(angle)), math.sin(math.radians(angle))
            ux, uy = co * nx - si * ny, si * nx + co * ny
            for extra in frontal_extra_m:
                reach = min_distance + arrival_tolerance_m + extra
                vx, vy = tx + ux * reach, ty + uy * reach
                if math.hypot(vx - x, vy - y) + 1.e-9 < move:
                    continue
                cell, travel = reachable(vx, vy)
                if cell is None or not clear_view(data, cell, wall_cell):
                    continue
                yaw = aim_yaw((vx, vy), entry.position, cam_x, cam_y)
                if yaw is not None:
                    frontal.append(((abs(angle), extra, travel, order),
                                    Candidate(vx, vy, yaw, 0, travel, 0., kind="revisit")))
        result.extend(candidate for _, candidate in sorted(frontal, key=lambda item: item[0]))

    shifted = distance - move
    if shifted < min_distance + arrival_tolerance_m:
        shifted = max(distance + move, min_distance + arrival_tolerance_m)
    near_shift = min(shifted, near_limit) if near_limit + 1.e-9 >= min_distance + arrival_tolerance_m else None
    original_near = min_distance <= distance + 1.e-9 and distance <= max_range_m + 1.e-9
    along = [near_shift] if near_shift is not None else []
    choices = [(tx + dx / distance * r, ty + dy / distance * r) for r in along]
    if original_near:
        choices.append((x, y))
    if near_shift is None or shifted > near_shift + 1.e-9:
        choices.append((tx + dx / distance * shifted, ty + dy / distance * shifted))
    if distance + 1.e-9 >= min_distance and not original_near:
        choices.append((x, y))
    for vx, vy in choices:
        cell, travel = reachable(vx, vy)
        if cell is None:
            continue
        yaw = aim_yaw((vx, vy), entry.position, cam_x, cam_y)
        if yaw is not None:
            result.append(Candidate(vx, vy, yaw, 0, travel, 0., kind="revisit"))
    return result
