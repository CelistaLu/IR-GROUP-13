"""Camera coverage of oriented, reachable wall surfaces in the online occupancy map."""
from collections import defaultdict
from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

try:
    from .frontier_core import reachable_geometry, world_to_grid
    from .frontier_cleanup import clear_view
except ImportError:
    from frontier_core import reachable_geometry, world_to_grid
    from frontier_cleanup import clear_view


@dataclass(frozen=True)
class WallSettings:
    enabled: bool = True
    min_face_m: float = .4
    min_depth_m: float = 1.
    max_depth_m: float = 1.4
    half_bearing_rad: float = math.radians(18.)
    incidence_rad: float = math.radians(50.)
    drift_m: float = .1
    standoff_m: float = 1.2
    alternate_angle_rad: float = math.radians(45.)
    arc_rad: float = math.radians(40.)
    path_cost: float = .5
    max_viewpoints: int = 40
    max_attempts: int = 2
    # A viewpoint must promise at least this much new wall (about one board
    # width). Without it the greedy order spends most trips on single cells.
    min_gain_m: float = .4
    # Candidate seeds along each oriented side. One arc covers about 1.9 m of
    # wall at the standoff, so seeding every 5 cm cell only repeated the same
    # view (0 seeds every eligible cell, the previous behaviour).
    seed_spacing_m: float = .2
    # Drop a lower-ranked candidate whose targets overlap a kept one by more
    # than this fraction of the smaller target set (1 keeps everything).
    max_target_overlap: float = .5
    cam_x: float = .064
    cam_y: float = -.047

    def __post_init__(self):
        if (not 0 < self.min_depth_m <= self.standoff_m <= self.max_depth_m
                or not 0 < self.half_bearing_rad < math.pi / 2
                or not 0 < self.incidence_rad < math.pi / 2
                or not 0 <= self.alternate_angle_rad <= math.pi / 2
                or not 0 < self.arc_rad <= math.pi
                or min(self.min_face_m, self.drift_m) <= 0 or self.path_cost < 0
                or not 0 <= self.min_gain_m < math.inf
                or not 0 <= self.seed_spacing_m < math.inf
                or not 0 <= self.max_target_overlap <= 1
                or self.max_viewpoints < 1 or self.max_attempts < 1):
            raise ValueError("invalid camera wall-view parameters")


@dataclass(frozen=True)
class WallCandidate:
    x: float
    y: float
    yaw: float
    travel_distance: float
    score: float
    expected_wall_length_m: float
    arc_rad: float
    target_ids: tuple
    kind: str = "wall_view"


def _camera(pose, settings):
    x, y, yaw = pose
    co, si = math.cos(yaw), math.sin(yaw)
    return (x + co * settings.cam_x - si * settings.cam_y,
            y + si * settings.cam_x + co * settings.cam_y, co, si)


def _in_view(dx, dy, nx, ny, co, si, s):
    depth = dx * co + dy * si
    lateral = dy * co - dx * si
    return ((depth >= s.min_depth_m - 1.e-9) & (depth <= s.max_depth_m + 1.e-9)
            & (np.abs(lateral) <= depth * math.tan(s.half_bearing_rad) + 1.e-9)
            & (-(dx * nx + dy * ny) >= np.hypot(dx, dy) * math.cos(s.incidence_rad) - 1.e-9))


def point_visible(data, resolution, origin, pose, xy, normal, settings, target_cell=None):
    """Use the same camera frustum, front-face and map LOS tests for one point.

    The unit normal points from the sign/wall towards free space. target_cell
    is optional (row, col) of its occupied surface cell.
    """
    cx, cy, co, si = _camera(pose, settings)
    if not _in_view(xy[0]-cx, xy[1]-cy, *normal, co, si, settings):
        return False
    c, r = world_to_grid(cx, cy, resolution, origin)
    if target_cell is None:
        ec, er = world_to_grid(*xy, resolution, origin)
        target_cell = er, ec
    return (0 <= r < data.shape[0] and 0 <= c < data.shape[1] and 0 <= data[r, c] <= 20
            and 0 <= target_cell[0] < data.shape[0] and 0 <= target_cell[1] < data.shape[1]
            and clear_view(data, (r, c), target_cell))


def _straight_runs(points, epsilon=.8):
    """Split an oriented raster contour into straight sides, retaining stair steps."""
    todo = [(0, len(points) - 1)]
    while todo:
        i, j = todo.pop()
        if j <= i + 1:
            yield i, j
            continue
        dx, dy = points[j] - points[i]
        offsets = points[i+1:j] - points[i]
        length = math.hypot(dx, dy)
        distances = (np.abs(offsets[:, 0] * dy - offsets[:, 1] * dx) / length
                     if length else np.hypot(offsets[:, 0], offsets[:, 1]))
        k = int(np.argmax(distances))
        if distances[k] <= epsilon:
            yield i, j
        else:
            cut = i + 1 + k
            todo.extend(((cut, j), (i, cut)))


def _surfaces(data, res, origin, connected, minimum):
    """Trace each exposed side on lattice vertices with occupied space on the left."""
    r, c = np.nonzero(data >= 65)
    rows, cols = data.shape
    edges, incoming, outgoing = [], defaultdict(list), defaultdict(list)
    for nx, ny in ((1, 0), (0, 1), (-1, 0), (0, -1)):
        rr, cc = r + ny, c + nx
        valid = (rr >= 0) & (cc >= 0) & (rr < rows) & (cc < cols)
        ok = valid.copy()
        ok[valid] = connected[rr[valid], cc[valid]]
        for row, col in zip(r[ok], c[ok]):
            mx, my = 2*int(col) + 1 + nx, 2*int(row) + 1 + ny
            start = ((mx + ny)//2, (my - nx)//2)
            end = ((mx - ny)//2, (my + nx)//2)
            outgoing[start].append(len(edges))
            incoming[end].append(len(edges))
            edges.append((start, end, (int(row), int(col))))
    used = set()
    seeds = sorted(range(len(edges)), key=lambda k: bool(incoming[edges[k][0]]))
    locations, normals, cells, lengths, sides = [], [], [], [], []
    co, si = math.cos(origin[2]), math.sin(origin[2])
    side = 0
    for seed in seeds:
        if seed in used:
            continue
        chain, k = [], seed
        while k not in used:
            used.add(k)
            chain.append(k)
            options = [n for n in outgoing[edges[k][1]] if n not in used]
            if not options:
                break
            # At diagonally touching obstacles, follow the same occupied cell.
            k = next((n for n in options if edges[n][2] == edges[k][2]), options[0])
        points = np.array([edges[k][0] for k in chain] + [edges[chain[-1]][1]], dtype=float)
        # Start a closed contour at a sharp corner so a long side is not split
        # at an arbitrary first cell. The farthest point provides a stable cut.
        if np.array_equal(points[0], points[-1]):
            pivot = int(np.argmax(np.linalg.norm(points[:-1] - points.mean(axis=0), axis=1)))
            chain = chain[pivot:] + chain[:pivot]
            points = np.array([edges[k][0] for k in chain] + [edges[chain[-1]][1]], dtype=float)
        for a, b in _straight_runs(points):
            dx, dy = points[b] - points[a]
            span = math.hypot(dx, dy)
            if span * res + 1.e-9 < minimum:
                continue
            nx, ny = dy / span, -dx / span
            normal = (co*nx - si*ny, si*nx + co*ny)
            for index in range(a, b):
                mx, my = (points[index] + points[index+1]) * (.5 * res)
                locations.append((origin[0]+co*mx-si*my, origin[1]+si*mx+co*my))
                normals.append(normal)
                cells.append(edges[chain[index]][2])
                lengths.append(span * res / (b-a))
                sides.append(side)
            side += 1
    return (np.array(locations, dtype=float).reshape(-1, 2), np.array(normals, dtype=float).reshape(-1, 2),
            np.array(cells, dtype=int).reshape(-1, 2), np.array(lengths), np.array(sides, dtype=int))


class WallViews:
    """Single-worker online coverage tracker. Persistent keys are map-frame anchors."""
    def __init__(self, settings=None):
        self.settings = settings or WallSettings()
        self.data = None
        self.anchor_xy, self.anchor_normals = [], []
        self.seen, self.abandoned = set(), set()
        self.attempt_counts = defaultdict(int)
        self.tried = []
        self.ids = np.array([], dtype=int)
        self.lengths = np.array([])
        self.tree = None
        self._arcs = {}
        self._los = {}  # (camera cell, surface cell) -> clear_view on the current map.

    def update_map(self, data, resolution, origin, robot_xy):
        if not self.settings.enabled or robot_xy is None:
            return
        data = np.asarray(data)
        col, row = world_to_grid(*robot_xy[:2], resolution, origin)
        if not (0 <= row < data.shape[0] and 0 <= col < data.shape[1] and 0 <= data[row, col] <= 20):
            return
        if (self.data is not None and self.res == resolution and self.origin == tuple(origin)
                and np.array_equal(data, self.data) and self.connected[row, col]):
            return
        labels, _ = ndimage.label((data >= 0) & (data <= 20))
        self.connected = labels == labels[row, col]
        self.data, self.res, self.origin = data.copy(), resolution, tuple(origin)
        self.xy, self.normals, self.cells, self.lengths, self.sides = _surfaces(
            data, resolution, origin, self.connected, self.settings.min_face_m)
        self.tree = cKDTree(self.xy) if len(self.xy) else None
        self.ids = np.full(len(self.xy), -1, dtype=int)
        if self.anchor_xy and self.tree:
            old_xy = np.asarray(self.anchor_xy)
            old_normals = np.asarray(self.anchor_normals)
            matches = cKDTree(old_xy).query_ball_point(self.xy, self.settings.drift_m + 1.e-9)
            pairs = []
            for i, choices in enumerate(matches):
                for j in choices:
                    if old_normals[j] @ self.normals[i] >= math.cos(math.radians(35.)):
                        pairs.append((float(np.sum((old_xy[j] - self.xy[i])**2)), i, j))
            used = set()
            for _, i, j in sorted(pairs):
                if self.ids[i] == -1 and j not in used:
                    self.ids[i] = j
                    used.add(j)
        for i in np.flatnonzero(self.ids == -1):
            self.ids[i] = len(self.anchor_xy)
            self.anchor_xy.append(self.xy[i].copy())
            self.anchor_normals.append(self.normals[i].copy())
        self._arcs.clear()
        self._los.clear()

    def _clear(self, camera_cell, surface_cell):
        """Memoized clear_view: nearby arc poses share most camera/surface cell pairs."""
        key = (*camera_cell, int(surface_cell[0]), int(surface_cell[1]))
        hit = self._los.get(key)
        if hit is None:
            if len(self._los) >= 500000:  # Bound memory on very large maps.
                self._los.clear()
            hit = self._los[key] = clear_view(self.data, camera_cell, surface_cell)
        return hit

    def _visible(self, pose, nearby=None):
        if self.tree is None:
            return np.array([], dtype=int)
        s = self.settings
        cx, cy, co, si = _camera(pose, s)
        c, r = world_to_grid(cx, cy, self.res, self.origin)
        if not (0 <= r < self.data.shape[0] and 0 <= c < self.data.shape[1]
                and 0 <= self.data[r, c] <= 20):
            return np.array([], dtype=int)
        if nearby is None:
            nearby = np.array(self.tree.query_ball_point((cx, cy), s.max_depth_m/math.cos(s.half_bearing_rad)+1.e-9), dtype=int)
        dx, dy = (self.xy[nearby] - [cx, cy]).T
        nx, ny = self.normals[nearby].T
        hits = nearby[_in_view(dx, dy, nx, ny, co, si, s)]
        return np.array([i for i in hits if self._clear((r, c), self.cells[i])], dtype=int)

    def observe(self, pose, camera_fresh):
        if not self.settings.enabled or not camera_fresh or pose is None:
            return 0.
        hits = self._visible(pose)
        new = [i for i in hits if self.ids[i] not in self.seen]
        keys = self.ids[new]
        self.seen.update(keys)
        self.abandoned.difference_update(keys)
        return float(self.lengths[new].sum())

    def _arc_hits(self, x, y, yaw):
        key = (x, y, yaw)
        if key not in self._arcs:
            s = self.settings
            reach = s.max_depth_m/math.cos(s.half_bearing_rad) + math.hypot(s.cam_x, s.cam_y)
            local = np.array(self.tree.query_ball_point((x, y), reach+1.e-9), dtype=int)
            # Include both endpoints and center. Add intermediate poses for
            # narrow configured frusta. Real credit comes only from observe().
            steps = max(2, 2*math.ceil(s.arc_rad/(2*s.half_bearing_rad)))
            hits = [self._visible((x, y, yaw+step*s.arc_rad/steps), local)
                    for step in range(steps+1)]
            self._arcs[key] = np.unique(np.concatenate(hits))
        return self._arcs[key]

    def _unseen(self):
        return np.array([k not in self.seen and k not in self.abandoned for k in self.ids], dtype=bool)

    def _tried_pose(self, x, y, yaw):
        for tx, ty, old_yaw in self.tried:
            delta = math.atan2(math.sin(yaw-old_yaw), math.cos(yaw-old_yaw))
            if math.hypot(x-tx, y-ty) <= self.settings.drift_m and abs(delta) < math.radians(8):
                return True
        return False

    def candidates(self, robot_xy, clearance=.23):
        s = self.settings
        if not s.enabled or self.tree is None or len(self.tried) >= s.max_viewpoints or robot_xy is None:
            return []
        _, _, distances = reachable_geometry(self.data, self.res, self.origin, robot_xy[:2], clearance)
        unseen = self._unseen()
        eligible = unseen & np.array([self.attempt_counts.get(k, 0) < s.max_attempts for k in self.ids])
        options = []
        for angle in (0., s.alternate_angle_rad/2., -s.alternate_angle_rad/2.,
                      s.alternate_angle_rad, -s.alternate_angle_rad):
            for distance in dict.fromkeys((s.standoff_m, s.min_depth_m, s.max_depth_m)):
                options.append((angle, distance))
        candidates = {}
        # Sides are contiguous runs, so differences of this running length
        # within one side measure distance along it.
        along = np.cumsum(self.lengths)
        last_seed = {}
        for i in np.flatnonzero(eligible):
            side = int(self.sides[i])
            if side in last_seed and along[i] - last_seed[side] + 1.e-9 < s.seed_spacing_m:
                continue
            nx, ny = self.normals[i]
            for angle, distance in options:
                co, si = math.cos(angle), math.sin(angle)
                fx, fy = -(co*nx-si*ny), -(si*nx+co*ny)
                yaw = math.atan2(fy, fx) - s.arc_rad / 2.
                # Put the optical center at the prescribed range midway through the arc.
                x = self.xy[i, 0] - fx*(distance+s.cam_x) + fy*s.cam_y
                y = self.xy[i, 1] - fy*(distance+s.cam_x) - fx*s.cam_y
                col, row = world_to_grid(x, y, self.res, self.origin)
                if (not 0 <= row < distances.shape[0] or not 0 <= col < distances.shape[1]
                        or distances[row, col] < 0 or self._tried_pose(x, y, yaw)):
                    continue
                hits = self._arc_hits(x, y, yaw)
                if i not in hits:
                    continue
                # The target segment is the portion of this same oriented side
                # observable by this arc. A long wall can have multiple segments.
                targets = hits[eligible[hits] & (self.sides[hits] == self.sides[i])]
                ids = tuple(int(k) for k in self.ids[targets])
                gain = float(self.lengths[hits[unseen[hits]]].sum())
                # A feasible view from this seed (even a low-gain one) covers
                # its neighbours; an infeasible seed passes the role on.
                last_seed[side] = along[i]
                if gain + 1.e-9 < s.min_gain_m:
                    break  # Leftover fragments stay unseen; not worth a trip.
                travel = float(distances[row, col]*self.res)
                score = gain/(1.+s.path_cost*travel)
                candidate = WallCandidate(float(x), float(y), yaw, travel, score, gain, s.arc_rad, ids)
                key = (row, col, round(yaw, 3))
                if key not in candidates or score > candidates[key].score:
                    candidates[key] = candidate
                break
        ranked = sorted(candidates.values(), key=lambda p: (-p.score, p.travel_distance, p.x, p.y, p.yaw))
        return self._distinct(ranked)

    def _distinct(self, ranked):
        """Greedy suppression of near-duplicates, so the first few planned are real alternatives.

        Neighbouring seeds produce almost the same view (11-29 loop map: the
        1st and 3rd candidates were 5 cm apart with 94% shared targets). A
        planner rejection of one then predicts rejection of the other, and the
        node only plans the first `candidates_per_request` before reselecting.
        """
        limit = self.settings.max_target_overlap
        kept, kept_targets = [], []
        for candidate in ranked:
            targets = set(candidate.target_ids)
            if any(len(targets & other) > limit * min(len(targets), len(other)) + 1.e-9
                   for other in kept_targets):
                continue
            kept.append(candidate)
            kept_targets.append(targets)
        return kept

    def claim(self, candidate):
        s = self.settings
        if not s.enabled or len(self.tried) >= s.max_viewpoints or self._tried_pose(candidate.x, candidate.y, candidate.yaw):
            return False
        keys = [k for k in candidate.target_ids if k not in self.seen and k not in self.abandoned]
        if not keys or any(self.attempt_counts.get(k, 0) >= s.max_attempts for k in keys):
            return False
        self.tried.append((candidate.x, candidate.y, candidate.yaw))
        for k in keys:
            self.attempt_counts[k] += 1
        return True

    def remaining_gain(self, candidate):
        if self.tree is None or not self.settings.enabled:
            return 0.
        hits = self._arc_hits(candidate.x, candidate.y, candidate.yaw)
        unseen = self._unseen()
        if not any(self.ids[i] in candidate.target_ids for i in hits[unseen[hits]]):
            return 0.
        return float(self.lengths[hits[unseen[hits]]].sum())

    def finish(self, candidate, swept=True):
        if swept:
            self.abandoned.update(k for k in candidate.target_ids if k not in self.seen)

    def summary(self):
        total = float(self.lengths.sum())
        seen = float(sum(v for k, v in zip(self.ids, self.lengths) if k in self.seen))
        abandoned = float(sum(v for k, v in zip(self.ids, self.lengths) if k in self.abandoned))
        return dict(wall_total_m=total, wall_seen_m=seen, wall_abandoned_m=abandoned,
                    wall_unseen_m=max(0., total-seen), wall_remaining_m=max(0., total-seen-abandoned),
                    wall_viewpoint_attempts=len(self.tried))
