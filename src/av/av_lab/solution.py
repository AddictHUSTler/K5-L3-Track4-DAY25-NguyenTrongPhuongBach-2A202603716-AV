"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = (float(q) for q in state[:4])
    lr = wheelbase / 2
    beta = math.atan(lr / wheelbase * math.tan(steer))
    x += v * math.cos(yaw + beta) * dt
    y += v * math.sin(yaw + beta) * dt
    yaw += v / lr * math.sin(beta) * dt
    v = max(0.0, v + accel * dt)
    return np.array([x, y, yaw, v])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    if steer == 0:
        return math.inf
    return wheelbase / math.tan(steer)
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    g = np.asarray(blocked, bool)
    H, W = g.shape
    start, goal = tuple(start), tuple(goal)
    if g[start] or g[goal]:
        return None

    def h(cell):
        return math.hypot(cell[0] - goal[0], cell[1] - goal[1])

    cost = {start: 0.0}
    parent = {start: None}
    heap = [(h(start), 0.0, start)]
    closed = set()
    while heap:
        _, c, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1]
        closed.add(cur)
        r, col = cur
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nr, nc = r + dr, col + dc
                if not (0 <= nr < H and 0 <= nc < W) or g[nr, nc]:
                    continue
                if dr and dc and (g[r, nc] or g[nr, col]):
                    continue  # no corner cutting
                nxt = (nr, nc)
                new = c + (math.sqrt(2) if dr and dc else 1.0)
                if new < cost.get(nxt, math.inf):
                    cost[nxt] = new
                    parent[nxt] = cur
                    heapq.heappush(heap, (new + h(nxt), new, nxt))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    sx, sy, _ = env.start
    gx, gy, gyaw = env.goal
    start, goal = np.array([sx, sy]), np.array([gx, gy])

    def clear(a, b, margin=margin):
        """Car footprint stays free along a -> b, also shifted ``margin`` to either side."""
        seg = b - a
        length = float(np.hypot(*seg))
        if length < 1e-9:
            return True
        head = math.atan2(seg[1], seg[0])
        nrm = np.array([-seg[1], seg[0]]) / length
        for u in np.linspace(0.0, 1.0, max(2, int(math.ceil(length / 0.25)) + 1)):
            q = a + u * seg
            for off in (0.0, margin, -margin):
                if not env.pose_free(q[0] + off * nrm[0], q[1] + off * nrm[1], head):
                    return False
        return True

    def build(approach):
        """A* to the first approach point (or the goal), then the approach points, shortcut, fillet, resample."""
        end = approach[0] if approach else goal
        s_cell, e_cell = env.cell_of(*start), env.cell_of(*end)
        cells = None
        for m in range(margin_cells + 1, -1, -1):   # thinner margin if no path
            grid = inflate(env.grid, m)
            grid[s_cell] = grid[e_cell] = False
            cells = astar(grid, s_cell, e_cell)
            if cells is not None:
                break
        if cells is None:
            return None
        pts = np.array([[(c + 0.5) * env.cell, (r + 0.5) * env.cell] for r, c in cells])
        pts[0], pts[-1] = start, end
        if approach:
            pts = np.vstack([pts, *approach[1:], goal])
        keep, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not clear(pts[i], pts[j]):
                j -= 1
            keep.append(pts[j])
            i = j
        # drop waypoints on a straight line, so each corner keeps the full length of its legs for the arc
        out = [keep[0]]
        for k in range(1, len(keep) - 1):
            u, w = keep[k] - out[-1], keep[k + 1] - keep[k]
            if abs(u[0] * w[1] - u[1] * w[0]) > 1e-6 * np.hypot(*u) * np.hypot(*w):
                out.append(keep[k])
        out.append(keep[-1])
        return resample(fillet(np.array(out), radius, env.pose_free), spacing)

    def drivable(path):
        chk = env.check_path(path)
        if not (chk["valid"] and chk["curvature_ok"]):
            return False
        head = np.arctan2(*np.diff(path, axis=0).T[::-1])
        return all(env.pose_free(q[0], q[1], h) for q, h in zip(path[1:], head))

    # Enter the bay on a straight final leg of ``a`` m (heading ``gyaw + psi``, ``psi`` small so the car
    # still fits in the bay), reached at an angle ``phi`` from a point 3.5 m further back.
    # Long straight entries are tried first, with the side margin, then without it (tight bays);
    # the first candidate that passes the checks is returned.
    def unit(h):
        return np.array([math.cos(h), math.sin(h)])

    cands = sorted(((a, psi, phi) for a in (6.0, 5.0, 4.0, 3.0, 2.5, 2.0) for psi in (0.0, 0.25, -0.25, 0.5, -0.5)
                    for phi in (0.0, 0.5, -0.5, 0.8, -0.8, 1.05, -1.05)),
                   key=lambda c: (-c[0], abs(c[1]), abs(c[2])))
    cands = [c + (m,) for m in (margin, 0.0) for c in cands] + [(0.0, 0.0, 0.0, margin)]
    best = None
    for a, psi, phi, m in cands:
        if not a:
            approach = []
        else:
            p1 = goal - a * unit(gyaw + psi)
            p0 = p1 - 3.5 * unit(gyaw + psi + phi)
            if not clear(p1, goal, m) or (phi and not clear(p0, p1, m)):
                continue
            approach = [p0, p1] if phi else [p1]
        path = build(approach)
        if path is None:
            continue
        if drivable(path):
            return path
        best = path if best is None else best
    return best
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    c0, c1, c2 = d0, d_dot0, 0.0
    A = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]])
    b = np.array([d1 - c0 - c1 * T, -c1, 0.0])
    c3, c4, c5 = np.linalg.solve(A, b)
    coeffs = np.array([c0, c1, c2, c3, c4, c5])
    t = np.linspace(0.0, T, int(round(T / dt)) + 1)
    d = np.polyval(coeffs[::-1], t)
    jerk = 6 * c3 + 24 * c4 * t + 60 * c5 * t ** 2
    s = s0 + v * t
    x, y, _ = road.to_xy(s, d)
    return {"t": t, "s": s, "d": d, "xy": np.stack([x, y], axis=1), "jerk_cost": float(np.sum(jerk ** 2) * dt),
            "coeffs": coeffs}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D = abs(D)
    if D == 0:
        return 0.0
    t_acc = math.sqrt(10 / math.sqrt(3) * D / a_lat_max)   # from 10/sqrt(3) D / T^2 <= a_lat_max
    t_jerk = (60 * D / j_lat_max) ** (1 / 3)               # from 60 D / T^3 <= j_lat_max
    return max(t_acc, t_jerk)
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, prev = state
    integral = min(max(integral + err * dt, -i_limit), i_limit)   # anti wind-up
    deriv = 0.0 if prev is None else (err - prev) / dt            # no derivative kick on the first call
    u = kp * err + ki * integral + kd * deriv
    u = min(max(u, -limit), limit)
    return u, (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = pose[0], pose[1], pose[2]
    dx, dy = target[0] - x, target[1] - y
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    l2 = dx * dx + dy * dy
    if l2 < 1e-6:
        return 0.0
    return math.atan2(2 * wheelbase * ly, l2)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    x, y, yaw = pose[0], pose[1], pose[2]
    fx, fy = x + wheelbase / 2 * math.cos(yaw), y + wheelbase / 2 * math.sin(yaw)
    path_xy = np.asarray(path_xy, float)
    p = int(np.argmin((path_xy[:, 0] - fx) ** 2 + (path_xy[:, 1] - fy) ** 2))
    py = path_yaw[p]
    e = -(fx - path_xy[p, 0]) * math.sin(py) + (fy - path_xy[p, 1]) * math.cos(py)   # > 0: axle left of path
    return _wrap(py - yaw) + math.atan2(-k * e, v + k_soft)
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s = float(obs["frenet"][0])
        if self.lane_d is None:
            self.lane_d = float(obs["lane"]["d_centers"][obs["lane"]["index"]])
        L = WHEELBASE
        if self.law == "pure_pursuit":
            ld = max(self.ld_min, self.ld_gain * v)
            tx, ty, _ = self.road.to_xy(s + ld, self.lane_d)
            rear = (x - L / 2 * math.cos(yaw), y - L / 2 * math.sin(yaw), yaw)   # pure pursuit works at the rear axle
            steer = pure_pursuit(rear, (float(tx), float(ty)))
        else:
            ss = s + np.arange(-2.0, 10.0, 0.1)
            px, py, pyaw = self.road.to_xy(ss, self.lane_d)
            steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k)
            if self.ff:
                steer += math.atan(L * float(self.road.curvature_at(s + L / 2)))
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))
        v_ref = curve_speed(self.road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, v_ref - v, 0.05, self.kp_v, self.ki_v, limit=3.0, i_limit=10.0)
        return steer, accel
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        if self.plan is None:
            return lane_d
        tau = min(max(t - self.plan["t0"], 0.0), self.plan["T"])
        return float(np.polyval(self.plan["coeffs"][::-1], tau))
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        if self.plan is not None or self.cooldown > 0:
            return
        lane_d = float(self.road.lane_d(self.target))
        new = None
        if self.blocked_ahead(lane_d, s, v, acts):
            best_gap = -1.0
            for lane in (self.target + 1, self.target - 1):        # safe neighbour lane with the most room ahead
                if not self.lane_is_safe(lane, s, d, v, acts):
                    continue
                lead = self.lead_gap(float(self.road.lane_d(lane)), s, acts)
                gap = math.inf if lead is None else lead[0]
                if gap > best_gap and not self.blocked_ahead(float(self.road.lane_d(lane)), s, v, acts):
                    new, best_gap = lane, gap
        elif self.target > self.home:                               # back to the right when it is free
            lane = self.target - 1
            if self.lane_is_safe(lane, s, d, v, acts) and self.lead_gap(float(self.road.lane_d(lane)), s, acts) is None:
                new = lane
        if new is None:
            return
        d1 = float(self.road.lane_d(new))
        T = max(self.t_lc, min_duration(d1 - d))
        d_dot0 = v * math.sin(float(obs["frenet"][2]))
        self.plan = quintic_lane_change(self.road, s, d, d_dot0, d1, v, T)
        self.plan.update(t0=float(obs["t"]), T=T)
        self.target = new
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        dt = 0.05
        t = float(obs["t"])
        x, y, yaw, v = (float(q) for q in obs["ego"][:4])
        s, d = float(obs["frenet"][0]), float(obs["frenet"][1])
        acts = self.perceive(obs)
        if self.target is None:
            self.target = self.home = int(obs["lane"]["index"])
        if self.plan is not None and t - self.plan["t0"] >= self.plan["T"]:
            self.plan, self.cooldown = None, 2.0                      # lane change finished
        self.cooldown = max(0.0, self.cooldown - dt)
        self._decide(obs, s, d, v, acts)
        lane_d = float(self.road.lane_d(self.target))

        # reference path: the planned d along the road, the time of each point taken at the current speed
        ss = s + np.arange(-2.0, 12.0, 0.1)
        dd = np.array([self._d_ref(t + (q - s) / max(v, 1.0), lane_d) for q in ss])
        px, py, ryaw = self.road.to_xy(ss, dd)
        pyaw = ryaw + np.arctan(np.gradient(dd, ss))
        steer = stanley((x, y, yaw), v, np.stack([px, py], axis=1), pyaw, k=self.k_lat, k_soft=self.k_soft)
        steer += math.atan(WHEELBASE * float(self.road.curvature_at(s + WHEELBASE / 2)))   # feed-forward
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))

        lanes = {lane_d, float(self.road.lane_d(self.road.lane_index(d)))}   # both lanes during a change
        self.accel = self.speed_command(s, d, v, sorted(lanes), acts, self.accel)
        extras = {"plan": self.plan["xy"]} if self.plan is not None else {}
        return steer, self.accel, extras
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    N = int(horizon)
    v = np.broadcast_to(np.asarray(v, float), (N,))
    kappa = np.broadcast_to(np.asarray(kappa, float), (N,))
    ref = np.broadcast_to(np.asarray(ref, float), (N,))

    def rollout(u):
        ey, ep = [float(e_y)], [float(e_psi)]
        for k in range(N):
            ey.append(ey[-1] + v[k] * dt * ep[-1])
            ep.append(ep[-1] + v[k] * dt / wheelbase * u[k] - v[k] * kappa[k] * dt)
        return np.array(ey), np.array(ep)

    # the predicted errors are affine in u: e = e_free + G u (columns from unit inputs)
    ey0, ep0 = rollout(np.zeros(N))
    Gy, Gp = np.zeros((N, N)), np.zeros((N, N))
    for j in range(N):
        uj = np.zeros(N)
        uj[j] = 1.0
        ey, ep = rollout(uj)
        Gy[:, j], Gp[:, j] = ey[1:] - ey0[1:], ep[1:] - ep0[1:]
    D = np.eye(N) - np.eye(N, k=-1)                     # u[k] - u[k-1]
    d0 = np.zeros(N)
    d0[0] = steer_prev
    # cost = q_y |ey - ref|^2 + q_psi |ep|^2 + r |u|^2 + r_rate |D u - d0|^2 = 0.5 u^T H u + g^T u + c
    H = 2 * (q_y * Gy.T @ Gy + q_psi * Gp.T @ Gp + r * np.eye(N) + r_rate * D.T @ D)
    g = 2 * (q_y * Gy.T @ (ey0[1:] - ref) + q_psi * Gp.T @ ep0[1:] - r_rate * D.T @ d0)
    c = q_y * np.sum((ey0[1:] - ref) ** 2) + q_psi * np.sum(ep0[1:] ** 2) + r_rate * steer_prev ** 2
    step = 1.0 / float(np.max(np.linalg.eigvalsh(H)))

    def project(u):
        u = np.clip(u, -max_steer, max_steer)
        prev = steer_prev
        for k in range(N):
            u[k] = min(max(u[k], prev - max_rate * dt), prev + max_rate * dt)
            prev = u[k]
        return u

    u = project(np.array(warm, float) if warm is not None else np.full(N, float(steer_prev)))
    for _ in range(iters):
        u = project(u - step * (H @ u + g))
    ey, ep = rollout(u)
    cost = float(0.5 * u @ H @ u + g @ u + c)
    return float(u[0]), {"u": u, "e_y": ey, "e_psi": ep, "cost": cost}
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    lat_clamped = brake = False
    if v > 0.1:
        d_max = math.atan(a_lat_max * wheelbase / v ** 2)       # from v^2 tan(delta) / L <= a_lat_max
        if abs(steer) > d_max:
            steer, lat_clamped = math.copysign(d_max, steer), True
    ttc = math.inf
    closing = v - v_lead
    if gap is not None and closing > 0:
        ttc = gap / closing
        if ttc < ttc_min:
            a_need = -closing ** 2 / (2 * max(gap - d0, 0.5))   # stop closing before d0
            accel, brake = min(accel, a_need), True
    return steer, accel, {"lat_clamped": lat_clamped, "ttc": ttc, "brake": brake}
    # END BONUS
