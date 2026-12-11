"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = q
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2), l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)   # law of cosines
    if abs(c2) > 1 + 1e-12:
        return None
    q2 = math.acos(min(1.0, max(-1.0, c2)))
    if elbow_up:
        q2 = -q2
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([wrap(q1), wrap(q2)])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, bool)
    out = occ.copy()
    if radius <= 0:
        return out
    r = radius / res
    k = int(math.floor(r + 1e-9))
    nx, ny = occ.shape
    for di in range(-k, k + 1):
        for dj in range(-k, k + 1):
            if di * di + dj * dj > r * r + 1e-9 or (di == 0 and dj == 0):
                continue
            src = occ[max(0, -di):nx - max(0, di), max(0, -dj):ny - max(0, dj)]
            out[max(0, di):nx - max(0, -di), max(0, dj):ny - max(0, -dj)] |= src
    return out
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, bool) if occ is None else np.array(occ, bool, copy=True)
    x, y, yaw = pose[0], pose[1], pose[2]
    for r, a in zip(ranges, angles):
        if r >= max_range:
            continue
        hx, hy = x + r * math.cos(yaw + a), y + r * math.sin(yaw + a)
        cell = (int(math.floor((hx - spec.x0) / spec.res)), int(math.floor((hy - spec.y0) / spec.res)))
        if spec.inside(cell):
            hits[cell] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ = np.asarray(occ, bool)
    nx, ny = occ.shape
    start, goal = tuple(int(c) for c in start), tuple(int(c) for c in goal)
    for c in (start, goal):
        if not (0 <= c[0] < nx and 0 <= c[1] < ny) or occ[c]:
            return None, 0

    def h(c):   # octile distance, admissible for 8-connected moves
        dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
        return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)

    g = {start: 0.0}
    parent = {start: None}
    heap = [(h(start), 0.0, start)]
    closed = set()
    n_expanded = 0
    while heap:
        _, cost, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        closed.add(cur)
        n_expanded += 1
        if cur == goal:
            path = []
            while cur is not None:
                path.append(cur)
                cur = parent[cur]
            return path[::-1], n_expanded
        i, j = cur
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if di == 0 and dj == 0:
                    continue
                ni, nj = i + di, j + dj
                if not (0 <= ni < nx and 0 <= nj < ny) or occ[ni, nj]:
                    continue
                if di and dj and (occ[i + di, j] or occ[i, j + dj]):
                    continue   # no corner cutting
                new = cost + (math.sqrt(2) if di and dj else 1.0)
                if new < g.get((ni, nj), math.inf):
                    g[(ni, nj)] = new
                    parent[(ni, nj)] = cur
                    heapq.heappush(heap, (new + h((ni, nj)), new, (ni, nj)))
    return None, n_expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start, goal = np.asarray(start, float), np.asarray(goal, float)
    xmin, ymin, xmax, ymax = bounds
    nodes = np.zeros((n_iter + 1, 2))
    nodes[0] = start
    parent, cost, children = [-1], [0.0], [[]]
    n = 1
    near_goal = []          # nodes with a free segment to the goal
    first_iter = None

    def update_subtree(k, delta):
        stack = [k]
        while stack:
            q = stack.pop()
            cost[q] -= delta
            stack.extend(children[q])

    for it in range(n_iter):
        sample = goal if rng.random() < goal_bias else np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        d2 = np.sum((nodes[:n] - sample) ** 2, axis=1)
        near = int(np.argmin(d2))
        dist = math.sqrt(d2[near])
        if dist < 1e-9:
            continue
        new = nodes[near] + (sample - nodes[near]) * min(1.0, step / dist)
        if not is_free(nodes[near], new):
            continue
        # choose parent: the neighbour within radius with the lowest cost-to-come through a free segment
        dn = np.sqrt(np.sum((nodes[:n] - new) ** 2, axis=1))
        nbrs = [int(k) for k in np.flatnonzero(dn <= radius)]
        best, best_cost = near, cost[near] + float(dn[near])
        for k in nbrs:
            c = cost[k] + float(dn[k])
            if c < best_cost and k != near and is_free(nodes[k], new):
                best, best_cost = k, c
        nodes[n] = new
        parent.append(best)
        cost.append(best_cost)
        children.append([])
        children[best].append(n)
        new_id = n
        n += 1
        # rewire: neighbours that get cheaper through the new node
        for k in nbrs:
            c = best_cost + float(dn[k])
            if c < cost[k] - 1e-12 and is_free(new, nodes[k]):
                children[parent[k]].remove(k)
                parent[k] = new_id
                children[new_id].append(k)
                update_subtree(k, cost[k] - c)
        if np.linalg.norm(new - goal) <= goal_tol and is_free(new, goal):
            near_goal.append(new_id)
            if first_iter is None:
                first_iter = it

    if not near_goal:
        return None, {"n_nodes": n, "cost": math.inf, "first_iter": None}
    end = min(near_goal, key=lambda k: cost[k] + float(np.linalg.norm(nodes[k] - goal)))
    path = []
    k = end
    while k != -1:
        path.append(nodes[k])
        k = parent[k]
    path = np.array(path[::-1])
    if np.linalg.norm(path[-1] - goal) > 1e-12:
        path = np.vstack([path, goal])
    length = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    return path, {"n_nodes": n, "cost": length, "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    pts = [np.asarray(q, float) for q in path]
    for _ in range(n_iter):
        if len(pts) < 3:
            break
        i, j = sorted(int(q) for q in rng.integers(0, len(pts), 2))
        if j - i < 2:
            continue
        if is_free(pts[i], pts[j]):
            pts = pts[:i + 1] + pts[j:]
    return np.array(pts)
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(np.asarray(path, float), spacing)
    if len(p) < 3:
        return np.zeros(0)
    a, b, c = p[:-2], p[1:-1], p[2:]
    ab, bc, ca = b - a, c - b, a - c
    cross = ab[:, 0] * (c - a)[:, 1] - ab[:, 1] * (c - a)[:, 0]          # 2 * signed area, > 0 for a left turn
    den = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ca, axis=1)
    return np.where(den > 1e-12, 2 * cross / np.maximum(den, 1e-12), 0.0)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    path = np.asarray(path, float)
    x, y, yaw = pose[0], pose[1], pose[2]
    pos = np.array([x, y])
    idx = int(min(max(idx, 0), len(path) - 1))
    # 1. closest point, only forward and within 2 * lookahead m of path
    seg = np.linalg.norm(np.diff(path[idx:], axis=0), axis=1)
    reach = np.r_[0.0, np.cumsum(seg)]
    end = idx + int(np.searchsorted(reach, 2 * lookahead, side="right"))
    window = path[idx:max(end, idx + 1)]
    idx += int(np.argmin(np.linalg.norm(window - pos, axis=1)))
    # 2. first point at least lookahead away, else the last point
    far = np.flatnonzero(np.linalg.norm(path[idx:] - pos, axis=1) >= lookahead)
    target = path[idx + int(far[0])] if len(far) else path[-1]
    # 3. steering
    dx, dy = target[0] - x, target[1] - y
    L = math.hypot(dx, dy)
    alpha = float(wrap(math.atan2(dy, dx) - yaw))
    if abs(alpha) > math.pi / 2:
        return 0.0, w_max * math.copysign(1.0, alpha), idx, target
    v = v_ref
    w = 2 * v_ref * math.sin(alpha) / L if L > 1e-9 else 0.0
    if abs(w) > w_max:
        v = v_ref * w_max / abs(w)      # same radius v / w
        w = math.copysign(w_max, w)
    return v, w, idx, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    path = resample(np.asarray(path, float), 0.05)
    goal = path[-1]
    x0, y0, yaw0 = world.start if start_pose is None else start_pose
    state = np.array([x0, y0, yaw0, 0.0, 0.0], float)
    traj = [state.copy()]
    idx = 0
    status = "timeout"
    for _ in range(int(round(max_time / DT))):
        dist = float(np.linalg.norm(state[:2] - goal))
        if dist <= goal_tol:
            status = "goal"
            break
        v_cmd = v_ref if dist >= lookahead else max(0.1, v_ref * dist / lookahead)   # slow down near the goal
        v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, v_cmd)
        state = unicycle_step(state, v, w)
        traj.append(state.copy())
        if world.collides(state[:2]):
            status = "collision"
            break
    else:
        if float(np.linalg.norm(state[:2] - goal)) <= goal_tol:
            status = "goal"
    traj = np.array(traj)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": traj}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
