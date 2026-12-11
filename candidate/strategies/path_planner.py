"""
Lazy roadmap (Lazy-PRM) planner for ATLAS-6R, built only on the public tool API.

Idea
----
1. Try the direct joint-space segment start -> goal. If it is collision-free, done.
2. Otherwise sample "via" waypoints on a cylindrical grid around the robot base
   (several radii x heights x base angles), solve IK for each, and keep every
   collision-free joint configuration as a roadmap node.
3. Run Dijkstra over the (implicit, fully connected) roadmap where the edge cost is
   the estimated motion time of a joint move. Edges are collision-checked lazily:
   only edges on the current best path are checked; blocked ones are removed and
   Dijkstra is re-run until a fully verified path is found.

Everything is deterministic (fixed sample order, no randomness), so repeated runs
from a clean reset give identical metrics.
"""

from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Sequence, Tuple

# Joint limits from packages/robot-model/index.js (vmax rad/s, amax rad/s^2)
JOINT_VMAX = [2.2, 2.0, 2.4, 3.2, 3.2, 4.0]
JOINT_AMAX = [5.5, 5.0, 6.0, 8.0, 8.0, 10.0]
MOVE_OVERHEAD_S = 0.15  # dispatch/settle overhead per move command

Joints = List[float]


def move_time(a: Sequence[float], b: Sequence[float], speed: float = 1.0) -> float:
    """Exact simulator move time: synchronized trapezoidal profile (same formula as
    computeJointMoveDuration in packages/robot-model/index.js) + command overhead.
    Every waypoint is a full stop, so extra waypoints pay accel/decel + 0.15 s."""
    t_max = 0.0
    for x, y, v, acc in zip(a, b, JOINT_VMAX, JOINT_AMAX):
        dq = abs(x - y)
        if dq < 1e-9:
            continue
        v, acc = v * speed, acc * speed
        t = 2 * math.sqrt(dq / acc) if dq <= v * v / acc else dq / v + v / acc
        t_max = max(t_max, t)
    return MOVE_OVERHEAD_S + t_max


JOINT_WEIGHT = 0.03  # s per rad: small tie-breaker so equal-time routes prefer less joint travel


def edge_cost(a: Sequence[float], b: Sequence[float], speed: float = 1.0) -> float:
    return move_time(a, b, speed) + JOINT_WEIGHT * sum(abs(x - y) for x, y in zip(a, b))


def wrap_yaw_square(yaw: float) -> float:
    """A square box looks identical every 90 deg; pick the equivalent yaw in [-pi/4, pi/4]."""
    q = math.pi / 2
    return yaw - q * round(yaw / q)


class Planner:
    def __init__(self, client, workspace: Dict[str, float], margin: float = 0.008) -> None:
        self.c = client
        self.ws = workspace
        self.margin = margin
        self._seg_cache: Dict[Tuple, bool] = {}
        self.stats = {"segChecks": 0, "poseChecks": 0, "ikCalls": 0}

    # ------------------------------------------------------------------ queries
    def ik_all(self, pos: Sequence[float], yaw: float, seed: Optional[Joints] = None) -> List[Joints]:
        self.stats["ikCalls"] += 1
        opts = {"seedJoints": list(seed)} if seed is not None else {}
        r = self.c.solve_ik({"position": list(pos), "yaw": yaw}, opts)
        if not r.get("ok"):
            return []
        sols = r["data"].get("allSolutions") or [{"joints": r["data"]["joints"]}]
        return [list(s["joints"]) for s in sols]

    def pose_free(self, q: Joints, margin: Optional[float] = None) -> bool:
        self.stats["poseChecks"] += 1
        m = self.margin if margin is None else margin
        r = self.c.check_collision(list(q), {"safetyMargin": m})
        return bool(r.get("ok")) and not r["data"]["colliding"]

    def seg_free(self, a: Joints, b: Joints, margin: Optional[float] = None) -> bool:
        m = self.margin if margin is None else margin
        key = (tuple(round(v, 9) for v in a), tuple(round(v, 9) for v in b), m)
        if key in self._seg_cache:
            return self._seg_cache[key]
        self.stats["segChecks"] += 1
        r = self.c.check_collision({"fromJoints": list(a), "toJoints": list(b)}, {"safetyMargin": m})
        ok = bool(r.get("ok")) and not r["data"]["colliding"]
        self._seg_cache[key] = ok
        self._seg_cache[(key[1], key[0], m)] = ok
        return ok

    def reset_cache(self) -> None:
        """Collision results change once the gripper holds the box (box is swept too)."""
        self._seg_cache.clear()

    def best_free_ik(self, pos, yaw, seed: Joints, margin: Optional[float] = None) -> Optional[Joints]:
        sols = self.ik_all(pos, yaw, seed)
        sols.sort(key=lambda q: move_time(seed, q))
        for q in sols:
            if self.pose_free(q, margin):
                return q
        return None

    # ---------------------------------------------------------------- sampling
    def _via_nodes(self, start: Joints, goal: Joints, yaw: float, margin: float) -> List[Joints]:
        ws = self.ws
        radii = [0.32, 0.44, 0.56, 0.68]
        heights = [0.22, 0.32, 0.45, 0.60, 0.75, 0.92]
        n_ang = 24
        nodes: List[Joints] = []
        for z in heights:
            for r in radii:
                for k in range(n_ang):
                    th = -math.pi + (2 * math.pi) * k / n_ang
                    x, y = r * math.cos(th), r * math.sin(th)
                    if not (ws["xMin"] + 0.05 <= x <= ws["xMax"] - 0.05):
                        continue
                    if not (ws["yMin"] + 0.05 <= y <= ws["yMax"] - 0.05):
                        continue
                    if z > ws["zMax"] - 0.05:
                        continue
                    # J1 tracks the base angle; seed with start config rotated to th
                    seed = list(start)
                    seed[0] = th
                    for q in self.ik_all([x, y, z], yaw, seed)[:1]:
                        if self.pose_free(q, margin):
                            nodes.append(q)
        return nodes

    # ----------------------------------------------------------------- planning
    def plan(self, start: Joints, goal: Joints, yaw: float, speed: float = 1.0,
             extra_nodes: Sequence[Joints] = ()) -> Optional[List[Joints]]:
        """Return a list of joint waypoints (excluding start, including goal) or None.
        `extra_nodes` (e.g. hover poses) are offered to the roadmap as optional vias."""
        for margin in (self.margin, 0.0):
            if self.seg_free(start, goal, margin):
                return [list(goal)]
            path = self._lazy_prm(start, goal, yaw, speed, margin, extra_nodes)
            if path:
                return path
        return None

    def _lazy_prm(self, start, goal, yaw, speed, margin, extra_nodes=()) -> Optional[List[Joints]]:
        extras = [list(q) for q in extra_nodes if self.pose_free(q, margin)]
        nodes = [list(start), list(goal)] + extras + self._via_nodes(start, goal, yaw, margin)
        n = len(nodes)
        cost = [[0.0] * n for _ in range(n)]
        for i in range(n):
            for j in range(i + 1, n):
                cost[i][j] = cost[j][i] = edge_cost(nodes[i], nodes[j], speed)
        # Sparse neighbourhood: k cheapest neighbours per node (symmetric);
        # start and goal connect to every node.
        k = 24
        nbrs = [set() for _ in range(n)]
        for i in range(n):
            order = sorted((j for j in range(n) if j != i), key=lambda j: (cost[i][j], j))
            for j in (order if i < 2 else order[:k]):
                nbrs[i].add(j)
                nbrs[j].add(i)
        nbrs = [sorted(s) for s in nbrs]
        blocked = set()
        verified = set()

        for _ in range(600):
            # Dijkstra 0 -> 1
            dist = [math.inf] * n
            prev = [-1] * n
            dist[0] = 0.0
            pq = [(0.0, 0)]
            done = [False] * n
            while pq:
                d, u = heapq.heappop(pq)
                if done[u]:
                    continue
                done[u] = True
                if u == 1:
                    break
                for v in nbrs[u]:
                    if done[v] or (min(u, v), max(u, v)) in blocked:
                        continue
                    nd = d + cost[u][v]
                    if nd < dist[v]:
                        dist[v] = nd
                        prev[v] = u
                        heapq.heappush(pq, (nd, v))
            if not math.isfinite(dist[1]):
                return None
            seq = [1]
            while seq[-1] != 0:
                seq.append(prev[seq[-1]])
            seq.reverse()
            ok = True
            for a, b in zip(seq, seq[1:]):
                e = (min(a, b), max(a, b))
                if e in verified:
                    continue
                if self.seg_free(nodes[a], nodes[b], margin):
                    verified.add(e)
                else:
                    blocked.add(e)
                    ok = False
                    break
            if ok:
                return [nodes[i] for i in seq[1:]]
        return None
