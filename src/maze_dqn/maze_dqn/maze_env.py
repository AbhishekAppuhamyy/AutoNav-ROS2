#!/usr/bin/env python3
"""
2D Kinematic Simulation Environment matching the exact 18 walls of the Figure 1 Maze.
Provides identical state representation (36 pooled LiDAR sectors + normalized target distance
+ target relative bearing + previous action = 39-D state) for both offline Double-DQN training
and online Gazebo Harmonic ROS 2 deployment.
"""

from collections import deque
import math
import numpy as np

NUM_BEAMS = 36
MAX_LIDAR_RANGE = 3.5
STATE_LIDAR_CLIP = 1.5
MAX_GOAL_DIST = 4.24
CELL = 0.5
CELL_CENTRES = [-1.25, -0.75, -0.25, 0.25, 0.75, 1.25]
WAYPOINT_REACHED = 0.22

ACTIONS = [
    (0.18,  0.0),   # 0: Forward straight
    (0.0,   1.0),   # 1: Rotate in-place Left
    (0.0,  -1.0),   # 2: Rotate in-place Right
    (0.14,  0.35),  # 3: Arc Soft Left
    (0.14, -0.35),  # 4: Arc Soft Right
]


def downsample_scan(ranges, angle_min, angle_increment):
    """Min-pools a 360-ray LaserScan into 36 sectors of 10 degrees each."""
    ranges = np.asarray(ranges, dtype=np.float32)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    sector_width = 2.0 * np.pi / NUM_BEAMS
    sectors = np.round(angles / sector_width).astype(int) % NUM_BEAMS
    out = np.full(NUM_BEAMS, MAX_LIDAR_RANGE, dtype=np.float32)
    np.minimum.at(out, sectors, ranges)
    return np.clip(out, 0.05, MAX_LIDAR_RANGE)


def make_state(lidar, dist, angle_diff, last_action):
    """Constructs the 39-D state vector: 36 LiDAR sectors + dist + bearing + last_action."""
    state = np.zeros(NUM_BEAMS + 3, dtype=np.float32)
    state[:NUM_BEAMS] = np.clip(lidar, 0.0, STATE_LIDAR_CLIP) / STATE_LIDAR_CLIP
    state[NUM_BEAMS] = min(dist / MAX_GOAL_DIST, 1.0)
    state[NUM_BEAMS + 1] = angle_diff / np.pi
    state[NUM_BEAMS + 2] = last_action / float(len(ACTIONS) - 1)
    return state


class MazeEnvironment:
    """
    2D Kinematic Maze Environment matching Figure 1 (6x6 cells, 0.5 m cell width, 0.04 m walls).
    Supports both:
      - subgoal_mode=False: pure reactive end-to-end DQN towards final goal
      - subgoal_mode=True:  hierarchical DQN steering along BFS shortest-path cell centers
    """

    def __init__(self, subgoal_mode=False, collision_penalty=-20.0, goal_reward=30.0):
        wt = 0.04
        h_merged = [
            ((0.00,  1.50), (3.04, wt)),
            ((0.25,  0.50), (1.50, wt)),
            ((1.00,  0.00), (1.00, wt)),
            ((-0.25, -0.50), (1.50, wt)),
            ((-1.25, -1.00), (0.50, wt)),
            ((0.25, -1.00), (1.50, wt)),
            ((0.00, -1.50), (3.04, wt)),
        ]
        v_merged = [
            ((-1.50,  0.00), (wt, 3.04)),
            ((-1.00,  0.25), (wt, 1.50)),
            ((-0.50,  1.25), (wt, 0.50)),
            ((-0.50,  0.25), (wt, 0.50)),
            ((0.00,   0.75), (wt, 0.50)),
            ((0.00,  -0.25), (wt, 0.50)),
            ((0.50,   1.25), (wt, 0.50)),
            ((0.50,   0.25), (wt, 0.50)),
            ((1.00,   0.75), (wt, 0.50)),
            ((1.00,  -0.50), (wt, 1.00)),
            ((1.50,   0.00), (wt, 3.04)),
        ]
        self.walls = []
        for (x, y), (sx, sy) in h_merged + v_merged:
            self.walls.append((x - sx / 2.0, x + sx / 2.0, y - sy / 2.0, y + sy / 2.0))
        self._w = np.array(self.walls, dtype=np.float64)

        self.actions = ACTIONS
        self.action_dim = len(self.actions)
        self.num_beams = NUM_BEAMS
        self.max_lidar_range = MAX_LIDAR_RANGE
        self.robot_radius = 0.09
        self.collision_dist = 0.11
        self.goal_reach_dist = 0.14
        self.dt = 0.10
        self.subgoal_mode = subgoal_mode
        self.collision_penalty = collision_penalty
        self.goal_reward = goal_reward

        self._build_grid()
        self.reset()

    def _segment_blocked(self, p, q):
        for x1, x2, y1, y2 in self.walls:
            tmin, tmax = 0.0, 1.0
            ok = True
            for a, b, lo, hi in ((p[0], q[0], x1, x2), (p[1], q[1], y1, y2)):
                d = b - a
                if abs(d) < 1e-9:
                    if a < lo or a > hi:
                        ok = False
                        break
                else:
                    t1, t2 = (lo - a) / d, (hi - a) / d
                    tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
            if ok and tmin <= tmax:
                return True
        return False

    def _build_grid(self):
        self.cells = [(c, r) for r in range(6) for c in range(6)]
        self.adj = {cell: [] for cell in self.cells}
        for (c, r) in self.cells:
            for dc, dr in ((1, 0), (0, 1)):
                nc, nr = c + dc, r + dr
                if nc > 5 or nr > 5:
                    continue
                if not self._segment_blocked(self.cell_centre((c, r)), self.cell_centre((nc, nr))):
                    self.adj[(c, r)].append((nc, nr))
                    self.adj[(nc, nr)].append((c, r))
        self.bfs = {}
        for g in self.cells:
            d = {g: 0}
            q = deque([g])
            while q:
                u = q.popleft()
                for v in self.adj[u]:
                    if v not in d:
                        d[v] = d[u] + 1
                        q.append(v)
            self.bfs[g] = d

    @staticmethod
    def cell_centre(cell):
        return (CELL_CENTRES[cell[0]], CELL_CENTRES[cell[1]])

    @staticmethod
    def cell_of(x, y):
        c = int(min(5, max(0, math.floor((x + 1.5) / CELL))))
        r = int(min(5, max(0, math.floor((y + 1.5) / CELL))))
        return (c, r)

    def next_cell(self, cell, goal_cell):
        if cell == goal_cell:
            return cell
        dist = self.bfs[goal_cell]
        return min(self.adj[cell], key=lambda n: dist.get(n, 1e9))

    def shortest_cell_path(self, start_xy, goal_xy):
        cell = self.cell_of(*start_xy)
        gcell = self.cell_of(*goal_xy)
        pts = [start_xy]
        visited = {cell}
        while cell != gcell:
            nxt = self.next_cell(cell, gcell)
            if nxt in visited:
                break
            visited.add(nxt)
            cell = nxt
            if cell != gcell:
                pts.append(self.cell_centre(cell))
        pts.append(goal_xy)
        return pts

    def geodesic(self, x, y, gx, gy):
        cell, gcell = self.cell_of(x, y), self.cell_of(gx, gy)
        if cell == gcell:
            return math.hypot(gx - x, gy - y)
        nxt = self.next_cell(cell, gcell)
        nx, ny = self.cell_centre(nxt)
        gcx, gcy = self.cell_centre(gcell)
        return (
            math.hypot(nx - x, ny - y)
            + self.bfs[gcell][nxt] * CELL
            + math.hypot(gx - gcx, gy - gcy)
        )

    def set_goal(self, gx, gy):
        self.goal_x, self.goal_y = gx, gy
        self.waypoint = None

    def target(self):
        if not self.subgoal_mode:
            return self.goal_x, self.goal_y
        gcell = self.cell_of(self.goal_x, self.goal_y)
        cur = self.cell_of(self.x, self.y)
        wp = self.waypoint
        if wp is None or (wp != cur and wp not in self.adj[cur]):
            wp = self.next_cell(cur, gcell)
        while wp != gcell:
            wx, wy = self.cell_centre(wp)
            if math.hypot(wx - self.x, wy - self.y) >= WAYPOINT_REACHED:
                break
            wp = self.next_cell(wp, gcell)
        self.waypoint = wp
        if wp == gcell:
            return self.goal_x, self.goal_y
        return self.cell_centre(wp)

    def reset(self, start_pos=(-0.75, -1.25), goal_pos=(0.75, 0.75), start_yaw=0.0, max_steps=None):
        self.x, self.y = start_pos
        self.yaw = start_yaw
        self.set_goal(*goal_pos)
        self.step_count = 0
        self.prev_geo = self.geodesic(self.x, self.y, self.goal_x, self.goal_y)
        if max_steps is None:
            max_steps = max(150, int(2.5 * self.prev_geo / (ACTIONS[0][0] * self.dt)))
        self.max_steps = max_steps
        self.last_action = 0
        return self._get_state()

    def _get_lidar(self):
        rel = np.linspace(0.0, 2.0 * np.pi, 360, endpoint=False)
        angles = self.yaw + rel
        ca = np.cos(angles)[:, None]
        sa = np.sin(angles)[:, None]
        x1, x2, y1, y2 = self._w[:, 0], self._w[:, 1], self._w[:, 2], self._w[:, 3]

        with np.errstate(divide="ignore", invalid="ignore"):
            inv_x = np.where(np.abs(ca) > 1e-9, 1.0 / ca, np.inf)
            inv_y = np.where(np.abs(sa) > 1e-9, 1.0 / sa, np.inf)
            tx1, tx2 = (x1 - self.x) * inv_x, (x2 - self.x) * inv_x
            ty1, ty2 = (y1 - self.y) * inv_y, (y2 - self.y) * inv_y
            in_x = (self.x >= x1) & (self.x <= x2)
            in_y = (self.y >= y1) & (self.y <= y2)
            tx_lo = np.where(np.isfinite(inv_x), np.minimum(tx1, tx2), np.where(in_x, -np.inf, np.inf))
            tx_hi = np.where(np.isfinite(inv_x), np.maximum(tx1, tx2), np.where(in_x, np.inf, -np.inf))
            ty_lo = np.where(np.isfinite(inv_y), np.minimum(ty1, ty2), np.where(in_y, -np.inf, np.inf))
            ty_hi = np.where(np.isfinite(inv_y), np.maximum(ty1, ty2), np.where(in_y, np.inf, -np.inf))
        tmin = np.maximum(tx_lo, ty_lo)
        tmax = np.minimum(tx_hi, ty_hi)
        hit = (tmax >= tmin) & (tmax > 0)
        t = np.where(tmin > 0, tmin, tmax)
        t = np.where(hit & (t > 0), t, self.max_lidar_range)
        ranges = np.clip(np.min(t, axis=1), 0.05, self.max_lidar_range)
        return downsample_scan(ranges, 0.0, 2.0 * np.pi / 360)

    def _wall_clearance(self):
        dx = np.maximum(np.maximum(self._w[:, 0] - self.x, 0.0), self.x - self._w[:, 1])
        dy = np.maximum(np.maximum(self._w[:, 2] - self.y, 0.0), self.y - self._w[:, 3])
        return float(np.min(np.hypot(dx, dy)))

    def _get_state(self):
        self.lidar = self._get_lidar()
        tx, ty = self.target()
        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)
        angle_to_goal = math.atan2(dy, dx)
        angle_diff = (angle_to_goal - self.yaw + np.pi) % (2.0 * np.pi) - np.pi
        return make_state(self.lidar, dist, angle_diff, self.last_action)

    def step(self, action_idx):
        self.step_count += 1
        self.last_action = action_idx
        v, w = self.actions[action_idx]

        self.x += v * math.cos(self.yaw) * self.dt
        self.y += v * math.sin(self.yaw) * self.dt
        self.yaw = (self.yaw + w * self.dt + np.pi) % (2.0 * np.pi) - np.pi

        state = self._get_state()
        min_scan = self._wall_clearance()

        dist = math.hypot(self.goal_x - self.x, self.goal_y - self.y)
        geo = self.geodesic(self.x, self.y, self.goal_x, self.goal_y)

        reward = 0.0
        done = False
        success = False
        collision = False

        if min_scan < self.collision_dist or abs(self.x) > 1.48 or abs(self.y) > 1.48:
            reward = self.collision_penalty
            done = True
            collision = True
        elif dist < self.goal_reach_dist:
            reward = self.goal_reward
            done = True
            success = True
        elif self.step_count >= self.max_steps:
            reward = -5.0
            done = True
        else:
            reward = (self.prev_geo - geo) * 10.0 - 0.05
            if min_scan < 0.18:
                reward -= 0.20

        self.prev_geo = geo
        info = {"success": success, "collision": collision, "dist": dist, "steps": self.step_count}
        return state, reward, done, info
