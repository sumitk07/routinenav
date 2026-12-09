"""A small simulated home: a grid map, a resident who follows a daily routine,
and helpers for walking between places.

One time step = 5 seconds, so one day = 17,280 steps.
One grid cell is about 0.5 m.
"""
from collections import deque
import numpy as np

STEP_S = 5
DAY = 24 * 3600 // STEP_S          # 17,280 steps
W, H = 24, 14

# Rooms are carved out of solid wall: (x0, y0, x1, y1), inclusive.
ROOMS = {
    "bed":      (1, 1, 7, 5),
    "bath":     (9, 1, 13, 5),
    "kitchen":  (15, 1, 22, 5),
    "corridor": (1, 7, 22, 8),
    "living":   (1, 10, 14, 12),
    "entrance": (16, 10, 22, 12),
}
DOORS = [(4, 6), (11, 6), (18, 6), (7, 9), (12, 9), (19, 9)]

# Places where the resident stays.
SPOTS = {
    "bed": (2, 2), "toilet": (12, 2), "stove": (20, 2), "table": (17, 4),
    "sofa": (4, 11), "desk": (10, 11), "door": (21, 11),
}
# Places the robot is sent to (one per room, away from the resident's spots).
SERVICE = {
    "bed": (6, 4), "bath": (10, 4), "kitchen": (16, 2), "living": (13, 10),
    "entrance": (17, 12), "corridor": (2, 8),
}
DOCK = (14, 12)


def make_grid():
    free = np.zeros((H, W), dtype=bool)
    for x0, y0, x1, y1 in ROOMS.values():
        free[y0:y1 + 1, x0:x1 + 1] = True
    for x, y in DOORS:
        free[y, x] = True
    return free


FREE = make_grid()
NEIGH = [(1, 0), (-1, 0), (0, 1), (0, -1)]


def neighbours(c):
    x, y = c
    for dx, dy in NEIGH:
        nx, ny = x + dx, y + dy
        if 0 <= nx < W and 0 <= ny < H and FREE[ny, nx]:
            yield (nx, ny)


_path_cache = {}


def bfs_path(a, b):
    """Shortest walking path from a to b (list of cells, a excluded, b included)."""
    key = (a, b)
    if key in _path_cache:
        return _path_cache[key]
    prev = {a: None}
    q = deque([a])
    while q:
        c = q.popleft()
        if c == b:
            break
        for n in neighbours(c):
            if n not in prev:
                prev[n] = c
                q.append(n)
    path = []
    c = b
    while c != a:
        path.append(c)
        c = prev[c]
    path.reverse()
    _path_cache[key] = path
    return path


def minutes(m):
    return int(round(m * 60 / STEP_S))


class Resident:
    """A person with a personal daily routine. `shift` moves the whole day
    (minutes); `profile` changes a few habits. Each call to day() returns one
    day of positions (None = out of the home)."""

    def __init__(self, seed, shift=0.0, profile="normal"):
        self.base = np.random.default_rng(seed)
        # Personal habits, fixed for this resident.
        self.wake = 390 + self.base.normal(0, 25) + shift       # ~6:30
        self.lunch = 720 + self.base.normal(0, 20) + shift
        self.out = 1020 + self.base.normal(0, 40) + shift       # goes out ~17:00
        self.dinner = 1140 + self.base.normal(0, 20) + shift
        self.sleep = 1320 + self.base.normal(0, 25) + shift     # ~22:00
        self.desk_share = self.base.uniform(0.3, 0.7)
        self.profile = profile

    def day(self, rng):
        n = lambda mu, sd: max(1.0, rng.normal(mu, sd))
        plan = []                                       # (spot, start_minute)
        wake = self.wake + rng.normal(0, 15)
        plan.append(("bed", 0))
        if rng.random() < 0.5:                          # night toilet visit
            t = rng.uniform(60, 300)
            plan += [("toilet", t), ("bed", t + n(5, 2))]
        plan.append(("toilet", wake))
        plan.append(("stove", wake + n(10, 3)))
        plan.append(("table", wake + n(35, 8)))
        t = wake + n(55, 8)
        lunch = self.lunch + rng.normal(0, 15)
        t = self._living_block(plan, t, lunch, rng)
        plan.append(("stove", lunch))
        plan.append(("table", lunch + n(20, 5)))
        out = self.out + rng.normal(0, 30)
        t = self._living_block(plan, lunch + n(45, 8), out, rng)
        plan.append(("door", out))
        plan.append(("away", out + 3))
        back = out + n(60, 20)
        plan.append(("door", back))
        dinner = max(back + 10, self.dinner + rng.normal(0, 15))
        if self.profile == "changed":
            # Changed routine: eats later, spends the evening at the desk,
            # and visits the toilet much more often (see the plan's motivation).
            dinner += 60
        t = self._living_block(plan, back + 4, dinner, rng)
        plan.append(("stove", dinner))
        plan.append(("table", dinner + n(25, 6)))
        sleep = self.sleep + rng.normal(0, 20)
        t = self._living_block(plan, dinner + n(50, 8), sleep, rng)
        plan.append(("toilet", sleep))
        plan.append(("bed", sleep + n(8, 3)))
        return self._render(plan, rng)

    def _living_block(self, plan, t0, t1, rng):
        """Living-room time between t0 and t1, with sofa/desk changes and
        short toilet trips."""
        t = t0
        rate = 1 / 90 if self.profile == "normal" else 1 / 35
        while t < t1 - 5:
            spot = "desk" if rng.random() < (self.desk_share if self.profile == "normal" else 0.8) else "sofa"
            plan.append((spot, t))
            stay = rng.exponential(45)
            t = min(t1, t + stay)
            if t < t1 - 10 and rng.random() < rate * stay:
                plan.append(("toilet", t))
                t += max(2.0, rng.normal(5, 2))
        return t

    def _render(self, plan, rng):
        plan.sort(key=lambda p: p[1])
        pos = [None] * DAY
        cur = SPOTS["bed"]
        here = cur
        for i, (spot, start) in enumerate(plan):
            s = max(0, minutes(start))
            e = DAY if i + 1 == len(plan) else max(s, minutes(plan[i + 1][1]))
            if s >= DAY:
                break
            e = min(e, DAY)
            if spot == "away":
                for k in range(s, e):
                    pos[k] = None
                continue
            target = SPOTS[spot]
            k = s
            for c in bfs_path(here, target) if here != target else []:
                if k >= e:
                    break
                pos[k] = c
                here = c
                k += 1
            # Stay near the spot, with small moves now and then.
            while k < e:
                if rng.random() < 0.02:
                    opts = [c for c in neighbours(target)] + [target]
                    here = opts[rng.integers(len(opts))]
                elif here != target and rng.random() < 0.3:
                    here = target
                pos[k] = here
                k += 1
        return pos
