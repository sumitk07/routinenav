"""Occupancy models learned from past days, and a time-aware A* planner for the robot."""
import heapq
import numpy as np
from home import W, H, DAY, FREE, neighbours

SLOT = 120                     # 10-minute slots (120 steps of 5 s)
NSLOT = DAY // SLOT            # 144


def near_mask(pos_day):
    """occ[t] as a set-free array: for each step, the resident's cell (or -1)."""
    xs = np.full(DAY, -1, dtype=np.int16)
    ys = np.full(DAY, -1, dtype=np.int16)
    for t, c in enumerate(pos_day):
        if c is not None:
            xs[t], ys[t] = c
    return xs, ys


def learn_occupancy(days):
    """P(resident within one cell of (x, y) during a 10-minute slot) -> array [slot, y, x]."""
    occ = np.zeros((NSLOT, H, W))
    for d in days:
        xs, ys = near_mask(d)
        for t in range(DAY):
            if xs[t] < 0:
                continue
            x, y = xs[t], ys[t]
            occ[t // SLOT, max(0, y - 1):y + 2, max(0, x - 1):x + 2] += 1
    occ /= (len(days) * SLOT)
    # Smooth over neighbouring slots: the same habit shifts a little day to day.
    sm = occ.copy()
    sm[1:] += occ[:-1]
    sm[:-1] += occ[1:]
    sm[1:-1] /= 3
    sm[0] /= 2
    sm[-1] /= 2
    return np.minimum(sm, 1.0)


def static_occupancy(occ):
    """Same map, averaged over the whole day (no time of day)."""
    m = occ.mean(axis=0)
    return np.repeat(m[None], NSLOT, axis=0)


def plan(start, goal, t0, cost_fn, lam):
    """A* over cells; moving into cell c at step t costs 1 + lam * cost_fn(c, t).
    The arrival step is the number of moves so far (robot: one cell per step)."""
    def h(c):
        return abs(c[0] - goal[0]) + abs(c[1] - goal[1])
    best = {start: 0.0}
    prev = {start: None}
    steps = {start: 0}
    pq = [(h(start), 0.0, start)]
    while pq:
        f, g, c = heapq.heappop(pq)
        if c == goal:
            break
        if g > best.get(c, 1e18):
            continue
        for n in neighbours(c):
            k = steps[c] + 1
            ng = g + 1.0 + (lam * cost_fn(n, t0 + k) if lam > 0 else 0.0)
            if ng < best.get(n, 1e18):
                best[n] = ng
                prev[n] = c
                steps[n] = k
                heapq.heappush(pq, (ng + h(n), ng, n))
    path = []
    c = goal
    while c != start:
        path.append(c)
        c = prev[c]
    path.reverse()
    return path


def model_cost(occ):
    def f(c, t):
        return occ[min(NSLOT - 1, (t % DAY) // SLOT), c[1], c[0]]
    return f


def oracle_cost(pos_day):
    """Knows exactly where the resident will be (upper reference)."""
    def f(c, t):
        r = pos_day[t % DAY]
        if r is None:
            return 0.0
        return 1.0 if max(abs(r[0] - c[0]), abs(r[1] - c[1])) <= 1 else 0.0
    return f


def run_trip(path, t0, pos_day):
    """Robot moves one cell per step. Returns (encounter steps, met?)."""
    hits = 0
    for k, c in enumerate(path, start=1):
        r = pos_day[(t0 + k) % DAY]
        if r is not None and max(abs(r[0] - c[0]), abs(r[1] - c[1])) <= 1:
            hits += 1
    return hits, hits > 0


def expected_meet(path, t0, cost_fn):
    return sum(cost_fn(c, t0 + k) for k, c in enumerate(path, start=1))


def plan_with_timing(start, goal, t0, cost_fn, lam, wait_max_min, mu):
    """Choose a start delay (0..wait_max_min minutes, 1-minute steps) and a route.
    Score = expected meetings along the route + mu * delay (minutes)."""
    best = None
    for d in range(0, wait_max_min + 1):
        ts = t0 + d * 12
        p = plan(start, goal, ts, cost_fn, lam)
        sc = expected_meet(p, ts, cost_fn) + mu * d
        if best is None or sc < best[0]:
            best = (sc, d, p)
    return best[1], best[2]


# ---- "Now-aware" predictor: current room (from motion sensors) + learned transitions ----
from home import ROOMS, DOORS

ROOM_NAMES = list(ROOMS) + ["away"]
_ROOM_OF = {}
for _i, (_n, (_x0, _y0, _x1, _y1)) in enumerate(ROOMS.items()):
    for _x in range(_x0, _x1 + 1):
        for _y in range(_y0, _y1 + 1):
            _ROOM_OF[(_x, _y)] = _i
for _d in DOORS:
    _ROOM_OF[_d] = ROOM_NAMES.index("corridor")
AWAY = len(ROOM_NAMES) - 1
BUCKETS = [6, 12, 24, 60, 120]          # dt upper edges in steps (30 s .. 10 min)


def room_of(c):
    return AWAY if c is None else _ROOM_OF[c]


def window_of(t):
    h = (t % DAY) * 5 / 3600
    return 0 if h < 6 else 1 if h < 12 else 2 if h < 18 else 3


def bucket_of(dt):
    for i, e in enumerate(BUCKETS):
        if dt <= e:
            return i
    return None


def learn_transitions(days, stride=6):
    """P(resident near (x, y) at t+dt | room at t, part of day, dt bucket)."""
    R, NB = len(ROOM_NAMES), len(BUCKETS)
    acc = np.zeros((R, 4, NB, H, W))
    cnt = np.zeros((R, 4, NB))
    for d in days:
        xs, ys = near_mask(d)
        rooms = np.array([room_of(c) for c in d])
        for t in range(0, DAY - BUCKETS[-1], stride):
            r, w = rooms[t], window_of(t)
            lo = 1
            for b, hi in enumerate(BUCKETS):
                for dt in range(lo, hi + 1, 2):
                    x, y = xs[t + dt], ys[t + dt]
                    cnt[r, w, b] += 1
                    if x >= 0:
                        acc[r, w, b, max(0, y - 1):y + 2, max(0, x - 1):x + 2] += 1
                lo = hi + 1
    with np.errstate(invalid="ignore", divide="ignore"):
        p = acc / cnt[..., None, None]
    return np.nan_to_num(p)


def now_cost(trans, routine_occ, t0, room0):
    """Cost map for a trip starting at t0, knowing only the resident's current room."""
    w = window_of(t0)
    def f(c, t):
        b = bucket_of(t - t0)
        if b is None:
            return routine_occ[min(NSLOT - 1, (t % DAY) // SLOT), c[1], c[0]]
        return trans[room0, w, b, c[1], c[0]]
    return f


def wait_policy(start, goal, t0, day, make_cost, lam, wait_max_min, theta):
    """Online rule: each minute, look at the sensors and plan; go when the expected
    number of meetings is below theta (or when the waiting limit is reached)."""
    for m in range(wait_max_min + 1):
        ts = t0 + m * 12
        cf = make_cost(ts, day)
        p = plan(start, goal, ts, cf, lam)
        if expected_meet(p, ts, cf) < theta or m == wait_max_min:
            return m, p
