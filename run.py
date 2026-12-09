"""Experiment: does knowing a resident's daily routine help a home robot avoid
getting in the person's way - by choosing WHERE to go (route) or WHEN to go
(a short wait before leaving)?

Planners (all A* on the same map; the robot moves one cell per 5 s step):
  shortest          plain shortest path, leaves at once
  static route      avoids places the person uses often (no time of day)
  routine route     avoids places the person is likely to be at that time
  routine + timing  may also wait up to 10 minutes before leaving
  oracle route / oracle + timing   know exactly where the person will be

A routine change is also tested: a model trained on the old routine (stale)
vs. one updated with 7 days of the new routine.
"""
import json, os, sys, time
import numpy as np
from home import Resident, SERVICE, minutes
from planner import (learn_occupancy, static_occupancy, plan, model_cost, oracle_cost,
                     run_trip, learn_transitions, now_cost, room_of, wait_policy)

N_RES = int(sys.argv[1]) if len(sys.argv) > 1 else 5
TRAIN, TEST, TASKS = 40, 20, 40
LAM = 20                 # route penalty weight
WAIT_MAX = 10            # minutes the robot may wait before leaving
THETAS = [0.3, 0.2, 0.1, 0.05, 0.02]  # go when expected meetings < theta (sweep)
MAIN_THETA = 0.1
PTS = list(SERVICE.values())


def tasks_for(rng):
    out = []
    for _ in range(TASKS):
        t0 = int(rng.uniform(minutes(7 * 60), minutes(22 * 60)))
        a, b = rng.choice(len(PTS), 2, replace=False)
        out.append((t0, PTS[a], PTS[b]))
    return out


def evaluate(make_cost, test_days, task_lists, lam=0, wait=False, theta=MAIN_THETA):
    """make_cost(t_start, day) -> cost function used for a trip that starts at t_start.
    Models only see what a real robot could see at t_start (except the oracle)."""
    met = trips = length = base_len = 0
    waited = 0.0
    for day, tasks in zip(test_days, task_lists):
        for t0, a, b in tasks:
            if wait:
                d, p = wait_policy(a, b, t0, day, make_cost, lam, WAIT_MAX, theta)
            else:
                d, p = 0, plan(a, b, t0, make_cost(t0, day), lam)
            _, m = run_trip(p, t0 + d * 12, day)
            met += m
            trips += 1
            length += len(p)
            base_len += len(plan(a, b, t0, None, 0))
            waited += d
    return {"met_pct": 100 * met / trips,
            "extra_len_pct": 100 * (length / base_len - 1),
            "wait_min": waited / trips}


def main():
    t_start = time.time()
    res = {"settings": {"residents": N_RES, "train_days": TRAIN, "test_days": TEST,
                        "tasks_per_day": TASKS, "lam": LAM, "wait_max_min": WAIT_MAX,
                        "thetas": THETAS, "main_theta": MAIN_THETA}, "runs": []}
    for r in range(N_RES):
        person = Resident(seed=100 + r)
        rng = np.random.default_rng(1000 + r)
        train = [person.day(rng) for _ in range(TRAIN)]
        test = [person.day(rng) for _ in range(TEST)]
        tasks = [tasks_for(rng) for _ in range(TEST)]
        occ = learn_occupancy(train)
        stat = static_occupancy(occ)
        trans = learn_transitions(train)
        M = lambda o: (lambda t, d: model_cost(o))
        N = lambda tr, o: (lambda t, d: now_cost(tr, o, t, room_of(d[t % len(d)])))
        O = lambda t, d: oracle_cost(d)
        run = {"resident": r, "main": {
            "shortest": evaluate(M(occ), test, tasks),
            "static_route": evaluate(M(stat), test, tasks, lam=LAM),
            "routine_route": evaluate(M(occ), test, tasks, lam=LAM),
            "now_route": evaluate(N(trans, occ), test, tasks, lam=LAM),
            "now_wait": evaluate(N(trans, occ), test, tasks, lam=LAM, wait=True),
            "oracle_route": evaluate(O, test, tasks, lam=LAM),
            "oracle_wait": evaluate(O, test, tasks, lam=LAM, wait=True, theta=0.5),
        }}
        run["theta_sweep"] = {th: evaluate(N(trans, occ), test, tasks, lam=LAM, wait=True, theta=th) for th in THETAS}

        changed = Resident(seed=100 + r, profile="changed")
        new_recent = [changed.day(rng) for _ in range(7)]
        new_test = [changed.day(rng) for _ in range(TEST)]
        new_tasks = [tasks_for(rng) for _ in range(TEST)]
        occ_new = learn_occupancy(new_recent)
        trans_new = learn_transitions(new_recent)
        run["change"] = {
            "shortest": evaluate(M(occ), new_test, new_tasks),
            "stale_now_wait": evaluate(N(trans, occ), new_test, new_tasks, lam=LAM, wait=True),
            "updated7_now_wait": evaluate(N(trans_new, occ_new), new_test, new_tasks, lam=LAM, wait=True),
            "oracle_wait": evaluate(O, new_test, new_tasks, lam=LAM, wait=True, theta=0.5),
        }
        res["runs"].append(run)
        print(f"resident {r} done ({time.time() - t_start:.0f}s)", flush=True)

    def agg(get):
        v = np.array([get(u) for u in res["runs"]])
        return [round(float(v.mean()), 2), round(float(v.std()), 2)]
    keys = ("met_pct", "extra_len_pct", "wait_min")
    summ = {"main": {n: {k: agg(lambda u: u["main"][n][k]) for k in keys} for n in res["runs"][0]["main"]},
            "theta_sweep": {str(th): {k: agg(lambda u: u["theta_sweep"][th][k]) for k in keys} for th in THETAS},
            "change": {n: {k: agg(lambda u: u["change"][n][k]) for k in keys} for n in res["runs"][0]["change"]}}
    res["summary"] = summ
    res["runtime_s"] = round(time.time() - t_start)
    json.dump(res, open("results/raw_results.json", "w"), indent=1, default=str)
    for part in ("main", "theta_sweep", "change"):
        print(f"== {part}")
        for n, v in summ[part].items():
            print(f"  {n:16s} met {v['met_pct'][0]:5.1f}% (sd {v['met_pct'][1]:.1f})  "
                  f"extra length {v['extra_len_pct'][0]:4.1f}%  wait {v['wait_min'][0]:.2f} min")


if __name__ == "__main__":
    os.makedirs("results", exist_ok=True)
    main()
