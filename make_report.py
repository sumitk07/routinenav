import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
s = json.load(open("results/raw_results.json"))
m = s["summary"]["main"]
names = [("shortest", "Shortest path"), ("static_route", "Avoid usual places"),
         ("routine_route", "Avoid by time of day"), ("now_route", "Current room + transitions"),
         ("now_wait", "Current room + wait (≤10 min)"), ("oracle_route", "Oracle route"),
         ("oracle_wait", "Oracle + wait")]
rows = ["| Planner | Trips that pass near the person | Extra distance | Mean wait |", "|---|---|---|---|"]
for k, lab in names:
    v = m[k]
    rows.append(f"| {lab} | {v['met_pct'][0]:.1f}% ± {v['met_pct'][1]:.1f} | {v['extra_len_pct'][0]:.1f}% | {v['wait_min'][0]:.2f} min |")
c = s["summary"]["change"]
rows2 = ["| After a routine change | Trips near the person | Mean wait |", "|---|---|---|"]
for k, lab in [("shortest", "Shortest path"), ("stale_now_wait", "Old model (not updated)"),
               ("updated7_now_wait", "Model updated with 7 new days"), ("oracle_wait", "Oracle + wait")]:
    rows2.append(f"| {lab} | {c[k]['met_pct'][0]:.1f}% ± {c[k]['met_pct'][1]:.1f} | {c[k]['wait_min'][0]:.2f} min |")
st = s["settings"]
txt = f"""# Results

{st['residents']} simulated residents, {st['train_days']} training days and {st['test_days']} test days each, {st['tasks_per_day']} robot trips per test day
({st['residents'] * st['test_days'] * st['tasks_per_day']} trips per planner). "Near the person" = the robot is within one grid cell (~0.5 m) of the
resident at the same moment, at least once during the trip. Mean ± standard deviation over residents. Route weight = {st['lam']}, waiting limit = {st['wait_max_min']} min,
wait threshold = {st['main_theta']} expected meetings.

""" + "\n".join(rows) + "\n\n" + "\n".join(rows2) + "\n\nRun time: " + str(s["runtime_s"]) + " s.\n"
open("results/results.md", "w").write(txt)
print(txt)

fig, ax = plt.subplots(figsize=(8, 3.6))
labs = [l for _, l in names]
vals = [m[k]["met_pct"][0] for k, _ in names]
errs = [m[k]["met_pct"][1] for k, _ in names]
cols = ["#888888", "#4C72B0", "#4C72B0", "#4C72B0", "#4C72B0", "#C0C0C0", "#C0C0C0"]
ax.barh(labs[::-1], vals[::-1], xerr=errs[::-1], color=cols[::-1], capsize=3)
ax.set_xlabel("% of robot trips that pass within ~0.5 m of the person")
ax.set_title("Avoiding the resident: what each planner knows")
for sp in ("top", "right"):
    ax.spines[sp].set_visible(False)
plt.tight_layout()
plt.savefig("results/meetings_by_planner.png", dpi=150)
