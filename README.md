# routinenav – can a home robot use a person's daily routine to stay out of the way?

A small simulation study. A mobile robot does errands in a home (40 trips a day) while an older person
follows their usual daily routine. The question: **what does the robot need to know about the person
to avoid passing close to them, and what does it cost?**

## Setup

- **Home:** a 24 × 14 grid (one cell ≈ 0.5 m) with a bedroom, bathroom, kitchen, corridor, living room
  and entrance, connected by single-cell doorways.
- **Resident:** follows a personal daily routine – waking, toilet, breakfast, desk and sofa time,
  lunch, going out, dinner, bed – with day-to-day variation and random toilet trips. Time step = 5 s.
- **Robot:** moves one cell per step between six service points; 40 trips per day at random times
  between 7:00 and 22:00. All planners use A*.
- **What each planner knows:**

  | Planner | Knowledge |
  |---|---|
  | Shortest path | nothing about the person |
  | Avoid usual places | where the person usually is, from 40 past days (no time of day) |
  | Avoid by time of day | where the person usually is at this time of day (10-minute slots) |
  | Current room + transitions | which room the person is in now (as a motion sensor would show) and where people usually go next from that room (learned room-transition model) |
  | … + wait | may also wait, minute by minute (≤10 min), until the expected number of meetings is low |
  | Oracle | the person's exact future positions (upper reference, not achievable) |

- **Metric:** % of trips where the robot comes within one cell of the person at the same moment;
  extra distance vs. the shortest path; average waiting time.

## Results (5 residents × 20 test days × 40 trips = 4,000 trips per planner)

![Meetings by planner](results/meetings_by_planner.png)

| Planner | Trips near the person | Extra distance | Mean wait |
|---|---|---|---|
| Shortest path | 8.9% ± 1.2 | 0.0% | – |
| Avoid usual places | 3.9% ± 1.1 | 0.0% | – |
| Avoid by time of day | 4.5% ± 1.0 | 0.7% | – |
| Current room + transitions | 4.7% ± 1.6 | 0.3% | – |
| Current room + wait | 3.9% ± 1.1 | 0.2% | 0.5 min |
| Oracle route | 3.1% ± 1.0 | 0.4% | – |
| Oracle + wait | 1.2% ± 0.4 | 0.4% | 0.2 min |

Full numbers, including a routine-change test, are in `results/results.md` and `results/raw_results.json`.

## What I learned

1. **Simply avoiding the person's usual places more than halves the meetings (8.9% → 3.9%) at almost no
   extra distance.** In a home, detours of one cell are nearly free.
2. **Time-of-day maps and room-level sensing did not beat that simple map.** Knowing that the person is
   "in the living room" is too coarse to know which half of the corridor they will walk through next.
3. **The gap to the oracle (3.9% → 1.2%) comes from short-term prediction:** knowing where the person
   will be in the next minute, and waiting a few seconds, would remove most remaining meetings. That needs
   finer information – for example the robot's own sensors – and is the open question I want to study.
4. After a routine change (more toilet trips, later dinner), shortest-path meetings rose to 12.4%, but the
   learned planners still kept them near 4%; updating the model with 7 new days did not change much here.

## Limits

Simulated home and person; one person; robot and person are points on a grid; no real sensor noise,
no robot dynamics. These are exactly the parts a real robot experiment would add.

## Run

```
python3 run.py 5          # ~3 minutes; writes results/raw_results.json
python3 make_report.py    # writes results/results.md and the chart
```

Files: `home.py` (map and resident), `planner.py` (occupancy and transition models, A*, waiting rule),
`run.py` (experiment), `make_report.py` (table and chart).
