# Results

5 simulated residents, 40 training days and 20 test days each, 40 robot trips per test day
(4000 trips per planner). "Near the person" = the robot is within one grid cell (~0.5 m) of the
resident at the same moment, at least once during the trip. Mean ± standard deviation over residents. Route weight = 20, waiting limit = 10 min,
wait threshold = 0.1 expected meetings.

| Planner | Trips that pass near the person | Extra distance | Mean wait |
|---|---|---|---|
| Shortest path | 8.9% ± 1.2 | 0.0% | 0.00 min |
| Avoid usual places | 3.9% ± 1.1 | 0.0% | 0.00 min |
| Avoid by time of day | 4.5% ± 1.0 | 0.7% | 0.00 min |
| Current room + transitions | 4.7% ± 1.6 | 0.3% | 0.00 min |
| Current room + wait (≤10 min) | 3.9% ± 1.1 | 0.2% | 0.52 min |
| Oracle route | 3.1% ± 1.0 | 0.4% | 0.00 min |
| Oracle + wait | 1.2% ± 0.4 | 0.4% | 0.18 min |

| After a routine change | Trips near the person | Mean wait |
|---|---|---|
| Shortest path | 12.4% ± 1.2 | 0.00 min |
| Old model (not updated) | 3.8% ± 1.2 | 0.65 min |
| Model updated with 7 new days | 4.0% ± 1.2 | 0.65 min |
| Oracle + wait | 1.2% ± 0.3 | 0.21 min |

Run time: 178 s.
