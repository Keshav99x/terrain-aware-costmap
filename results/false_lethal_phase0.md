# Phase 0: false lethal terrain cells, memory length and unknown-cell cost (5 Dec 2026)

Note (later on 5 Dec): rocks were scored as 0.45 m discs here; with the
per-rock footprint model (`results/phase0_completion.md`, section 5) the
baseline is 8.5-8.7 % and the fix 4.5 % clearly wrong; conclusions stand.
These runs predate the costmap coverage fix (same file, section 4).

Route 1 (four Nav2 goals), headless, default stack. Each run records
`/terrain/elevation_grid` (now with `residual_range` and `samples` fields).
Scored with `tools/lethal_accuracy.py` (cells vs heightmap slope > 11 deg or
within 0.45 m of a rock centre), `tools/analyze_unknown.py` and
`tools/terrain_coverage_diag.py`.

## Diagnosis (baseline run)

- 32 % of published cells lethal; 48 % of lethal cells not on a true hazard;
  hazard recall 88 %.
- About half of those are borderline (true slope 9-11 deg or within 0.3 m of
  a true hazard). The "clearly wrong" ones (true slope <= 9 deg and >= 0.3 m
  from any hazard) are 9.1 % of safe cells.
- Clearly wrong cells: 91 % triggered by the step (residual range) rule,
  median 88 depth samples vs 481 for correct safe cells, median range 3.0 m
  vs 2.2 m.

## Options tested offline on the same data

| Change | Clearly wrong (% of safe) | Hazard recall |
|---|---|---|
| none | 9.1 | 87.6 % |
| all hard limits need >= 150 samples | (false share of lethal 48 -> 40 %) | 64 % (rejected) |
| step limit 0.03 m | 5.9 | 85.6 % |
| step rule needs >= 100 samples | 5.9 | 85.7 % |
| **both (new default)** | **4.3** | **84.5 %** |

## Live runs (route 1)

| Run | Goals | Clearly wrong (% of safe) | Recall | Blind driving | Driven cells dropped | Optimizer failures |
|---|---|---|---|---|---|---|
| baseline 1 | 4/4 | 9.1 | 88 % | 38 % | 12 % | 25 |
| baseline 2 | 4/4 | 9.1 | 90 % | 41 % | 20 % | 99 |
| fix | 3/4 | 5.0 | 90 % | 21 % | 12 % | 1 |
| fix + stale_timeout 60 s | 4/4 | 4.7 | 86 % | 23 % | 0 % | 2 |
| fix + unknown_cost_local 50 | 3/4 | 3.9 | 83 % | 32 % | 19 % | 1 |
| fix + unknown_cost_local 50 | 3/4 | 7.3 | 85 % | 36 % | 26 % | 49 |

Earlier, without the fix: 60 s memory boxed the rover in (1/4 goals) and
unknown_cost_local 150 gave 1/4 goals.

Decisions:
- **Default now:** `lethal_step_height:=0.03` (about a 6.7 cm sharp edge)
  and `lethal_step_min_samples:=100`.
- 60 s memory looks good with the fix (no drops, 4/4) but is one run; stays
  at 15 s until repeated.
- Unknown cost in the local costmap gave no benefit; stays off (-1).

Limits: one route, 1-2 runs per configuration. Two further runs were
invalid because Nav2/SLAM bringup timed out at startup (service response
timeouts, map frame not available within 30 s); the trial script now
marks such runs INVALID instead of sending goals.
