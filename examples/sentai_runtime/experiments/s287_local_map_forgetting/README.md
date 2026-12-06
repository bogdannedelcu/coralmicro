# EXP-s287: local map around the drone -- rolling window and "stale" cells  (2026-12-06)

Decisions of the user: the on-board map covers only the surroundings of the drone; take-off and landing
sites are kept as points of interest; an obstacle that is not in view is kept but must not count as
verified.  Window size from EASA Open A2 (30 m horizontal distance to uninvolved persons).

## 1. Time-resolved score of the old map (`eval_time.py`)

Each AirSim truth snapshot is compared with the map as it was at that moment, on the cells the snapshot saw.
"Echo" = obstacle in the map, free now, occupied in an earlier snapshot.

| flight | recall | false pos. | precision | echo | obstacle cells not observed for > 10 s |
|---|---|---|---|---|---|
| d3 | 17.1 % | 1.5 % | 64.0 % | 15 / 202 (7 %) | 45 % |
| d5 | 19.3 % | 3.6 % | 53.5 % | 175 / 1681 (10 %) | 66 % |
| d2 | 14.1 % | 1.7 % | 56.0 % | 18 / 233 (8 %) | 41 % |

Not comparable with s280 sections 10-12 (those use the union of all snapshots and distance bands).

## 2. Where the echoes come from

Hypothesis "the 4000-sample running mean keeps old obstacles": NOT supported.  `SENTAI_RES_MAXN` swept
4000 -> 50: echo share stays 7-12 %, precision drops slightly below 200.

Age since the last observation of the cell (three flights together):

| obstacle cells | n | <= 2 s | 2-10 s | > 10 s |
|---|---|---|---|---|
| echo | 208 | 28 % | 7 % | 65 % |
| other false positives | 365 | 47 % | 12 % | 41 % |
| true | 734 | 45 % | 7 % | 48 % |

Two thirds of the echoes are cells the camera has not seen again.  Deleting by age would also delete half of
the true obstacles, so cells are flagged stale, not removed.  28 % of the echoes are freshly observed and
still read as obstacle: a detection error, not a memory effect.

## 3. Rolling window (build 1949)

`s_land` is now 128 x 128 cells of 0.5 m (64 x 64 m, 459 KB), world-aligned, slot = (gn & 127, ge & 127).
A slot counts only while its stored coordinates match and it lies inside the window around the last pose;
no shifting, no copying.  Every cell stores the second it was last observed (`sentai_geom_land_age_s`).
The clearance search of `pick_pad` is limited to a 10 m box.

- Scores of section 1: identical before and after on d2, d3, d5.
- `pick_pad` + `fwd_hazard` per frame, old vs new source: 122 of 122 (d3) and 329 of 329 (d5) identical
  (`window_checks.py`).
- Window move: pose jumps 96 m mid-flight -> 0 cells survive from before.  The map after the jump matches a
  replay of the second half alone on 637 of 651 (d3) and 309 of 332 (d5) cells; the difference was not
  investigated (the key-frame ring and ground-level state carry over the jump).
- Board, one 20 s run with detection at 40.7 fps: mean step 23.4 ms, max 36.7 ms (build 1947: 27.0 / 45.7).

## Not done

- The stale flag is recorded but not yet used by `pick_pad` (needs a pad-choice evaluation first).
- `pop_land_dirty`, `stats`, `fwd_hazard`, `land_cov` still walk all 16384 slots (called from the mission
  script, not from a task loop).
- No flight with the window; no test of a real window move on the rig.

Literature check (agent report, sources not re-read by me): modulo window as in Usenko 2017 / Nav2 rolling
costmap; frustum-accelerated decay in STVL (Macenski 2020), 5-15 s for local maps; clamped log-odds
(OctoMap) as the usual hysteresis; Dynablox requires observed neighbours for "free".  None covers free-space
evidence from monocular motion residual.  Note: A2 forbids overflying uninvolved persons.

## 4. Is the chosen landing point really free?  (`eval_pad.py`, primary metric: false-safe)

Objective set by the user on 2026-12-06: safe landing from geometry only, no TPU; people count as any other
object above ground.  Per truth snapshot, the point the firmware would pick at that moment (max_r 6 m) is
checked against the truth cells within 0.75 m.  21 snapshots in three flights; pads are requested at
arbitrary moments of the flight, not after a dedicated scan; crowded plaza (a blind choice is unsafe in
56-84 % of the cases).

| picker | safe | UNSAFE | unknown | declined |
|---|---|---|---|---|
| `pick_pad` (old score) | 6 | 13 | 2 | - |
| `pick_pad_safe`, any clearance | 14 | 4 | 0 | 3 |
| `pick_pad_safe`, verified clearance >= 0.75 m | 14 | 3 | 0 | 4 |
| `pick_pad_safe`, verified clearance >= 1.25 m | 10 | 1 | 0 | 10 |

`sentai_geom_pick_pad_safe` follows the published criterion (Johnson 2005, Forster 2015, Schoppmann 2021):
free = verified flat and observed within 10 s; unknown, stale and obstacle cells are all unsafe; the site is
the free cell farthest from any unsafe cell.  Host only: no MicroPython binding yet, not flown.

Literature (second agent report, sources not re-read by me): all geometry-only pipelines use (1) unknown =
unsafe with hazard dilation and a distance transform, (2) key-frame pairs gated on baseline / height of
about 0.2-0.3, (3) a signed parallax search instead of an intensity difference.  Forster 2015 runs a 94x60
depth map at 1 Hz with a 100x100 robot-centric height map.  Nothing was found on an MCU, with a 45 deg
camera, or evaluated on poles / people.  Next: (2), then a host prototype of (3).
