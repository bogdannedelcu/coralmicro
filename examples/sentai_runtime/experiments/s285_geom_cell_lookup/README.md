# EXP-s285: mapper cell lookup once per run of pixels  (2026-12-06)

EXP-s282 showed `land_get_or_create` (hash probe into the 48 KB `s_land` table in SDRAM) at 27.5 % of the
mapper's time: `res_accumulate` called it for every pixel, although neighbouring pixels mostly fall into the
same 0.5 m cell.  The loop now keeps the cell of the previous pixel and looks up only when the cell changes.

| build | mean `geom.step` (ms) | max (ms) | steps in 20 s |
|---|---|---|---|
| 1946 before, two runs | 33.96 / 31.04 | 58.3 / 55.5 | 314 / 332 |
| 1947 after, two runs | 27.30 / 26.69 | 46.1 / 45.2 | 350 / 356 |

Measured with `geom_step_time.py` (detection pipeline running at about 41 fps, TPU on, no flow; wall time of
the call from the REPL task, so it includes preemption by the detection tasks).

Same results: host replay built from the old and the new `sentai_geom.cc`, 18 lowalt runs on the s280
datasets, 5 helix inputs and 3 `host_stress` runs, all 26 outputs byte-identical.

Read in the code, not observed in a run: `s_land` has 2048 cells (512 m2 of 0.5 m cells) and no cell is ever
released except by `clear`.  Once the neighbourhood of a hash slot is full, `land_get_or_create` probes 64
slots and returns nullptr, so new ground is silently not mapped and each such pixel pays the full probe.
