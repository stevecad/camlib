# Toolpath benchmarks

Measured toolpath quality and engine performance for every camlib toolpath, so
a change can be shown to be better or worse, and why. Each toolpath's
optimization issue links here.

## How these numbers are made

- **Workloads** are the regression suite's synthetic parts (`bench/workloads.py`).
  Their CAD-derived meshes and regions are frozen in `bench/fixtures/`, so every
  machine plans from identical geometry and the toolpath data is reproducible
  exactly. `python bench/compare.py BASELINE.json NEW.json` lists every toolpath
  change and, on the same machine, engine-time ratios.
  Every number describes a toolpath whose correctness is tested. Each maps
  its operations to toolpaths and issues. `dense` workloads use the same parts
  at production density (finer stepover or stepdown, or a large stock) to make
  planning time meaningful.
- **Toolpath data** is deterministic for the same inputs:
  - *Cut / rapid mm*: path length of feed moves and of rapids.
  - *Air cut*: feed moves that removed no stock in the simulation (cutting air).
    Every feed move counts, so this includes the stay-down links of adaptive
    clearing: moves at depth that take the cutter to its next pass through
    stock already cut. Those are repositioning, not a pass that missed;
    results that record engagement (`bench/engagement.py`) show them
    separately in an engagement table.
  - *Removed*: certain material removed by the operation (simulated stock).
    Tapping and single-point threading show none (and their moves count as air
    cutting): the stock model conservatively keeps thread flanks, the tap being
    modeled by its drill diameter and a thread keeping its crests.
  - *Cycle time*: `camlib.dynamics` on a declared benchmark machine
    (1000 mm/s² tangential acceleration, rapids 6000 mm/min).
    *Exact stop* stops at every block; *tangent* carries speed through tangent
    moves. Neither models controller blending or jerk.
  - *Blocks*: lines of G-code posted for a LinuxCNC-style controller at 3
    decimals (arcs not exactly writable there become checked segments).
    Controller-specific workloads name their post in the workload description;
    plasma-edge-starts uses the WinCNC post with independent decoding.
  - *Leftover / over-cut*: material left above, and removed below, the
    workload's target part, from camlib's material verifier, as certain /
    possible bounds in mm³. Certain values are proven; possible values include
    the stock grid's and the target mesh's resolution. A workload that
    deliberately leaves material (allowances, a partial setup) shows it as
    leftover. Compare these between runs, not against zero.
- **Engine performance** is wall-clock time, the median of 3 runs each, run sequentially:
  - *Engine s* (per operation): from the operation's begin to its end in the
    stream, planning and streamed simulation together.
  - *Run s*: the whole run.
  - *First move s*: time until the first move arrived.
  - *Post s*: posting the whole program with independent decoding and checks.
  - *Peak memory*: the native engine's peak resident memory.

Reproduce: `python bench/run.py --label <name>` (needs CadQuery for the target
parts), then `python bench/report.py bench/results/<name>.json`. Results are
comparable only on the same machine; CI runs the same benchmark on every push.

## Environment

- Measured at 2026-12-30T22:04:24.775599+00:00
- Commit `e3423aa647ece1576229eee14f222f18df039e5d`
- Intel(R) Xeon(R) Platinum 8370C CPU @ 2.80GHz (4 threads), Linux-7.0.0-1024-azure-x86_64-with-glibc2.43
- rustc 1.100.1 (20ddd0171 2026-11-25), Python 3.12.16

## Per toolpath

| Toolpath | Issue | Workload | Moves | Cut mm | Air cut | Rapid mm | Plunges | Retracts | Removed mm³ | Cycle s (exact / tangent) | Engine s |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| RotaryFinishing | [#4](https://github.com/stevecad/camlib/issues/4) | `rotary-square-bar` (finish) | 4227 | 1403 | 57 (4%) | 15 | 1 | 2 | 1810 | 211.0 / 211.0 | 13.277 |
| RotaryRoughing | [#4](https://github.com/stevecad/camlib/issues/4) | `rotary-square-bar` (rough) | 3454 | 4872 | 1279 (26%) | 328 | 7 | 127 | 4444 | 659.2 / 641.3 | 3.463 |
| Wrap | [#4](https://github.com/stevecad/camlib/issues/4) | `wrap-engrave` (engrave) | 831 | 1153 | 78 (7%) | 332 | 42 | 162 | 0 | 201.6 / 201.6 | 0.167 |
| Wrap | [#4](https://github.com/stevecad/camlib/issues/4) | `wrap-pocket-radial` (slot) | 193 | 122 | 1 (1%) | 56 | 3 | 32 | 0 | 28.8 / 28.8 | 0.458 |
| MultiaxisFinish | [#6](https://github.com/stevecad/camlib/issues/6) | `multiaxis-blade` (finish) | 387 | 743 | 0 (0%) | 341 | 22 | 65 | 922 | 83.7 / 83.7 | 23.552 |
| MultiaxisFinish | [#6](https://github.com/stevecad/camlib/issues/6) | `multiaxis-cavity` (finish) | 151 | 342 | 0 (0%) | 158 | 1 | 5 | 747 | 22.5 / 21.3 | 0.124 |
| MultiaxisFinish | [#6](https://github.com/stevecad/camlib/issues/6) | `multiaxis-dome` (finish) | 970 | 624 | 9 (1%) | 197 | 10 | 28 | 291 | 108.0 / 108.0 | 0.498 |
| MultiaxisContour | [#6](https://github.com/stevecad/camlib/issues/6) | `multiaxis-groove` (engrave) | 156 | 32 | 0 (0%) | 59 | 1 | 5 | 0 | 6.4 / 6.4 | 0.841 |
| Swarf | [#6](https://github.com/stevecad/camlib/issues/6) | `swarf-twisted` (wall) | 70 | 68 | 24 (36%) | 63 | 1 | 3 | 1904 | 11.1 / 11.1 | 0.235 |
| Swarf | [#6](https://github.com/stevecad/camlib/issues/6) | `swarf-upright` (boss) | 365 | 110 | 7 (6%) | 55 | 1 | 2 | 3507 | 16.7 / 16.7 | 0.008 |
| Contour | [#15](https://github.com/stevecad/camlib/issues/15) | `mill-turn-hexagon` (hexagon) | 392 | 223 | 71 (32%) | 90 | 2 | 3 | 158 | 52.0 / 52.0 | 0.992 |
| Drilling | [#15](https://github.com/stevecad/camlib/issues/15) | `mill-turn-shaft` (cross-hole) | 8 | 70 | 37 (53%) | 151 | 1 | 2 | 346 | 12.8 / 12.8 | 0.069 |
| CentrelinePasses | [#15](https://github.com/stevecad/camlib/issues/15) | `mill-turn-shaft` (flat) | 10 | 60 | 26 (42%) | 109 | 2 | 2 | 82 | 17.7 / 17.7 | 0.002 |
| ThermalCut common line | [#17](https://github.com/stevecad/camlib/issues/17) | `plasma-common-line` (plasma) | 34 | 518 | 0 (0%) | 355 | 4 | 4 | 3035 | 18.3 / 18.0 | 0.009 |
| BevelCut | [#19](https://github.com/stevecad/camlib/issues/19) | `plasma-bevel` (bevel) | 38 | 199 | 0 (0%) | 98 | 1 | 1 | 1139 | 15.5 / 15.5 | 0.193 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `adaptive-pocket-rect-0p6` (face) | 24 | 1363 | 65 (5%) | 19 | 1 | 1 | 6656 | 84.1 / 84.1 | 0.003 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `adaptive-pocket-rect-1p5` (face) | 24 | 1363 | 65 (5%) | 19 | 1 | 1 | 6656 | 84.1 / 84.1 | 0.003 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `adaptive-pocket-rect-2p4` (face) | 24 | 1363 | 65 (5%) | 19 | 1 | 1 | 6656 | 84.1 / 84.1 | 0.003 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing` (face) | 20 | 442 | 42 (10%) | 31 | 2 | 2 | 1920 | 47.1 / 47.1 | 0.006 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing-axis-auto` (face) | 20 | 442 | 42 (10%) | 31 | 2 | 2 | 1920 | 47.1 / 47.1 | 0.006 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing-axis-x` (face) | 32 | 550 | 74 (13%) | 61 | 2 | 2 | 1920 | 58.4 / 58.4 | 0.007 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing-engagement-band` (face) | 20 | 445 | 45 (10%) | 31 | 2 | 2 | 1920 | 47.4 / 47.4 | 0.007 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `facing-large` (face) | 140 | 21474 | 394 (2%) | 207 | 2 | 2 | 119999 | 2153.3 / 2153.3 | 0.163 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `indexable-facing` (face) | 60 | 969 | 153 (16%) | 68 | 6 | 6 | 960 | 140.3 / 140.3 | 0.087 |
| Facing | [#24](https://github.com/stevecad/camlib/issues/24) | `rest-pocket` (face) | 18 | 256 | 16 (6%) | 6 | 1 | 1 | 384 | 26.9 / 26.9 | 0.002 |
| AdaptivePocket | [#25](https://github.com/stevecad/camlib/issues/25) | `adaptive-pocket-corner-cap` (adaptive) | 295 | 410 | 137 (33%) | 14 | 1 | 2 | 472 | 60.6 / 58.2 | 0.363 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `pocket` (clear-pocket) | 400 | 3652 | 240 (7%) | 897 | 48 | 96 | 8698 | 530.0 / 530.0 | 0.024 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `pocket-dense` (clear-pocket) | 10304 | 84852 | 5308 (6%) | 21367 | 1216 | 2432 | 8699 | 12328.7 / 12328.4 | 0.520 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `pocket-dense-rows-by-area` (clear-pocket) | 8128 | 71213 | 991 (1%) | 4040 | 128 | 256 | 8699 | 7614.1 / 7613.8 | 0.419 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `pocket-open` (open) | 42 | 1149 | 157 (14%) | 71 | 4 | 4 | 3136 | 132.1 / 132.1 | 0.011 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `pocket-open-link-feed` (open) | 42 | 1149 | 157 (14%) | 71 | 4 | 4 | 3136 | 130.7 / 130.7 | 0.011 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `pocket-rows-by-area` (clear-pocket) | 340 | 3214 | 67 (2%) | 348 | 12 | 24 | 8698 | 366.2 / 366.2 | 0.022 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `rest-pocket` (pocket) | 34 | 105 | 14 (13%) | 38 | 4 | 8 | 124 | 17.2 / 17.2 | 0.001 |
| RestPocket | [#25](https://github.com/stevecad/camlib/issues/25) | `rest-pocket` (rest) | 76 | 109 | 43 (39%) | 92 | 10 | 30 | 2 | 23.8 / 23.8 | 0.006 |
| RestPocket | [#25](https://github.com/stevecad/camlib/issues/25) | `rest-pocket-walls` (rest) | 88 | 654 | 348 (53%) | 326 | 10 | 20 | 21 | 110.2 / 110.1 | 0.012 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `rest-pocket-walls` (rough) | 66 | 891 | 12 (1%) | 124 | 4 | 8 | 3971 | 107.3 / 107.3 | 0.008 |
| RestPocket | [#25](https://github.com/stevecad/camlib/issues/25) | `rest-pocket-walls-link-feed` (rest) | 88 | 654 | 348 (53%) | 326 | 10 | 20 | 21 | 92.6 / 92.4 | 0.013 |
| Pocket | [#25](https://github.com/stevecad/camlib/issues/25) | `rest-pocket-walls-link-feed` (rough) | 66 | 891 | 12 (1%) | 124 | 4 | 8 | 3971 | 107.3 / 107.3 | 0.008 |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket` (adaptive) | 585 | 781 | 275 (35%) | 22 | 2 | 4 | 472 | 105.9 / 101.1 | 0.728 |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-plate` (pockets) | 3261 | 11241 | 2567 (23%) | 452 | 18 | 54 | 35586 | 944.7 / 913.9 | 8.923 |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-rect-0p6` (pocket) | 1337 | 3821 | 1330 (35%) | 83 | 1 | 2 | 11184 | 281.0 / 263.8 | 8.980 |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-rect-1p5` (pocket) | 416 | 1715 | 532 (31%) | 84 | 1 | 2 | 11184 | 140.1 / 134.9 | 0.987 |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-rect-2p4` (pocket) | 279 | 1194 | 310 (26%) | 84 | 1 | 2 | 11184 | 106.2 / 102.8 | 0.530 |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-rect-3p0` (pocket) | 435 | 1865 | 489 (26%) | 67 | 2 | 4 | 11256 | 150.6 / 145.3 | 0.786 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `indexable-roughing` (rough) | 540 | 4449 | 2371 (53%) | 102 | 6 | 6 | 829 | 1615.2 / 1614.5 | 3.826 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `indexable-roughing-exterior-feed` (rough) | 540 | 4449 | 2371 (53%) | 102 | 6 | 6 | 829 | 1581.8 / 1580.4 | 3.863 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `rough-parallel` (rough) | 990 | 6173 | 4042 (65%) | 207 | 9 | 11 | 1984 | 1445.0 / 1444.1 | 0.015 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-adaptive` (rough) | 6459 | 13572 | 2087 (15%) | 188 | 13 | 26 | 5803 | 1485.9 / 1435.1 | 15.165 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-adaptive-deep-step-up` (rough) | 2380 | 4955 | 1579 (32%) | 88 | 4 | 22 | 5891 | 570.0 / 552.0 | 5.412 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-adaptive-step-up` (rough) | 7307 | 14962 | 3055 (20%) | 239 | 15 | 53 | 5891 | 1637.3 / 1580.9 | 16.911 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-fine-mesh` (rough) | 1668 | 1694 | 423 (25%) | 143 | 3 | 3 | 5423 | 162.1 / 141.3 | 0.043 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-offset` (rough) | 760 | 6886 | 2631 (38%) | 189 | 5 | 12 | 5790 | 1202.9 / 1200.8 | 0.030 |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-raster` (rough) | 1963 | 14341 | 9855 (69%) | 73 | 5 | 16 | 5803 | 4030.4 / 4029.2 | 0.040 |
| Contour | [#28](https://github.com/stevecad/camlib/issues/28) | `chamfer` (rough-profile) | 48 | 398 | 40 (10%) | 108 | 8 | 16 | 2243 | 59.3 / 59.2 | 0.007 |
| Contour | [#28](https://github.com/stevecad/camlib/issues/28) | `chamfer-feed-height` (rough-profile) | 48 | 398 | 40 (10%) | 108 | 8 | 16 | 2243 | 59.3 / 59.2 | 0.007 |
| Contour | [#28](https://github.com/stevecad/camlib/issues/28) | `contour` (profile) | 48 | 398 | 40 (10%) | 108 | 8 | 16 | 2192 | 59.3 / 59.2 | 0.005 |
| Contour | [#28](https://github.com/stevecad/camlib/issues/28) | `contour-ramp` (profile) | 46 | 510 | 16 (3%) | 48 | 36 | 4 | 2192 | 53.4 / 53.1 | 0.025 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-clearance-pecks` (holes) | 38 | 126 | 109 (87%) | 41 | 12 | 12 | 184 | 18.6 / 18.6 | 0.012 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-data-manual` (holes) | 8 | 14 | 0 (0%) | 41 | 2 | 2 | 184 | 6.2 / 6.2 | 0.003 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-data-recommended` (holes) | 8 | 14 | 0 (0%) | 41 | 2 | 2 | 184 | 6.2 / 6.2 | 0.003 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-decreasing-pecks` (holes) | 19 | 77 | 62 (80%) | 32 | 6 | 6 | 184 | 12.9 / 12.9 | 0.007 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-g98` (holes) | 44 | 17 | 0 (0%) | 154 | 14 | 14 | 184 | 10.9 / 10.9 | 0.011 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-g99` (holes) | 44 | 17 | 0 (0%) | 136 | 14 | 15 | 184 | 10.7 / 10.7 | 0.011 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-given-order` (holes) | 60 | 186 | 141 (76%) | 164 | 18 | 18 | 525 | 35.0 / 35.0 | 0.005 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-multistart-baseline` (holes) | 90 | 279 | 211 (76%) | 223 | 27 | 27 | 582 | 52.3 / 52.2 | 0.005 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-multistart-nearest` (holes) | 90 | 279 | 211 (76%) | 204 | 27 | 27 | 582 | 52.1 / 52.1 | 0.005 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-ordered` (holes) | 60 | 186 | 141 (76%) | 85 | 18 | 18 | 525 | 34.2 / 34.2 | 0.005 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-bound` (holes) | 8 | 30 | 16 (53%) | 26 | 2 | 2 | 175 | 7.8 / 7.8 | 0.003 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-bound` (pilot) | 8 | 13 | 8 (57%) | 26 | 2 | 2 | 8 | 3.7 / 3.7 | 0.002 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-bound` (spot) | 8 | 7 | 5 (64%) | 25 | 2 | 2 | 0 | 2.1 / 2.1 | 0.002 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-manual` (holes) | 8 | 30 | 16 (53%) | 26 | 2 | 2 | 175 | 7.8 / 7.8 | 0.003 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-manual` (pilot) | 8 | 13 | 8 (57%) | 26 | 2 | 2 | 8 | 3.7 / 3.7 | 0.002 |
| drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-preparation-manual` (spot) | 8 | 7 | 5 (64%) | 25 | 2 | 2 | 0 | 2.1 / 2.1 | 0.002 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `drilling-r-plane-pecks` (holes) | 37 | 117 | 100 (86%) | 32 | 12 | 12 | 184 | 17.5 / 17.5 | 0.012 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `holes` (pilot) | 20 | 62 | 46 (74%) | 36 | 6 | 6 | 111 | 11.8 / 11.8 | 0.001 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `holes-bore-spiral` (pilot) | 20 | 62 | 46 (74%) | 36 | 6 | 6 | 111 | 11.8 / 11.8 | 0.001 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `reaming` (drill) | 8 | 44 | 23 (52%) | 25 | 2 | 2 | 313 | 11.3 / 11.3 | 0.003 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `reaming-clearance-travel` (drill) | 8 | 44 | 23 (52%) | 25 | 2 | 2 | 313 | 11.3 / 11.3 | 0.003 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `reaming-given-order` (drill) | 24 | 132 | 69 (52%) | 164 | 6 | 6 | 894 | 34.7 / 34.7 | 0.003 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `reaming-ordered` (drill) | 24 | 132 | 69 (52%) | 164 | 6 | 6 | 894 | 34.7 / 34.7 | 0.003 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `tapping` (drill) | 8 | 44 | 23 (52%) | 25 | 2 | 2 | 313 | 11.3 / 11.3 | 0.003 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `tapping-clearance-travel` (drill) | 8 | 80 | 59 (74%) | 61 | 2 | 2 | 313 | 15.3 / 15.3 | 0.003 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `tapping-peck` (drill) | 8 | 44 | 23 (52%) | 25 | 2 | 2 | 313 | 11.3 / 11.3 | 0.004 |
| Drilling | [#29](https://github.com/stevecad/camlib/issues/29) | `tapping-r-plane-travel` (drill) | 8 | 80 | 59 (74%) | 61 | 2 | 2 | 313 | 15.3 / 15.3 | 0.003 |
| Bore | [#30](https://github.com/stevecad/camlib/issues/30) | `bore-spiral` (bore) | 17 | 158 | 8 (5%) | 16 | 1 | 1 | 661 | 16.8 / 16.7 | 0.022 |
| Bore | [#30](https://github.com/stevecad/camlib/issues/30) | `bore-spiral-finish` (bore) | 20 | 178 | 8 (5%) | 16 | 1 | 1 | 662 | 18.8 / 18.8 | 0.022 |
| Bore | [#30](https://github.com/stevecad/camlib/issues/30) | `holes` (finish-holes) | 42 | 370 | 44 (12%) | 36 | 2 | 2 | 1177 | 39.2 / 39.2 | 0.009 |
| Bore | [#30](https://github.com/stevecad/camlib/issues/30) | `holes-bore-spiral` (finish-holes) | 34 | 315 | 20 (6%) | 36 | 2 | 2 | 1178 | 33.6 / 33.5 | 0.009 |
| Bore | [#30](https://github.com/stevecad/camlib/issues/30) | `thread-milling` (bore) | 21 | 185 | 12 (6%) | 16 | 1 | 1 | 661 | 19.6 / 19.6 | 0.022 |
| Bore | [#30](https://github.com/stevecad/camlib/issues/30) | `thread-milling-full-profile` (bore) | 21 | 185 | 12 (6%) | 16 | 1 | 1 | 661 | 19.6 / 19.6 | 0.023 |
| Reaming | [#31](https://github.com/stevecad/camlib/issues/31) | `reaming` (bore) | 8 | 28 | 14 (50%) | 26 | 2 | 3 | 19 | 17.4 / 17.4 | 0.001 |
| Reaming | [#31](https://github.com/stevecad/camlib/issues/31) | `reaming-clearance-travel` (bore) | 6 | 32 | 16 (50%) | 24 | 2 | 2 | 19 | 19.6 / 19.6 | 0.001 |
| Reaming | [#31](https://github.com/stevecad/camlib/issues/31) | `reaming-given-order` (bore) | 20 | 84 | 42 (50%) | 135 | 6 | 7 | 40 | 52.5 / 52.5 | 0.001 |
| Reaming | [#31](https://github.com/stevecad/camlib/issues/31) | `reaming-ordered` (bore) | 20 | 84 | 42 (50%) | 82 | 6 | 7 | 40 | 51.9 / 51.9 | 0.001 |
| Tapping | [#32](https://github.com/stevecad/camlib/issues/32) | `tapping` (tap) | 10 | 28 | 28 (100%) | 28 | 0 | 2 | 0 | 3.5 / 3.5 | 0.001 |
| Tapping | [#32](https://github.com/stevecad/camlib/issues/32) | `tapping-clearance-travel` (tap) | 10 | 28 | 28 (100%) | 100 | 0 | 2 | 0 | 4.4 / 4.4 | 0.001 |
| Tapping | [#32](https://github.com/stevecad/camlib/issues/32) | `tapping-peck` (tap) | 18 | 60 | 60 (100%) | 28 | 0 | 2 | 0 | 6.8 / 6.8 | 0.001 |
| Tapping | [#32](https://github.com/stevecad/camlib/issues/32) | `tapping-r-plane-travel` (tap) | 8 | 28 | 28 (100%) | 62 | 0 | 1 | 0 | 3.9 / 3.9 | 0.001 |
| ThreadMilling | [#33](https://github.com/stevecad/camlib/issues/33) | `bore-spiral` (thread) | 14 | 140 | 97 (69%) | 0 | 2 | 2 | 23 | 28.1 / 28.1 | 0.188 |
| ThreadMilling | [#33](https://github.com/stevecad/camlib/issues/33) | `bore-spiral-finish` (thread) | 14 | 140 | 97 (69%) | 0 | 2 | 2 | 23 | 28.1 / 28.1 | 0.188 |
| ThreadMilling | [#33](https://github.com/stevecad/camlib/issues/33) | `thread-milling` (thread) | 14 | 140 | 97 (69%) | 0 | 2 | 2 | 23 | 28.1 / 28.1 | 0.187 |
| ThreadMilling | [#33](https://github.com/stevecad/camlib/issues/33) | `thread-milling-full-profile` (thread) | 10 | 66 | 23 (34%) | 11 | 2 | 2 | 181 | 13.5 / 13.5 | 0.010 |
| TrochoidalSlot | [#34](https://github.com/stevecad/camlib/issues/34) | `trochoidal-slot` (slot) | 1062 | 1059 | 406 (38%) | 39 | 10 | 4 | 269 | 137.5 / 127.1 | 0.036 |
| TrochoidalSlot | [#34](https://github.com/stevecad/camlib/issues/34) | `trochoidal-slot-over-rough` (rough) | 2844 | 740 | 289 (39%) | 39 | 28 | 4 | 187 | 115.5 / 89.5 | 0.112 |
| TrochoidalSlot | [#34](https://github.com/stevecad/camlib/issues/34) | `trochoidal-slot-over-rough` (slot) | 522 | 584 | 195 (33%) | 44 | 10 | 4 | 82 | 84.7 / 79.6 | 0.430 |
| Chamfer | [#35](https://github.com/stevecad/camlib/issues/35) | `chamfer` (top-bevel) | 12 | 85 | 3 (4%) | 16 | 2 | 4 | 37 | 11.2 / 11.2 | 0.006 |
| Chamfer | [#35](https://github.com/stevecad/camlib/issues/35) | `chamfer-feed-height` (top-bevel) | 16 | 82 | 3 (4%) | 19 | 2 | 6 | 37 | 10.2 / 10.2 | 0.006 |
| Trace | [#36](https://github.com/stevecad/camlib/issues/36) | `trace` (engrave) | 28 | 111 | 3 (3%) | 57 | 4 | 8 | 170 | 15.8 / 15.8 | 0.004 |
| Trace | [#36](https://github.com/stevecad/camlib/issues/36) | `trace-mondrian` (engrave) | 213 | 1006 | 82 (8%) | 205 | 42 | 84 | 29 | 137.8 / 137.8 | 0.164 |
| Trace | [#36](https://github.com/stevecad/camlib/issues/36) | `trace-ramp` (engrave) | 16 | 111 | 1 (1%) | 8 | 9 | 2 | 124 | 12.1 / 12.1 | 0.003 |
| Trace | [#36](https://github.com/stevecad/camlib/issues/36) | `trace-ramp` (engrave-open) | 12 | 32 | 2 (5%) | 24 | 2 | 4 | 46 | 5.5 / 5.5 | 0.002 |
| VCarve | [#37](https://github.com/stevecad/camlib/issues/37) | `vcarve` (carve) | 639 | 97 | 1 (1%) | 17 | 1 | 1 | 107 | 16.6 / 16.6 | 0.547 |
| VCarve | [#37](https://github.com/stevecad/camlib/issues/37) | `vcarve-flat-bottom` (plaque-carve) | 22 | 122 | 7 (6%) | 15 | 1 | 1 | 184 | 15.7 / 15.6 | 0.093 |
| Pocket | [#37](https://github.com/stevecad/camlib/issues/37) | `vcarve-flat-bottom` (plaque-flat) | 66 | 726 | 6 (1%) | 105 | 4 | 8 | 812 | 88.7 / 88.7 | 0.013 |
| Flat | [#38](https://github.com/stevecad/camlib/issues/38) | `flat` (flats) | 197 | 329 | 39 (12%) | 55 | 3 | 3 | 38 | 40.4 / 38.9 | 0.005 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `parallel` (finish-roof) | 3404 | 1329 | 135 (10%) | 21 | 3 | 6 | 1508 | 175.3 / 155.3 | 0.063 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `parallel-dense` (finish-roof) | 13403 | 6358 | 1127 (18%) | 38 | 7 | 14 | 1511 | 790.4 / 721.7 | 0.247 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `parallel-dome-arcs` (finish) | 2170 | 7781 | 959 (12%) | 131 | 3 | 6 | 885 | 832.9 / 826.0 | 0.834 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `parallel-turned-bar-along-x` (finish) | 16041 | 13315 | 1135 (9%) | 70 | 28 | 32 | 1946 | 982.7 / 928.8 | 0.390 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `parallel-turned-bar-auto` (finish) | 15555 | 10720 | 899 (8%) | 128 | 2 | 3 | 1915 | 832.4 / 820.4 | 0.367 |
| Parallel | [#39](https://github.com/stevecad/camlib/issues/39) | `rough-parallel` (parallel) | 3404 | 1331 | 133 (10%) | 50 | 3 | 6 | 292 | 177.7 / 157.7 | 0.053 |
| Spiral | [#40](https://github.com/stevecad/camlib/issues/40) | `spiral` (spiral) | 2572 | 1117 | 180 (16%) | 683 | 30 | 51 | 23 | 231.2 / 230.8 | 0.039 |
| Spiral | [#40](https://github.com/stevecad/camlib/issues/40) | `spiral-dense` (spiral) | 12872 | 5601 | 1363 (24%) | 3292 | 152 | 257 | 29 | 1154.3 / 1152.2 | 0.190 |
| Radial | [#41](https://github.com/stevecad/camlib/issues/41) | `radial` (radial) | 765 | 528 | 101 (19%) | 191 | 159 | 44 | 10 | 118.0 / 116.9 | 0.020 |
| Project | [#42](https://github.com/stevecad/camlib/issues/42) | `project` (project) | 186 | 80 | 26 (33%) | 21 | 88 | 4 | 2 | 18.2 / 18.0 | 0.006 |
| Morph | [#43](https://github.com/stevecad/camlib/issues/43) | `morph` (morph) | 491 | 978 | 181 (19%) | 119 | 25 | 50 | 1239 | 163.5 / 161.8 | 0.032 |
| Morph | [#43](https://github.com/stevecad/camlib/issues/43) | `morph-even` (morph) | 499 | 491 | 200 (41%) | 128 | 328 | 40 | 7 | 111.4 / 109.8 | 0.020 |
| Scallop | [#44](https://github.com/stevecad/camlib/issues/44) | `scallop` (scallop) | 640 | 844 | 174 (21%) | 222 | 21 | 42 | 23 | 140.1 / 137.6 | 0.014 |
| Scallop | [#44](https://github.com/stevecad/camlib/issues/44) | `scallop-dense` (scallop) | 2445 | 3831 | 933 (24%) | 727 | 105 | 210 | 29 | 642.5 / 636.8 | 0.057 |
| Pencil | [#45](https://github.com/stevecad/camlib/issues/45) | `pencil` (pencil) | 101 | 63 | 3 (5%) | 19 | 1 | 2 | 3 | 10.1 / 10.0 | 0.110 |
| Pencil | [#45](https://github.com/stevecad/camlib/issues/45) | `pencil-rest` (large) | 141 | 62 | 4 (7%) | 13 | 34 | 2 | 11 | 11.0 / 10.9 | 0.042 |
| Pencil | [#45](https://github.com/stevecad/camlib/issues/45) | `pencil-rest` (rest) | 1084 | 288 | 118 (41%) | 48 | 103 | 18 | 7 | 59.9 / 54.9 | 0.065 |
| Waterline | [#46](https://github.com/stevecad/camlib/issues/46) | `waterline` (finish-levels) | 298 | 417 | 29 (7%) | 12 | 85 | 2 | 58 | 78.7 / 78.7 | 0.070 |
| Waterline | [#46](https://github.com/stevecad/camlib/issues/46) | `waterline-bull-cone` (walls) | 692 | 4624 | 325 (7%) | 434 | 26 | 51 | 86550 | 417.2 / 417.2 | 29.577 |
| Waterline | [#46](https://github.com/stevecad/camlib/issues/46) | `waterline-dense` (finish-levels) | 2367 | 2938 | 44 (2%) | 12 | 143 | 2 | 63 | 351.0 / 350.4 | 0.497 |
| Steep-and-shallow | [#47](https://github.com/stevecad/camlib/issues/47) | `steep-and-shallow` (finish-shallow) | 805 | 678 | 59 (9%) | 18 | 1 | 2 | 23 | 78.6 / 74.3 | 0.017 |
| Steep-and-shallow | [#47](https://github.com/stevecad/camlib/issues/47) | `steep-and-shallow` (finish-steep) | 2216 | 1253 | 576 (46%) | 323 | 952 | 24 | 0 | 286.4 / 279.2 | 0.310 |
| Steep-and-shallow | [#47](https://github.com/stevecad/camlib/issues/47) | `steep-and-shallow-dome` (finish-shallow) | 7249 | 8095 | 2294 (28%) | 1035 | 593 | 64 | 659 | 1277.1 / 1260.1 | 0.443 |
| Steep-and-shallow | [#47](https://github.com/stevecad/camlib/issues/47) | `steep-and-shallow-dome` (finish-steep) | 1439 | 1901 | 303 (16%) | 295 | 151 | 14 | 233 | 299.6 / 298.5 | 5.349 |
| ThermalCut | [#48](https://github.com/stevecad/camlib/issues/48) | `plasma` (plasma) | 64 | 754 | 0 (0%) | 396 | 6 | 6 | 4679 | 26.3 / 25.4 | 0.012 |
| ThermalCut | [#48](https://github.com/stevecad/camlib/issues/48) | `plasma-nest-given` (plasma) | 208 | 1478 | 0 (0%) | 1192 | 16 | 16 | 8742 | 59.7 / 55.8 | 0.015 |
| ThermalCut | [#48](https://github.com/stevecad/camlib/issues/48) | `plasma-nest-nearest` (plasma) | 208 | 1478 | 0 (0%) | 872 | 16 | 16 | 8742 | 56.5 / 52.6 | 0.015 |
| ThermalCut | [#48](https://github.com/stevecad/camlib/issues/48) | `plasma-nest-spread-heat` (plasma) | 208 | 1478 | 0 (0%) | 1163 | 16 | 16 | 8742 | 59.4 / 55.5 | 0.015 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-bar-over-size` (face) | 8 | 55 | 4 (7%) | 53 | 0 | 2 | 3181 | 22.8 / 22.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-face-groove` (face) | 6 | 18 | 2 (11%) | 84 | 0 | 2 | 531 | 8.4 / 8.4 | 0.005 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-groove` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-part-chamfer` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-second-chucking` (face) | 8 | 42 | 4 (10%) | 53 | 0 | 2 | 1608 | 17.6 / 17.6 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-shaft` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-shaft-face-finish` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 18.3 / 18.3 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-shaft-near-net` (face) | 8 | 44 | 4 (9%) | 53 | 0 | 2 | 905 | 18.4 / 18.4 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-thread` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-thread-alternating` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-thread-taper` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `lathe-thread-two-start` (face) | 8 | 50 | 4 (8%) | 53 | 0 | 2 | 2513 | 20.8 / 20.8 | 0.002 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `mill-turn-hexagon` (facing) | 8 | 50 | 4 (8%) | 63 | 0 | 2 | 2550 | 16.9 / 16.9 | 0.007 |
| TurnFace | [#49](https://github.com/stevecad/camlib/issues/49) | `mill-turn-shaft` (facing) | 8 | 50 | 4 (8%) | 63 | 0 | 2 | 2550 | 16.9 / 16.9 | 0.008 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-bar-over-size` (rough) | 37 | 241 | 5 (2%) | 293 | 0 | 15 | 42458 | 62.7 / 62.7 | 0.004 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-groove` (rough) | 34 | 222 | 4 (2%) | 303 | 0 | 14 | 33110 | 58.1 / 58.1 | 0.004 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-part-chamfer` (rough) | 34 | 222 | 4 (2%) | 303 | 0 | 14 | 33110 | 58.1 / 58.1 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-second-chucking` (rough) | 17 | 68 | 2 (3%) | 99 | 0 | 7 | 6396 | 18.3 / 18.3 | 0.002 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-shaft` (rough) | 32 | 222 | 4 (2%) | 267 | 0 | 13 | 33110 | 57.5 / 57.5 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-shaft-face-finish` (rough) | 32 | 222 | 4 (2%) | 267 | 0 | 13 | 33110 | 57.5 / 57.5 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-shaft-near-net` (rough) | 22 | 83 | 3 (3%) | 191 | 0 | 9 | 7997 | 23.0 / 23.0 | 0.002 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-thread` (rough) | 32 | 222 | 4 (2%) | 267 | 0 | 13 | 33110 | 57.5 / 57.5 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-thread-alternating` (rough) | 32 | 222 | 4 (2%) | 267 | 0 | 13 | 33110 | 57.5 / 57.5 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-thread-taper` (rough) | 32 | 222 | 4 (2%) | 267 | 0 | 13 | 33110 | 57.5 / 57.5 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `lathe-thread-two-start` (rough) | 32 | 222 | 4 (2%) | 267 | 0 | 13 | 33110 | 57.5 / 57.5 | 0.003 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `mill-turn-hexagon` (rough) | 32 | 222 | 4 (2%) | 267 | 0 | 13 | 33330 | 46.0 / 46.0 | 0.040 |
| TurnRough | [#50](https://github.com/stevecad/camlib/issues/50) | `mill-turn-shaft` (rough) | 34 | 222 | 4 (2%) | 313 | 0 | 14 | 33330 | 46.2 / 46.2 | 0.040 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-bar-over-size` (finish) | 12 | 69 | 13 (19%) | 105 | 1 | 1 | 1366 | 35.8 / 35.8 | 0.003 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-second-chucking` (finish) | 11 | 41 | 17 (42%) | 78 | 1 | 1 | 565 | 21.7 / 21.7 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-shaft` (finish) | 12 | 61 | 15 (25%) | 108 | 1 | 1 | 1152 | 32.1 / 32.0 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-shaft-face-finish` (finish) | 12 | 61 | 15 (25%) | 108 | 1 | 1 | 1152 | 32.1 / 32.0 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-shaft-near-net` (finish) | 12 | 61 | 15 (25%) | 102 | 1 | 1 | 1152 | 32.0 / 32.0 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-thread` (finish) | 12 | 61 | 15 (25%) | 108 | 1 | 1 | 1152 | 32.1 / 32.0 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-thread-alternating` (finish) | 12 | 61 | 15 (25%) | 108 | 1 | 1 | 1152 | 32.1 / 32.0 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-thread-taper` (finish) | 14 | 60 | 15 (25%) | 108 | 1 | 1 | 1878 | 31.6 / 31.6 | 0.003 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `lathe-thread-two-start` (finish) | 12 | 61 | 15 (25%) | 108 | 1 | 1 | 1152 | 32.1 / 32.0 | 0.002 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `mill-turn-hexagon` (finish) | 12 | 61 | 15 (25%) | 118 | 1 | 1 | 1220 | 25.2 / 25.2 | 0.048 |
| TurnFinish | [#51](https://github.com/stevecad/camlib/issues/51) | `mill-turn-shaft` (finish) | 12 | 59 | 13 (22%) | 143 | 1 | 1 | 1179 | 24.5 / 24.5 | 0.049 |
| TurnGroove | [#52](https://github.com/stevecad/camlib/issues/52) | `lathe-groove` (groove) | 21 | 17 | 3 (18%) | 86 | 8 | 1 | 841 | 26.4 / 26.4 | 0.003 |
| TurnGroove | [#52](https://github.com/stevecad/camlib/issues/52) | `lathe-part-chamfer` (groove) | 21 | 17 | 3 (18%) | 86 | 8 | 1 | 841 | 26.4 / 26.4 | 0.003 |
| TurnGroove | [#52](https://github.com/stevecad/camlib/issues/52) | `lathe-wide-groove-plunge` (groove) | 33 | 50 | 0 (0%) | 170 | 10 | 10 | 2986 | 78.5 / 78.5 | 0.003 |
| TurnGroove | [#52](https://github.com/stevecad/camlib/issues/52) | `lathe-wide-groove-turn` (groove) | 14 | 32 | 0 (0%) | 134 | 3 | 1 | 2986 | 34.0 / 34.0 | 0.003 |
| TurnPartOff | [#53](https://github.com/stevecad/camlib/issues/53) | `lathe-groove` (part) | 6 | 18 | 0 (0%) | 112 | 1 | 1 | 1287 | 27.9 / 27.9 | 0.002 |
| TurnPartOff | [#53](https://github.com/stevecad/camlib/issues/53) | `lathe-part-chamfer` (part) | 8 | 23 | 0 (0%) | 106 | 3 | 1 | 1380 | 40.4 / 40.4 | 0.002 |
| TurnThread | [#54](https://github.com/stevecad/camlib/issues/54) | `lathe-thread` (thread) | 31 | 155 | 22 (14%) | 293 | 0 | 7 | 0 | 12.9 / 12.9 | 0.003 |
| TurnThread | [#54](https://github.com/stevecad/camlib/issues/54) | `lathe-thread-alternating` (thread) | 31 | 155 | 22 (14%) | 293 | 0 | 7 | 0 | 12.9 / 12.9 | 0.003 |
| TurnThread | [#54](https://github.com/stevecad/camlib/issues/54) | `lathe-thread-taper` (thread) | 31 | 127 | 18 (14%) | 274 | 0 | 7 | 0 | 11.4 / 11.4 | 0.003 |
| TurnThread | [#54](https://github.com/stevecad/camlib/issues/54) | `lathe-thread-two-start` (thread) | 59 | 379 | 223 (59%) | 551 | 0 | 14 | 0 | 19.5 / 19.5 | 0.004 |
| TurnDrill | [#55](https://github.com/stevecad/camlib/issues/55) | `lathe-bore` (drill) | 12 | 34 | 0 (0%) | 194 | 3 | 4 | 5324 | 21.6 / 21.6 | 0.002 |
| TurnDrill | [#55](https://github.com/stevecad/camlib/issues/55) | `lathe-bore-variable-pecks` (drill) | 8 | 32 | 0 (0%) | 128 | 2 | 3 | 5324 | 19.8 / 19.8 | 0.002 |
| TurnBore | [#56](https://github.com/stevecad/camlib/issues/56) | `lathe-bore` (bore_finish) | 8 | 29 | 3 (10%) | 88 | 1 | 3 | 332 | 19.4 / 19.4 | 0.002 |
| TurnBore | [#56](https://github.com/stevecad/camlib/issues/56) | `lathe-bore` (bore_rough) | 9 | 53 | 1 (3%) | 92 | 0 | 4 | 4009 | 22.8 / 22.8 | 0.002 |
| TurnBore | [#56](https://github.com/stevecad/camlib/issues/56) | `lathe-bore-variable-pecks` (bore_finish) | 8 | 29 | 3 (10%) | 88 | 1 | 3 | 332 | 19.4 / 19.4 | 0.002 |
| TurnBore | [#56](https://github.com/stevecad/camlib/issues/56) | `lathe-bore-variable-pecks` (bore_rough) | 9 | 53 | 1 (3%) | 92 | 0 | 4 | 4009 | 22.8 / 22.8 | 0.002 |
| TurnFaceGroove | [#57](https://github.com/stevecad/camlib/issues/57) | `lathe-face-groove` (fg) | 19 | 14 | 14 (100%) | 100 | 6 | 7 | 308 | 48.4 / 48.4 | 0.002 |
| Geodesic | [#118](https://github.com/stevecad/camlib/issues/118) | `geodesic` (geodesic) | 5338 | 769 | 86 (11%) | 20 | 1 | 2 | 24 | 131.2 / 128.1 | 0.076 |
| Geodesic | [#118](https://github.com/stevecad/camlib/issues/118) | `geodesic-boundary` (geodesic) | 804 | 729 | 38 (5%) | 47 | 90 | 6 | 23 | 90.4 / 87.1 | 0.027 |
| Geodesic | [#118](https://github.com/stevecad/camlib/issues/118) | `geodesic-dome-floor` (finish) | 33767 | 6903 | 675 (10%) | 266 | 388 | 8 | 914 | 954.8 / 945.0 | 0.752 |
| Geodesic | [#118](https://github.com/stevecad/camlib/issues/118) | `geodesic-dome-floor-boundary` (finish) | 16795 | 8224 | 1581 (19%) | 775 | 1761 | 36 | 890 | 789.9 / 781.1 | 0.624 |
| Roughing | [#202](https://github.com/stevecad/camlib/issues/202) | `roughing-adaptive-large` (rough) | 7442 | 55435 | 9667 (17%) | 5028 | 37 | 74 | 2418031 | 3602.0 / 3500.9 | 19.791 |
| ThermalCut edge starts | [#306](https://github.com/stevecad/camlib/issues/306) | `plasma-edge-starts` (plasma) | 26 | 247 | 0 (0%) | 117 | 0 | 0 | 1462 | 8.3 / 7.6 | 0.007 |
| Flat | [#371](https://github.com/stevecad/camlib/issues/371) | `flat-cad-walls` (flats) | 190 | 344 | 48 (14%) | 82 | 6 | 4 | 38 | 44.1 / 43.0 | 0.006 |
| Facing | [#422](https://github.com/stevecad/camlib/issues/422) | `facing-clamps` (face) | 68 | 1676 | 126 (8%) | 208 | 3 | 5 | 5727 | 91.0 / 90.7 | 0.006 |
| Waterline | [#669](https://github.com/stevecad/camlib/issues/669) | `waterline-contained-bore` (bore) | 2228 | 448 | 13 (3%) | 38 | 1618 | 2 | 629 | 75.5 / 75.5 | 1.421 |
| Parallel | [#693](https://github.com/stevecad/camlib/issues/693) | `parallel-linked` (finish-roof) | 3404 | 1329 | 135 (10%) | 21 | 3 | 6 | 1508 | 175.3 / 155.3 | 0.067 |

## Engagement of adaptive clearing

Adaptive clearing holds the cutter's *contact angle*: the part of its rim that is
in material. Each operation declares a limit, acos(1 − w/r) for its radial width
w, and proves every cutting stroke within it. This table shows how close to that
limit the cutter actually runs, measured from the streamed moves alone
(`bench/engagement.py`, which reads no plan and no planner report):

- The contact angle at a point of the path is the part of the leading half of
  the rim (the 180° ahead of the direction of travel) that lies in material:
  inside the stock the operation started on, and not within the cutter radius of
  any earlier move's centre line where that move's tip was at or below this
  one's. Earlier moves are tested in closed form (lines, arcs, helices), not on
  a grid; the starting stock is the simulated stock when the operation began.
- The rim's leading half is sampled every 0.5°, so one contact arc reads within
  0.5° of its true angle, without bias. The path is evaluated at steps of 0.1 of
  the cutter radius, each weighted by its length.
- *Cutting mm*: horizontal moves of kind `cut` (wall passes included). The
  shares are of this length: *over* is more than 1° above the limit, *within
  10°* is from 10° under the limit to 1° over it, then 10–20° under, more than
  20° under, and *nothing*: cutting moves whose rim touches no material.
- *Clearing held*: of a pocket's cutting without its wall passes, the share at
  80% of the limit or more, and in brackets its length. *Empty cuts*: cutting
  moves that touch nothing from end to end.
- *Links*: stay-down moves at depth between passes, and the share of their
  length that touches nothing. *Entry feed*: horizontal moves made at the
  entry feed because their contact is not proven within the limit, with their
  mean contact angle. Helical entries are not measured (a helix cuts a full
  slot).
- *Corners*: places at depth where the path turns by more than 5° from one feed
  move to the next, and in brackets how many of them by more than 60°. A machine
  slows for a corner, to a stop at a sharp one.
- The measure goes through the platform's sin/cos/atan2, so the last digit can
  differ between platforms. `bench/compare.py` lists differences without
  failing on them.

| Toolpath | Issue | Workload | Limit ° | Cutting mm | Mean ° | Max ° | Over | Within 10° | 10–20° under | >20° under | Nothing | Link mm (touching nothing) | Entry feed mm (mean °) | Clearing held (mm) | Empty cuts | Corners (over 60°) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| AdaptivePocket | [#25](https://github.com/stevecad/camlib/issues/25) | `adaptive-pocket-corner-cap` (adaptive) | 75.5 | 210 | 57.1 | 75.5 | 0.0% | 62.6% | 5.6% | 31.7% | 0.1% | 143 (91.3%) | 9 (102.0) | 94.5% (149) | 0 | 38 (34) |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket` (adaptive) | 75.5 | 420 | 57.1 | 75.5 | 0.0% | 62.6% | 5.6% | 31.7% | 0.1% | 286 (91.3%) | 18 (102.0) | 94.5% (297) | 0 | 76 (68) |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-plate` (pockets) | 60.0 | 6611 | 50.2 | 60.0 | 0.0% | 75.8% | 1.7% | 21.8% | 0.8% | 3022 (90.0%) | 332 (94.9) | 94.7% (5300) | 0 | 1080 (987) |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-rect-0p6` (pocket) | 25.8 | 2317 | 23.7 | 26.0 | 0.0% | 94.6% | 5.2% | 0.1% | 0.0% | 1290 (97.0%) | 27 (90.3) | 94.2% (2212) | 0 | 192 (175) |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-rect-1p5` (pocket) | 41.4 | 959 | 36.4 | 41.5 | 0.0% | 83.8% | 12.1% | 3.5% | 0.7% | 538 (97.2%) | 30 (93.2) | 92.0% (857) | 0 | 78 (70) |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-rect-2p4` (pocket) | 53.1 | 618 | 45.4 | 53.0 | 0.0% | 77.3% | 4.2% | 17.4% | 1.0% | 361 (94.4%) | 27 (97.0) | 93.2% (513) | 0 | 48 (43) |
| AdaptivePocket | [#26](https://github.com/stevecad/camlib/issues/26) | `adaptive-pocket-rect-3p0` (pocket) | 66.4 | 1101 | 55.4 | 66.5 | 0.0% | 75.0% | 2.0% | 22.6% | 0.5% | 532 (95.4%) | 42 (101.6) | 96.3% (868) | 0 | 68 (64) |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-adaptive` (rough) | 41.4 | 12968 | 39.4 | 41.5 | 0.0% | 97.4% | 1.2% | 1.4% | 0.0% | 344 (50.9%) | 19 (91.4) | – | – | 198 (151) |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-adaptive-deep-step-up` (rough) | 41.4 | 4412 | 33.6 | 41.5 | 0.0% | 69.1% | 14.0% | 16.8% | 0.1% | 354 (58.2%) | 7 (72.2) | – | – | 205 (59) |
| Roughing | [#27](https://github.com/stevecad/camlib/issues/27) | `roughing-adaptive-step-up` (rough) | 41.4 | 14109 | 37.9 | 41.5 | 0.0% | 89.9% | 4.6% | 4.9% | 0.7% | 568 (63.8%) | 27 (67.8) | – | – | 382 (225) |
| Roughing | [#202](https://github.com/stevecad/camlib/issues/202) | `roughing-adaptive-large` (rough) | 60.0 | 44444 | 56.1 | 60.0 | 0.0% | 92.9% | 0.8% | 6.3% | 0.1% | 9584 (95.0%) | 29 (91.0) | – | – | 168 (137) |

## Per workload

| Workload | What | Moves | Cycle s (exact / tangent) | Blocks | Leftover mm³ | Over-cut mm³ | Run s | First move s | Post s | Peak memory MiB |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `indexable-facing` | Synthetic 45-degree face mill, six insert-depth layers | 60 | 140.3 / 140.3 | 83 | 0.0 / 53.3 | 0.0 / 0.0 | 0.091 | 0.006 | 0.005 | 57 |
| `indexable-roughing` | Synthetic curved high-feed insert, layered raster roughing | 540 | 1615.2 / 1614.5 | 563 | 0.9 / 129.6 | 0.0 / 30.6 | 3.834 | 0.012 | 0.047 | 50 |
| `indexable-roughing-exterior-feed` | Synthetic high-feed raster roughing with a declared exterior link feed | 540 | 1581.8 / 1580.4 | 563 | 0.9 / 129.6 | 0.0 / 30.6 | 3.873 | 0.012 | 0.048 | 50 |
| `drilling-data-manual` | Synthetic declared drill rates written explicitly | 8 | 6.2 / 6.2 | 27 | – | – | 0.010 | 0.007 | 0.003 | 60 |
| `drilling-data-recommended` | Same synthetic rates selected from declared tool/material data | 8 | 6.2 / 6.2 | 27 | – | – | 0.011 | 0.008 | 0.003 | 60 |
| `drilling-preparation-manual` | Explicit spot, pilot and final stages without preparation metadata | 24 | 13.5 / 13.5 | 63 | – | – | 0.018 | 0.009 | 0.004 | 60 |
| `drilling-preparation-bound` | The same stages with checked source-bound preparation | 24 | 13.5 / 13.5 | 63 | – | – | 0.017 | 0.008 | 0.004 | 60 |
| `facing` | Face a 40 x 24 block 2 mm | 20 | 47.1 / 47.1 | 43 | 0.0 / 254.0 | 0.0 / 0.0 | 0.013 | 0.006 | 0.003 | 51 |
| `facing-engagement-band` | The same facing with every row's width of cut held to 60..80% of the cutter diameter | 20 | 47.4 / 47.4 | 43 | 0.0 / 254.0 | 0.0 / 0.0 | 0.011 | 0.004 | 0.003 | 51 |
| `facing-axis-x` | Face a 24 x 40 block along X | 32 | 58.4 / 58.4 | 55 | 0.0 / 0.0 | 0.0 / 63.5 | 0.013 | 0.005 | 0.003 | 51 |
| `facing-axis-auto` | Face the same block with automatic axis selection | 20 | 47.1 / 47.1 | 43 | 0.0 / 0.0 | 0.0 / 63.5 | 0.013 | 0.006 | 0.003 | 51 |
| `facing-clamps` | Face a 100 x 60 block 1 mm round two clamps over its X- and X+ edges | 68 | 91.0 / 90.7 | 91 | 190.0 / 273.1 | 0.0 / 140.1 | 0.020 | 0.014 | 0.008 | 51 |
| `pocket` | Pocket around a round island (CAD region) | 400 | 530.0 / 530.0 | 423 | 3.8 / 537.6 | 0.0 / 489.6 | 0.030 | 0.006 | 0.020 | 56 |
| `pocket-rows-by-area` | The same pocket with its rows cut area by area: one stay-down run each side of the island | 340 | 366.2 / 366.2 | 363 | 3.8 / 537.6 | 0.0 / 489.6 | 0.027 | 0.006 | 0.018 | 56 |
| `rest-pocket` | Face, 4 mm pocket, 2 mm rest pocket | 128 | 67.9 / 67.9 | 167 | 0.0 / 267.0 | 0.0 / 66.0 | 0.018 | 0.006 | 0.008 | 50 |
| `pocket-open` | Pocket open through both ends of the stock: its passes link past the stock | 42 | 132.1 / 132.1 | 65 | – | – | 0.018 | 0.005 | 0.004 | 52 |
| `pocket-open-link-feed` | The same open pocket with links proven clear of stock at 3000 mm/min | 42 | 130.7 / 130.7 | 65 | – | – | 0.018 | 0.006 | 0.004 | 52 |
| `rest-pocket-walls` | Closed 6 mm pocket, then a 2 mm rest pocket travelling along the cleared walls | 154 | 217.5 / 217.3 | 185 | – | – | 0.024 | 0.004 | 0.009 | 53 |
| `rest-pocket-walls-link-feed` | The same pocket and rest pocket with links proven clear of stock at 3000 mm/min | 154 | 199.9 / 199.7 | 185 | – | – | 0.025 | 0.004 | 0.009 | 52 |
| `adaptive-pocket` | Adaptive clearing of an L pocket | 585 | 105.9 / 101.1 | 608 | 0.0 / 481.6 | 0.0 / 56.0 | 0.732 | 0.065 | 0.146 | 582 |
| `adaptive-pocket-corner-cap` | L pocket with a hard cap on confined corner strokes | 295 | 60.6 / 58.2 | 318 | 0.0 / 72.0 | 0.0 / 56.0 | 0.367 | 0.065 | 0.077 | 580 |
| `adaptive-pocket-rect-0p6` | Rectangular 50 x 30 mm adaptive pocket at 0.6 mm (5% D) radial engagement (#445, #26) | 1361 | 365.1 / 347.8 | 1392 | – | – | 8.999 | 0.004 | 0.378 | 59 |
| `adaptive-pocket-rect-1p5` | Rectangular 50 x 30 mm adaptive pocket at 1.5 mm (12.5% D) radial engagement (#445, #26) | 440 | 224.2 / 219.0 | 471 | – | – | 0.996 | 0.004 | 0.109 | 54 |
| `adaptive-pocket-rect-2p4` | Rectangular 50 x 30 mm adaptive pocket at 2.4 mm (20% D) radial engagement (#445, #26) | 303 | 190.3 / 186.9 | 334 | – | – | 0.539 | 0.004 | 0.074 | 54 |
| `adaptive-pocket-rect-3p0` | Rectangular 50 x 30 x 8 mm adaptive pocket, 10 mm cutter at 3 mm (30% D) radial engagement (#211, #26) | 435 | 150.6 / 145.3 | 458 | – | – | 0.790 | 0.176 | 0.112 | 52 |
| `adaptive-pocket-plate` | Plate with six separate 30 x 24 mm pockets, three 3 mm levels each, 8 mm cutter at 2 mm (25% D) engagement (#26) | 3261 | 944.7 / 913.9 | 3284 | – | – | 8.929 | 0.508 | 0.712 | 66 |
| `roughing-raster` | 3D raster roughing around a frustum | 1963 | 4030.4 / 4029.2 | 1986 | 930.8 / 1468.4 | 0.0 / 83.1 | 0.053 | 0.011 | 0.135 | 585 |
| `roughing-offset` | 3D offset roughing around a frustum | 760 | 1202.9 / 1200.8 | 783 | 930.8 / 1481.8 | 0.0 / 83.1 | 0.045 | 0.013 | 0.088 | 583 |
| `roughing-adaptive-step-up` | The same adaptive roughing with step-up layers 0.5 mm apart: the stair on the frustum a quarter as high | 7307 | 1637.3 / 1580.9 | 7330 | 903.3 / 1380.2 | 0.0 / 138.6 | 16.933 | 3.320 | 1.806 | 614 |
| `roughing-adaptive-deep-step-up` | The same adaptive roughing as one 8 mm layer with step-up layers 0.5 mm apart: the stair a quarter as high in half the time | 2380 | 570.0 / 552.0 | 2403 | 903.3 / 1380.1 | 0.0 / 138.3 | 5.435 | 0.095 | 0.553 | 592 |
| `roughing-adaptive` | 3D adaptive roughing around a frustum | 6459 | 1485.9 / 1435.1 | 6482 | 930.8 / 1468.4 | 0.0 / 83.1 | 15.177 | 3.303 | 1.653 | 610 |
| `roughing-fine-mesh` | 3D offset roughing of a filleted boss from a fine mesh | 1668 | 162.1 / 141.3 | 1691 | 816.3 / 1380.1 | 0.0 / 0.4 | 0.258 | 0.195 | 0.301 | 594 |
| `contour` | Outer and inner walls of an annulus | 48 | 59.3 / 59.2 | 71 | 0.0 / 825.6 | 0.0 / 430.2 | 0.008 | 0.003 | 0.008 | 581 |
| `contour-ramp` | The same walls entered down a 3 degree ramp around each loop | 46 | 53.4 / 53.1 | 69 | 0.0 / 802.9 | 0.0 / 434.2 | 0.029 | 0.004 | 0.013 | 581 |
| `holes` | Pilot drilling then helical bore milling | 62 | 51.0 / 50.9 | 93 | 0.0 / 413.1 | 0.0 / 125.1 | 0.014 | 0.004 | 0.010 | 583 |
| `drilling-given-order` | Six-hole given-order control with fixed final hole | 60 | 35.0 / 35.0 | 83 | – | – | 0.012 | 0.005 | 0.004 | 52 |
| `drilling-ordered` | Same six-hole pattern with bounded dynamics-aware 2-opt | 60 | 34.2 / 34.2 | 83 | – | – | 0.012 | 0.005 | 0.004 | 52 |
| `reaming-given-order` | Six holes drilled, then reamed in the order given | 44 | 87.2 / 87.2 | 66 | – | – | 0.010 | 0.005 | 0.007 | 52 |
| `reaming-ordered` | The same six holes reamed in their bounded shorter order | 44 | 86.7 / 86.7 | 66 | – | – | 0.011 | 0.006 | 0.007 | 52 |
| `drilling-multistart-baseline` | Nine-hole baseline 2-opt with fixed final hole | 90 | 52.3 / 52.2 | 113 | – | – | 0.010 | 0.006 | 0.005 | 53 |
| `drilling-multistart-nearest` | Same nine-hole pattern with bounded nearest-neighbour multi-start | 90 | 52.1 / 52.1 | 113 | – | – | 0.010 | 0.006 | 0.005 | 53 |
| `drilling-clearance-pecks` | Declared fixed explicit pecks, clearance travel with scene/stock checks | 38 | 18.6 / 18.6 | 61 | – | – | 0.019 | 0.007 | 0.003 | 60 |
| `drilling-r-plane-pecks` | Same fixed explicit pecks with proven R-plane travel | 37 | 17.5 / 17.5 | 60 | – | – | 0.019 | 0.007 | 0.003 | 60 |
| `drilling-decreasing-pecks` | Same R-plane pattern with caller-declared decreasing explicit pecks | 19 | 12.9 / 12.9 | 42 | – | – | 0.015 | 0.007 | 0.003 | 60 |
| `drilling-g98` | Declared fixed canned pecks, G98 clearance return with scene/stock checks | 44 | 10.9 / 10.9 | 27 | – | – | 0.019 | 0.008 | 0.005 | 60 |
| `drilling-g99` | Same fixed canned pecks with G99 and proven R-plane travel | 44 | 10.7 / 10.7 | 28 | – | – | 0.019 | 0.008 | 0.005 | 60 |
| `reaming` | Drill then ream two holes | 16 | 28.7 / 28.7 | 46 | – | – | 0.011 | 0.006 | 0.004 | 53 |
| `reaming-clearance-travel` | The same two holes reamed from the clearance height, travelling between them at it (no R plane) | 14 | 30.9 / 30.9 | 45 | – | – | 0.010 | 0.006 | 0.003 | 53 |
| `tapping` | Drill then rigid-tap two holes | 18 | 14.8 / 14.8 | 49 | – | – | 0.011 | 0.007 | 0.004 | 53 |
| `tapping-clearance-travel` | The same two holes tapped under a 30 mm clearance height, travelling between them at it | 18 | 19.8 / 19.8 | 49 | – | – | 0.012 | 0.007 | 0.004 | 52 |
| `tapping-r-plane-travel` | The same, travelling between the holes at the R plane (checked against the stock) | 16 | 19.2 / 19.2 | 47 | – | – | 0.013 | 0.007 | 0.004 | 52 |
| `tapping-peck` | The two holes tapped in 2 mm pecks, each a whole stroke from the R plane | 26 | 18.1 / 18.1 | 57 | – | – | 0.013 | 0.007 | 0.004 | 52 |
| `thread-milling` | Bore then thread-mill M14 x 1.5 | 35 | 47.7 / 47.7 | 66 | – | – | 0.217 | 0.005 | 0.009 | 54 |
| `thread-milling-full-profile` | The same thread with a full-profile thread mill: one turn of one pitch a pass | 31 | 33.1 / 33.1 | 62 | – | – | 0.039 | 0.006 | 0.008 | 55 |
| `bore-spiral` | The thread-milling job's 12 mm bore on the spiral path (two rings a layer) | 31 | 44.9 / 44.8 | 62 | – | – | 0.218 | 0.005 | 0.009 | 54 |
| `bore-spiral-finish` | The same bore on the spiral path with a 0.2 mm finishing circle | 34 | 47.0 / 46.9 | 65 | – | – | 0.225 | 0.005 | 0.010 | 54 |
| `holes-bore-spiral` | The holes job with its bores on the spiral path | 54 | 45.4 / 45.3 | 85 | – | – | 0.013 | 0.003 | 0.010 | 583 |
| `trochoidal-slot` | Straight trochoidal slot | 1062 | 137.5 / 127.1 | 1085 | 0.0 / 407.8 | 0.0 / 53.7 | 0.038 | 0.003 | 0.340 | 52 |
| `trochoidal-slot-over-rough` | Straight trochoidal slot over a narrower rough on its centreline | 3366 | 200.1 / 169.1 | 3397 | 0.0 / 407.8 | 0.0 / 53.7 | 0.573 | 0.003 | 0.795 | 56 |
| `chamfer` | Chamfer the top edges of an annulus | 60 | 70.4 / 70.3 | 91 | 0.0 / 719.2 | 0.0 / 343.4 | 0.018 | 0.005 | 0.010 | 582 |
| `chamfer-feed-height` | The same chamfer entered by rapid to 0.5 mm above the stock, then feed (feed_z_mm) | 64 | 69.5 / 69.4 | 95 | 0.0 / 675.7 | 0.0 / 343.4 | 0.018 | 0.004 | 0.010 | 582 |
| `trace` | Engrave a rectangle and a hook | 28 | 15.8 / 15.8 | 51 | – | – | 0.010 | 0.004 | 0.004 | 50 |
| `trace-ramp` | The same engraving, the rectangle entered down a 3 degree ramp around it | 28 | 17.5 / 17.5 | 59 | – | – | 0.010 | 0.004 | 0.004 | 50 |
| `trace-mondrian` | Engrave a 40 mm panel with the perfect Mondrian partition (42 rectangles) | 213 | 137.8 / 137.8 | 236 | – | – | 0.173 | 0.009 | 0.011 | 60 |
| `vcarve` | V-carve an L-shaped letter | 639 | 16.6 / 16.6 | 662 | – | – | 0.582 | 0.021 | 0.029 | 56 |
| `vcarve-flat-bottom` | Flat-bottom V-carve of a plaque: an end mill for the middle, the V bit for the border and corners | 88 | 104.4 / 104.4 | 119 | – | – | 0.140 | 0.006 | 0.006 | 56 |
| `wrap-engrave` | Engrave a 40 mm Mondrian panel round a 60 mm bar | 831 | 201.6 / 201.6 | 289 | – | – | 1.625 | 1.459 | 0.126 | 67 |
| `wrap-pocket-radial` | Pocket round a 40 mm bar, its walls finished along radii off centre | 193 | 28.8 / 28.8 | 96 | – | – | 0.728 | 0.268 | 0.035 | 60 |
| `rotary-square-bar` | Rough a square bar round from square stock, then finish it in one helix | 7681 | 870.2 / 852.3 | 7557 | – | – | 17.224 | 0.267 | 3.405 | 77 |
| `flat` | Flat areas of a stepped part | 197 | 40.4 / 38.9 | 224 | 0.0 / 103.1 | 0.0 / 48.0 | 0.162 | 0.156 | 0.047 | 584 |
| `flat-cad-walls` | CAD floor trims and final wall contours of a stepped part | 190 | 44.1 / 43.0 | 221 | 0.0 / 103.1 | 0.0 / 48.0 | 0.173 | 0.164 | 0.037 | 584 |
| `rough-parallel` | Rough then parallel ball finish a roof | 4394 | 1622.7 / 1601.7 | 4425 | 0.0 / 146.1 | 0.0 / 99.6 | 0.078 | 0.009 | 0.206 | 588 |
| `parallel` | Parallel finishing of a roof | 3404 | 175.3 / 155.3 | 3428 | 0.0 / 146.1 | 0.0 / 99.6 | 0.066 | 0.003 | 0.144 | 585 |
| `parallel-linked` | Parallel finishing of a roof, the rows linked along the part | 3404 | 175.3 / 155.3 | 3428 | 0.0 / 146.1 | 0.0 / 99.6 | 0.070 | 0.003 | 0.143 | 585 |
| `parallel-dome-arcs` | Parallel finishing of a dome and its floor, rows as arcs in their plane and linked | 2170 | 832.9 / 826.0 | 2195 | – | – | 1.042 | 0.207 | 0.219 | 607 |
| `parallel-turned-bar-along-x` | Parallel finishing of an arched bar lying at 35 degrees on a plate, rows along X | 16041 | 982.7 / 928.8 | 16065 | – | – | 0.557 | 0.168 | 0.716 | 89 |
| `parallel-turned-bar-auto` | The same bar and plate, the rows' direction chosen for the part | 15555 | 832.4 / 820.4 | 15578 | – | – | 0.693 | 0.328 | 0.712 | 88 |
| `spiral` | Spiral finishing of a roof | 2572 | 231.2 / 230.8 | 2595 | 0.0 / 149.9 | 0.0 / 79.0 | 0.051 | 0.014 | 0.116 | 589 |
| `radial` | Radial finishing of a roof | 765 | 118.0 / 116.9 | 788 | 1.1 / 162.7 | 0.0 / 67.3 | 0.033 | 0.014 | 0.035 | 586 |
| `project` | Project curves onto a roof | 186 | 18.2 / 18.0 | 209 | 5.0 / 170.8 | 0.0 / 30.9 | 0.018 | 0.013 | 0.010 | 585 |
| `morph` | Morph between two edges of a roof | 491 | 163.5 / 161.8 | 514 | 192.9 / 415.7 | 0.0 / 52.8 | 0.038 | 0.005 | 0.023 | 580 |
| `morph-even` | Morph up a roof's slope between paths that close in, spaced along the slope | 499 | 111.4 / 109.8 | 522 | 4.4 / 166.2 | 0.0 / 38.9 | 0.045 | 0.025 | 0.024 | 586 |
| `scallop` | Scallop finishing of a roof | 640 | 140.1 / 137.6 | 664 | 0.0 / 150.3 | 0.0 / 81.8 | 0.123 | 0.108 | 0.029 | 586 |
| `geodesic` | Geodesic finishing of a roof, rings from a point | 5338 | 131.2 / 128.1 | 5361 | 0.0 / 148.6 | 0.0 / 65.6 | 0.305 | 0.227 | 0.236 | 593 |
| `geodesic-boundary` | Geodesic finishing of a roof, inward from its boundary | 804 | 90.4 / 87.1 | 828 | 0.0 / 150.2 | 0.0 / 81.8 | 0.134 | 0.107 | 0.037 | 586 |
| `geodesic-dome-floor` | Geodesic finishing of a dome and the flat floor round it, rings from the dome's top | 33767 | 954.8 / 945.0 | 33790 | – | – | 5.220 | 4.455 | 1.496 | 655 |
| `geodesic-dome-floor-boundary` | Geodesic finishing of a dome and the flat floor round it, inward from the boundary | 16795 | 789.9 / 781.1 | 16818 | – | – | 3.293 | 2.596 | 0.762 | 628 |
| `pencil` | Pencil the inside corner of a stepped part | 101 | 10.1 / 10.0 | 124 | 34.1 / 55.7 | 0.0 / 4.7 | 0.345 | 0.324 | 0.006 | 593 |
| `pencil-rest` | Pencil the inside corner of a stepped part with a large ball, then the rest with a small one | 1225 | 70.9 / 65.8 | 1256 | 54.7 / 100.3 | 0.0 / 14.1 | 0.217 | 0.102 | 0.056 | 588 |
| `waterline` | Waterline finishing of a tapered island | 298 | 78.7 / 78.7 | 321 | 33.2 / 250.1 | 0.0 / 95.1 | 0.078 | 0.073 | 0.015 | 586 |
| `waterline-bull-cone` | Waterline finishing of a 45 degree cone with a bull-nose end mill | 692 | 417.2 / 417.2 | 3290 | – | – | 29.672 | 0.203 | 0.253 | 598 |
| `waterline-contained-bore` | Waterline finishing of a bore on a large plate, under a containment | 2228 | 75.5 / 75.5 | 2251 | – | – | 1.489 | 1.440 | 0.102 | 599 |
| `steep-and-shallow` | Steep-and-shallow finishing of a roof | 3021 | 365.0 / 353.5 | 3052 | 0.0 / 149.8 | 0.0 / 114.4 | 0.344 | 0.291 | 0.134 | 590 |
| `steep-and-shallow-dome` | Steep-and-shallow finishing of a dome, the two meeting on the 30 degree curve | 8688 | 1576.7 / 1558.6 | 8719 | – | – | 6.330 | 5.538 | 0.373 | 617 |
| `facing-large` | Face a 300 x 200 block 2 mm (production size) | 140 | 2153.3 / 2153.3 | 163 | – | – | 0.205 | 0.029 | 0.008 | 98 |
| `roughing-adaptive-large` | 3D adaptive roughing of a 420 x 300 mm plate with bosses (production size) | 7442 | 3602.0 / 3500.9 | 7496 | 87492.3 / 138793.0 | 0.0 / 17399.6 | 19.828 | 6.395 | 2.000 | 134 |
| `pocket-dense` | Pocket around a round island, 0.4 mm stepover, 0.25 mm stepdown | 10304 | 12328.7 / 12328.4 | 10327 | 3.8 / 536.3 | 0.0 / 489.6 | 0.526 | 0.006 | 0.468 | 71 |
| `pocket-dense-rows-by-area` | The dense pocket with its rows cut area by area | 8128 | 7614.1 / 7613.8 | 8151 | 3.8 / 536.3 | 0.0 / 489.6 | 0.425 | 0.006 | 0.368 | 68 |
| `parallel-dense` | Parallel finishing of a roof, 0.1 mm stepover | 13403 | 790.4 / 721.7 | 13427 | 0.0 / 143.9 | 0.0 / 101.0 | 0.252 | 0.005 | 0.578 | 601 |
| `spiral-dense` | Spiral finishing of a roof, 0.15 mm stepover | 12872 | 1154.3 / 1152.2 | 12895 | 0.0 / 144.2 | 0.0 / 86.6 | 0.206 | 0.016 | 0.583 | 605 |
| `scallop-dense` | Scallop finishing of a roof, 0.15 mm stepover | 2445 | 642.5 / 636.8 | 2469 | 0.0 / 143.8 | 0.0 / 85.6 | 1.094 | 1.033 | 0.107 | 589 |
| `waterline-dense` | Waterline finishing of a tapered island, 0.1 mm stepdown | 2367 | 351.0 / 350.4 | 2390 | 33.2 / 244.6 | 0.0 / 102.2 | 0.505 | 0.466 | 0.104 | 590 |
| `plasma` | Plasma-cut a plate with holes and a nested washer | 64 | 26.3 / 25.4 | 268 | – | – | 0.028 | 0.016 | 0.019 | 69 |
| `plasma-nest-given` | Eight nested plates cut in the order listed, which crosses the sheet again and again | 208 | 59.7 / 55.8 | 307 | – | – | 0.030 | 0.016 | 0.040 | 69 |
| `plasma-nest-nearest` | The same nest, the nearest part next (the default order) | 208 | 56.5 / 52.6 | 307 | – | – | 0.030 | 0.016 | 0.040 | 69 |
| `plasma-nest-spread-heat` | The same nest with the heat spread: the nearest part at least 80 mm from the last | 208 | 59.4 / 55.5 | 307 | – | – | 0.031 | 0.016 | 0.041 | 69 |
| `plasma-common-line` | Plasma-cut a row of four flush rectangles with common lines | 34 | 18.3 / 18.0 | 73 | – | – | 0.022 | 0.014 | 0.006 | 68 |
| `plasma-edge-starts` | Two squares with a sheet-edge start and an ordinary pierce, posted for WinCNC | 26 | 8.3 / 7.6 | 46 | – | – | 0.021 | 0.014 | 0.008 | 69 |
| `plasma-bevel` | A plate with a 30 degree V bevel all round, its four corners turned in loops, on tri-dexel stock | 38 | 15.5 / 15.5 | 329 | – | – | 0.198 | 0.006 | 0.289 | 59 |
| `lathe-shaft` | Face, rough and finish a stepped shaft | 52 | 110.3 / 110.3 | 78 | 0.9 / 194.2 | 0.0 / 0.0 | 0.042 | 0.005 | 0.007 | 59 |
| `lathe-shaft-near-net` | Face, rough and finish the stepped shaft from a blank 2 mm over size | 42 | 73.3 / 73.3 | 68 | 0.9 / 194.2 | 0.0 / 0.0 | 0.039 | 0.005 | 0.006 | 59 |
| `lathe-shaft-face-finish` | Same stepped shaft with a reserved face finish pass and separate rough and finish feeds | 52 | 107.8 / 107.8 | 78 | 0.9 / 194.2 | 0.0 / 0.0 | 0.044 | 0.005 | 0.007 | 59 |
| `lathe-groove` | Rough, groove and part off a shaft | 69 | 133.1 / 133.1 | 101 | 857.3 / 1386.6 | 0.0 / 0.0 | 0.022 | 0.005 | 0.008 | 59 |
| `lathe-part-chamfer` | Stepped shaft with a 1 mm back chamfer and a reduced parting feed near the axis | 71 | 145.6 / 145.6 | 103 | 821.6 / 1380.8 | 0.0 / 0.0 | 0.022 | 0.005 | 0.008 | 59 |
| `lathe-thread` | Turn and single-point thread M30 x 2 | 83 | 123.2 / 123.2 | 116 | 0.9 / 194.2 | 0.0 / 0.0 | 0.048 | 0.005 | 0.009 | 59 |
| `lathe-thread-two-start` | Turn and single-point thread M30 x 2 with two starts (lead 4 mm) | 111 | 129.8 / 129.8 | 144 | 0.9 / 194.2 | 0.0 / 0.0 | 0.052 | 0.005 | 0.012 | 59 |
| `lathe-thread-alternating` | Turn and single-point thread M30 x 2, infeeding down both flanks in turn | 83 | 123.2 / 123.2 | 116 | 0.9 / 194.2 | 0.0 / 0.0 | 0.047 | 0.005 | 0.009 | 59 |
| `lathe-thread-taper` | Turn a cone and single-point thread it along the taper, pitch 2 mm | 85 | 121.2 / 121.2 | 118 | 0.9 / 194.2 | 0.0 / 0.0 | 0.060 | 0.005 | 0.010 | 59 |
| `lathe-bore` | Drill on the axis, rough and finish bore | 29 | 63.8 / 63.8 | 62 | 9596.7 / 10035.8 | 0.0 / 0.0 | 0.014 | 0.005 | 0.005 | 59 |
| `lathe-bore-variable-pecks` | Same bore with decreasing pecks and a through-tool chip-breaking lift | 25 | 62.0 / 61.9 | 58 | 9596.7 / 10035.8 | 0.0 / 0.0 | 0.014 | 0.006 | 0.004 | 59 |
| `lathe-wide-groove-plunge` | Wide groove with overlapping radial plunges | 33 | 78.5 / 78.5 | 58 | 0.0 / 371.4 | 0.0 / 0.0 | 0.019 | 0.017 | 0.004 | 58 |
| `lathe-wide-groove-turn` | Same wide groove with axial cuts by a groove-turning blade | 14 | 34.0 / 34.0 | 39 | 0.0 / 371.4 | 0.0 / 0.0 | 0.015 | 0.012 | 0.003 | 58 |
| `lathe-face-groove` | Face and cut a face groove | 25 | 56.8 / 56.8 | 57 | 3122.0 / 3254.7 | 0.0 / 0.0 | 0.018 | 0.009 | 0.004 | 58 |
| `lathe-second-chucking` | Second chucking of a stepped shaft: turned around, held on its finished diameter, on the stock the first left | 36 | 57.6 / 57.6 | 62 | 2.1 / 313.3 | 0.0 / 0.0 | 0.033 | 0.005 | 0.006 | 59 |
| `swarf-twisted` | A twisted wall cut with the side of an end mill whose axis follows it, on tri-dexel stock | 70 | 11.1 / 11.1 | 278 | – | – | 0.543 | 0.305 | 0.156 | 59 |
| `swarf-upright` | The same operation round an upright boss, where the axis never turns | 365 | 16.7 / 16.7 | 388 | – | – | 0.792 | 0.784 | 0.017 | 48 |
| `lathe-bar-over-size` | First chucking from a bar well over the largest diameter: the finish feeds out up the wall roughing left | 57 | 121.2 / 121.2 | 83 | 21832.2 / 22373.6 | 0.0 / 0.0 | 0.045 | 0.005 | 0.007 | 59 |
| `multiaxis-dome` | Constant-stepover passes over a dome with a ball leading 15 degrees | 970 | 108.0 / 108.0 | 7235 | – | – | 0.705 | 0.201 | 4.757 | 60 |
| `multiaxis-blade` | Rows by scallop height along a twisted blade side with a leading bull-nose cutter, its axis smoothed | 387 | 83.7 / 83.7 | 3819 | – | – | 23.741 | 0.187 | 2.172 | 62 |
| `multiaxis-cavity` | A trench floor under a high wall the tool leans away from to keep its holder clear | 151 | 22.5 / 21.3 | 241 | – | – | 0.451 | 0.327 | 0.103 | 56 |
| `multiaxis-groove` | A ring engraved in a dome with a V-bit standing square to it | 156 | 6.4 / 6.4 | 391 | – | – | 1.128 | 0.282 | 0.235 | 79 |
| `mill-turn-shaft` | A shaft turned, cross drilled and flatted with live tools, and finished, on one stock | 72 | 118.1 / 118.1 | 122 | – | – | 0.185 | 0.019 | 0.106 | 72 |
| `mill-turn-hexagon` | A hexagon on the end of a shaft, milled by C and X together | 444 | 140.0 / 140.0 | 482 | – | – | 1.106 | 0.017 | 0.994 | 72 |

## Lathe rub checks

While a lathe move cuts, every part of the tool but its cutting face (the insert's body, the holder,
the bar) is held to the stock as it is at each instant. This is the time those checks take: finding
the stock each cutting step meets, recording what its face clears inside a stock bin, and the check
itself, measured inside the planner on the same operations planned again without the stream.

| Workload | Planning ms | Rub checks ms | Share of planning |
|---|---:|---:|---:|
| `lathe-shaft` | 33.12 | 22.33 | 67.4% |
| `lathe-shaft-near-net` | 31.68 | 21.65 | 68.3% |
| `lathe-shaft-face-finish` | 33.08 | 22.30 | 67.4% |
| `lathe-groove` | 9.72 | 3.59 | 37.0% |
| `lathe-part-chamfer` | 10.24 | 3.92 | 38.3% |
| `lathe-thread` | 36.86 | 23.63 | 64.1% |
| `lathe-thread-two-start` | 40.38 | 25.11 | 62.2% |
| `lathe-thread-alternating` | 37.00 | 23.72 | 64.1% |
| `lathe-thread-taper` | 47.65 | 29.29 | 61.5% |
| `lathe-bore` | 3.04 | 1.07 | 35.2% |
| `lathe-bore-variable-pecks` | 2.95 | 1.02 | 34.6% |
| `lathe-wide-groove-plunge` | 5.71 | 1.20 | 21.0% |
| `lathe-wide-groove-turn` | 2.43 | 0.68 | 28.1% |
| `lathe-face-groove` | 3.54 | 1.17 | 33.0% |
| `lathe-second-chucking` | 24.30 | 15.56 | 64.0% |
| `lathe-bar-over-size` | 34.01 | 22.70 | 66.7% |
