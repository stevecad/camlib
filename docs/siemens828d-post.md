# SINUMERIK 828D, 840D sl and ONE: three-axis milling

`examples/siemens828d_post.py` writes native SINUMERIK programs for a three-axis
mill. These controls read the language [`siemens808d_post.py`](siemens808d-post.md)
writes, so the module takes that machine, post and decoder and states only what
their own manuals say differently. A machine with rotary axes is posted by
[`siemens840d_rotary_post.py`](siemens-rotary-post.md).

| Mark | Document |
| --- | --- |
| PG | SINUMERIK 840D sl / 828D Fundamentals, Programming Manual, 03/2013, 6FC5398-1BP40-3BA1 ([Siemens](https://cache.industry.siemens.com/dl/files/554/74475554/att_56792/v1/PGsl_0313_en_en-US.pdf)) |
| PGA | SINUMERIK 840D sl / 828D Job Planning, Programming Manual, 03/2013, 6FC5398-2BP40-3BA1 ([Siemens](https://cache.industry.siemens.com/dl/files/038/70265038/att_80019/v1/PGAsl_0313_en_en-US.pdf)) |
| NC828 | SINUMERIK 828D NC programming, Programming Manual, 04/2026, A5E48764001B AL, software 5.25 |
| PGZ | SINUMERIK 840D sl/840D/840Di sl/810D Cycles, Programming Manual, 11/2006, 6FC5398-3BP20-0BA0 ([Siemens](https://cache.industry.siemens.com/dl/files/633/109443633/att_829767/v1/PGZ_1106_en.pdf)) |

Pages are the printed ones. PG, section 16.2, lists every word an 828D has, by
control version: all the words below are "Standard" on every milling version
there except `COMPOF`, which is an option there and "Standard" on the milling
versions of NC828 (p. 1146). The other words read the same in NC828.

```python
from camlib.motion import WorkFrame
from siemens828d_post import define_828d_machine, post_828d

machine = define_828d_machine(
    "My mill", tool_settings,
    tool_change="m6",                             # or "direct_t": the builder's choice
    coolant_codes={"off": "M9", "flood": "M8"},   # the builder's M functions
    compressor=False,                             # whether the control has NC block compression
    curve_policy="exact_ijk",
    work_to_machine=WorkFrame(origin_mm=known_work_offset), **declared)
for chunk in post_828d(program, machine):
    nc_file.write(chunk.text)
```

`define_840d_machine` does the same for an 840D sl, and
`define_machine(control="ONE")` for a SINUMERIK ONE.

## What differs from the 808D

| Topic | What is written | Source |
| --- | --- | --- |
| Rapids | `RTLION` at the start: "path axes are interpolated together", so `G0` runs along a line. `RTLIOF` would run each axis on its own, and which of them a control starts in is machine data | PG 186-189 |
| 5th and 6th work offset | `G58`, `G59` on 828D, "the commands G505 and G506 are therefore not available for SINUMERIK 828D"; `G505`, `G506` on 840D sl and ONE, where `G58` and `G59` replace parts of the programmable offset | PG 150-151, 330-331 |
| Block compression | `COMPOF` ends it. An 828D may not have it (an option in older software), so the machine says whether the control does (`compressor`): where it doesn't, the word isn't written and is refused when read | PG 458; NC828 1146; PGA 241-243 |
| Cutting edges | `D1` to `D8`: "Cutting edges 1 to 8 (with active TOOLMAN 12)" | PG 73-74 |
| Tool numbers | `T1` to `T32000`; with tool management the number is the magazine location that holds the tool | PG 55, 57-59 |
| End | `M30` | PG 360 |
| Rigid tapping | `CYCLE84` with parameter 14, `_PITA`, at 1: "Pitch in mm" (0 is the active measuring system in the older cycles), 15, `_TECHNO`, at 0: exact stop, feedforward and acceleration "as before cycle call", and 16, `_VARI`, at 0: one cut. The parameters after it are left out, which is their "compatibility" value | PGA 649-651; PGZ 56-62 |

The same on both, and from these manuals: `G710`/`G700` for lengths and feeds
(PG 165-166), circles with `I J` from the start point and full circles in one
block (PG 196-197), helices with `TURN=0` (PG 211-213), `G60` with
`G601`/`G602` (PG 305-307), `RNDM=0` (PG 250), `CFTCP` (PG 135-136), `T` then
`M6`, or `T` alone (PG 53-55), `D0` (PG 73). `CYCLE84` stops the spindle at
`POSS`, taps with G331, reverses out with G332 and restarts the spindle in the
direction `SDAC` gives (PGZ 59-60). The builder may set `_ZSD[7]=1`, which
reverses the sign of the pitch inside the cycle (PGZ 62): leave it at 0.

## What must be declared

As for the 808D: `tool_change`, `coolant_codes`, the poses after a tool change,
the stored offsets and, for tapping, `position_controlled_spindle` and
`tap_spindle_position_deg`. On an 828D also `compressor`. A `D` is read as a
cutting edge of its own tool, the usual setting: a control set for absolute `D`
numbers that don't belong to a `T` (machine data, PG 74) is not modelled.

## Not written

What the 808D profile leaves out: `G18`/`G19` working planes, `CR=`, `AC()`,
`CIP`, cutter compensation, a standalone dwell and the drilling cycles (holes are
explicit moves). Tool names (`T="DRILL"`) are not written either. No controller
has run these programs.

## Tests

`python/tests/test_siemens828d_post.py` posts a job for each control and reads it
twice: with the decoder, and with `python/tests/siemens828d_oracle.py`, a literal
reading of the words above that shares no code with the post or its decoder. It
also takes each word out of the start and puts the other control's words in, and
rewrites single parameters of `CYCLE84`: all are refused.
