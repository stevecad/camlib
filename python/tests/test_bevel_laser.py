"""A laser on a tilting head (#19): V, land and K bevels planned with a kerf, a feed and a power for each pass, posted
for LinuxCNC and for SINUMERIK 840D sl, and read here again by readers of the test's own. What the words say is held to
the finished edge by its definition, and the sheet is cut by the program as it was read back."""

from functools import lru_cache
import math
from pathlib import Path
import re
import sys
import unittest

import camlib
from camlib import Bevel, BevelCut, BevelOn
from camlib.motion import BeamStart, Motion
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.post import ToolSetting
from camlib.simulation import Simulation, VerificationUpdate
import test_bevel
from test_bevel import changed, heads, nozzle_axis, once, settings, shared, words_of

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "examples"))
try:
    import siemens840d_bevel_laser_post as sinumerik
finally:
    sys.path.pop(0)

THICKNESS = 10
COS30, TAN30 = math.cos(math.radians(30)), math.tan(math.radians(30))
# What the beam keeps from a finished face beside half its kerf, square to it.
KEPT = 0.005
UPRIGHT, AT30, AT45 = 0.4, 0.6, 0.8
KERFS = {0: UPRIGHT, 30: AT30, 45: AT45}


def head(**changes):
    values = dict(
        kerf_width=UPRIGHT,
        leaning_kerfs={30: AT30, 45: AT45},
        nozzle_diameter=4,
        nozzle_length=40,
        body_diameter=16,
        body_length=60,
        power_range_percent=(10, 100),
        feed_range_mm_min=(200, 6000),
    )
    return camlib.LaserHead("laser", **(values | changes))


def region(outer, holes=()):
    return PlanarRegion("plate", (Component(outer, tuple(holes)),), 0)


def cut(parts, bevels, **changes):
    values = dict(
        feed_mm_min=1500,
        power_percent=60,
        cut_height_mm=4,
        pierce_height_mm=6,
        travel_height_mm=25,
        plunge_mm_min=500,
        torch_clearance_mm=1,
        pierce_delay_s=0.5,
        lead_in=camlib.Lead(1, 2),
        lead_out=camlib.Lead(0, 0),
        pierce_clearance_mm=0.5,
        tool_number=1,
        length_register=1,
    )
    return BevelCut("bevel", head(), parts, bevels=bevels, **(values | changes))


# Lines and arcs: 12 mm about the line from (39, 40) to (51, 40).
SHEET = ((0, 0, 0), (90, 80, THICKNESS))


def stadium():
    return region(Boundary(((39, 28, 0), (51, 28, 1), (51, 52, 0), (39, 52, 1))))


def beyond_stadium(x, y):
    return math.hypot(x - min(51, max(39, x)), y - 40) - 12


# For each shape its bevel, the order of its passes, and by the beam's tilt the power each is cut at and its face
# carried on through the sheet: how far outside the drawing it is at a height.
SHAPES = {
    "v": (Bevel.v(30, drawn="top", feed_mm_min=900, power_percent=90), (), {30: (90, lambda z: (10 - z) * TAN30)}),
    "land": (
        Bevel.y_top(30, land_mm=3, drawn="land", feed_mm_min=900, power_percent=90),
        ("top", "land"),
        {30: (90, lambda z: (3 - z) * TAN30), 0: (60, lambda z: 0)},
    ),
    "k": (
        Bevel.k(
            30,
            45,
            top_depth_mm=4,
            land_mm=2,
            drawn="land",
            feed_mm_min=700,
            power_percent=90,
            bottom_feed_mm_min=500,
            bottom_power_percent=100,
        ),
        ("top", "bottom", "land"),
        {30: (90, lambda z: (6 - z) * TAN30), 45: (100, lambda z: z - 4), 0: (60, lambda z: 0)},
    ),
}


def rectangle(**changes):
    """40 x 24 mm, a V along y = 16 and y = 40 at 90 % and the other two sides straight at 60 %, in one firing. It
    begins on a bevel, the longest cut (the straight ones run 6 mm past each corner)."""
    parts = region(Boundary.polygon(((16, 16), (56, 16), (56, 40), (16, 40))))
    bevel = Bevel.v(30, drawn="top", feed_mm_min=900, power_percent=90)
    return cut(parts, (BevelOn.edges([(36, 16), (36, 40)], bevel),), **changes)


def countersunk():
    """A hole with a land and a bevel, whose slug falls: its second pass is fired where nothing is left to pierce."""
    parts = region(Boundary.polygon(((20, 20), (110, 20), (110, 100), (20, 100))), [Boundary.circle((65, 60), 20)])
    bevel = Bevel.y_top(30, land_mm=3, drawn="land", feed_mm_min=900, power_percent=90)
    return cut(parts, (BevelOn.holes(bevel),), pass_order=("land", "top"), slug="falls")


def planned(name):
    """(the operation, the sheet it is cut from)."""
    if name in SHAPES:
        bevel, order, _ = SHAPES[name]
        return cut(stadium(), (BevelOn.all(bevel),), pass_order=order), SHEET
    if name == "slug falls":
        return countersunk(), ((0, 0, 0), (130, 120, THICKNESS))
    if name.startswith("upright"):
        followed = "all" if name == "upright followed" else "off"
        return cut(rectangle().parts, test_bevel.upright(), height_control=followed), ((0, 0, 0), (72, 56, THICKNESS))
    heights = {"mixed": "off", "straight": "straight", "all": "all"}
    return rectangle(height_control=heights[name]), ((0, 0, 0), (72, 56, THICKNESS))


CHECKS = camlib.StreamChecks(stock_contact=camlib.StockContactOptions())


@lru_cache(maxsize=None)
def programs(control, name, cell=2.0):
    """The planned program of a cut on a control's machine, once for all that post it."""
    operation, box = planned(name)
    kinematics = MACHINES[control][0]
    j = shared(operation, kinematics, box, (0, 0, 35), cell=cell, verification=CHECKS if cell < 1 else None)
    return j, tuple(j.programs())


def setting():
    return ToolSetting.for_tool(head(), number=1, length_register=1)


# LinuxCNC.

BRIDGE = heads.five_axis_kins(150.0, c_rate_deg_min=20000, b_rate_deg_min=20000, b_travel_deg=(-60, 60))


def linuxcnc(**change):
    values = dict(
        decimals=4,
        axis_tolerance_deg=0.05,
        inverse_time_decimals=4,
        kinematics_words=("M428", "M429"),
        tool_length_wired=True,
        w_at_zero=True,
        blend_mm=0.002,
        beam_off_when_stopped=True,
        gas=("M64 P1", "M65 P1"),
        gas_flow_s=0.3,
    )
    return heads.linuxcnc_laser_machine(
        "laser table",
        setting(),
        BRIDGE,
        heads.linuxcnc_laser_words(**(values | change)),
        dwell_max_s=60,
        power_output=0,
        power_at_full=10,
        power_delay_s=0.001,
        planes=("xy",),
        helices=False,
        tool_change_position_mode="preserve_tip",
        **settings(),
    )


def read_linuxcnc(text):
    """The test's own reading of a LinuxCNC program: the fed blocks with the beam on, ``(from, to, power)`` with the
    nozzle and its axis at each end's joints, and each firing as ``(power, gas flowing, seconds of pierce)``."""
    at, beam, gas, flowed, power, due = {}, False, False, 0.0, None, None
    fed, fired = [], []
    for line in text.splitlines():
        code = line.split()[0]
        if line in ("M428", "M429"):
            at = {k: at.get(k) for k in "CB"}
        elif line in ("M64 P1", "M65 P1"):
            gas, flowed = line == "M64 P1", 0.0
        elif code == "G4":
            if beam:
                fired[-1][2] += words_of(line)["P"]
            else:
                flowed += words_of(line)["P"]
        elif code in ("M67", "M68"):
            w = words_of(line)
            assert w["E"] == 0
            # At once, or from the next move on.
            power, due = (10 * w["Q"], None) if code == "M68" else (power, 10 * w["Q"])
        elif line == "M3 S1":
            beam = True
            fired.append([power, gas and flowed >= 0.3, 0.0])
        elif line == "M5":
            beam = False
        elif code in ("G0", "G1"):
            before = dict(at)
            at.update({k: v for k, v in words_of(line).items() if k in "XYZCB"})
            if due is not None:
                power, due = due, None
            assert not (beam and code == "G0")
            if beam:
                assert gas
                fed.append((before, dict(at), power))
    return fed, fired


# SINUMERIK.

FORK = camlib.Kinematics(
    (
        camlib.RotaryJoint("C", "head", (0, 0, 1), (0, 0, 150), 20000, travel_deg=(-720, 720)),
        camlib.RotaryJoint("B", "head", (0, 1, 0), (0, 0, 150), 20000, travel_deg=(-60, 60)),
    )
)
CLEARANCE = dict(height_sensor_max_tilt_deg=5, direction_axes=("DX", "DY", "DZ"))


def siemens_words(**change):
    values = dict(
        decimals=4,
        axis_tolerance_deg=0.05,
        inverse_time_max=99999.0,
        inverse_time_decimals=3,
        orientation=dict(law="joints", md21104=True, md21180=0, pole_limit_deg=0, oriaxesfr=True),
        smoothing=dict(ctol_mm=0.002, otol_deg=0.01, contour_and_orientation=True),
        beam_output=1,
        power_output=1,
        power_at_full_mv=10000,
        beam_off_when_stopped=True,
        gas=("$A_OUT[2]=1", "$A_OUT[2]=0"),
        gas_flow_s=0.3,
    )
    return sinumerik.laser_words(FORK, **(values | change))


def siemens(**change):
    return sinumerik.laser_machine(
        "laser table",
        setting(),
        FORK,
        siemens_words(**change),
        tool_change="m6",
        planes=("xy",),
        helices=False,
        tool_change_position_mode="preserve_tip",
        **settings(),
    )


def fork_axis(c, b):
    """The nozzle's axis: +Z turned by B about +Y, then by C about +Z."""
    b, c = math.radians(b), math.radians(c)
    return (math.sin(b) * math.cos(c), math.sin(b) * math.sin(c), math.cos(b))


def read_siemens(text):
    """The test's own reading of a SINUMERIK program, as :func:`read_linuxcnc`'s."""
    at, beam, gas, flowed, power, due = {}, False, False, 0.0, None, None
    fed, fired = [], []
    smooth, stopped = False, False
    for line in text.splitlines():
        code = line.split()[0]
        output = re.fullmatch(r"\$A_OUT\[([12])\]=([01])", line)
        analog = re.fullmatch(r"(WHEN TRUE DO )?\$A_OUTA\[1\]=([0-9.]+)", line)
        if line in ("TRAORI", "TRAFOOF"):
            at = {k: at.get(k) for k in "CB"}
        elif output and output[1] == "2":
            gas, flowed = output[2] == "1", 0.0
        elif output and output[2] == "1":
            # The head stands: every block so far ended in exact stop.
            assert not smooth
            beam = True
            fired.append([power, gas and flowed >= 0.3, 0.0])
        elif output:
            assert stopped or not beam
            beam = False
        elif analog:
            power, due = (power, float(analog[2]) / 100) if analog[1] else (float(analog[2]) / 100, None)
        elif code == "G4":
            seconds = words_of(line)["F"]
            if beam:
                fired[-1][2] += seconds
            else:
                flowed += seconds
        elif line in ("G60", "G642"):
            smooth = line == "G642"
        elif code in ("G0", "G1") and "SUPA" not in line:
            before = dict(at)
            at.update({k: float(v) for k, v in re.findall(r"([XYZCB])=?(-?[0-9.]+)", line)})
            if due is not None:
                power, due = due, None
            if beam:
                assert gas and smooth and code == "G1"
                fed.append((before, dict(at), power))
        stopped = line == "STOPRE"
    return fed, fired


MACHINES = {
    "linuxcnc": (BRIDGE, linuxcnc, heads.post_linuxcnc_laser_bevel, read_linuxcnc, nozzle_axis),
    "siemens": (FORK, siemens, sinumerik.post_siemens_laser_bevel, read_siemens, fork_axis),
}
POSTS = {
    "linuxcnc": (heads.LinuxCNCLaserBevelPost, heads.LinuxCNCLaserBevelDecoder),
    "siemens": (sinumerik.Siemens840DLaserBevelPost, sinumerik.Siemens840DLaserBevelDecoder),
}


def beams(control, fed, places=5):
    """The beam along every fed block: ``(nozzle, axis, power)``, the words linear between the block's ends."""
    axis = MACHINES[control][4]
    for a, b, power in fed:
        for k in range(places):
            s = k / (places - 1)
            p = {w: a[w] + s * (b[w] - a[w]) for w in "XYZCB"}
            yield (p["X"], p["Y"], p["Z"]), axis(p["C"], p["B"]), power


def foot(nozzle, axis, z):
    run = (nozzle[2] - z) / axis[2]
    return nozzle[0] - run * axis[0], nozzle[1] - run * axis[1]


def second(word):
    """An edit that drops the second line that is ``word``."""
    seen = []

    def edit(line):
        if line == word:
            seen.append(line)
        return None if line == word and len(seen) == 2 else line

    edit.seen = seen
    return edit


class Declaration(unittest.TestCase):
    def test_what_a_head_and_a_bevel_say(self):
        shape = dict(head().cutter.shape)
        self.assertEqual(
            shape["leaning"], [dict(angle_deg=30, kerf_width_mm=0.6), dict(angle_deg=45, kerf_width_mm=0.8)]
        )
        self.assertEqual(dict(head(leaning_kerfs=()).cutter.shape), {"kind": "beam"})
        for wrong in ({0: 0.4}, {30: 0.6, 30.5: 0.7}, {30: 5}, {90: 0.6}):
            with self.subTest(wrong), self.assertRaisesRegex(ValueError, "leaning_kerfs"):
                head(leaning_kerfs=wrong)
        k = SHAPES["k"][0].to_dict()
        self.assertEqual((k["power_percent"], k["bottom_feed_mm_min"], k["bottom_power_percent"]), (90, 500, 100))
        with self.assertRaisesRegex(ValueError, "X or K bevel"):
            Bevel.v(30, drawn="top", feed_mm_min=900, bottom_feed_mm_min=500)
        made = rectangle(features=(camlib.CutFeature(((0, None),), power_percent=50, feed_mm_min=1000),)).to_dict()
        self.assertEqual(made["features"], [dict(loops=[dict(part=0)], power_percent=50, feed_mm_min=1000)])
        self.assertEqual(made["head_limits"]["power_percent"], [10, 100])
        self.assertNotIn("features", rectangle().to_dict())

    def test_what_a_machine_must_say(self):
        for change, says in (
            (dict(gas=("M64 P1", "M65 P2")), "gas is the pair"),
            (dict(gas=("M8", "M8")), "gas is the pair"),
            (dict(gas=None), "gas_flow_s"),
            (dict(height_output=2), "height_sensor_max_tilt_deg together"),
            (dict(height_output=1, height_sensor_max_tilt_deg=5), "on one output"),
            (dict(arc_ok=(0, 3)), "no arc"),
            (dict(beam_off_when_stopped=False), "stays on over one place"),
        ):
            with self.subTest(change), self.assertRaisesRegex(ValueError, says):
                linuxcnc(**change)
        for change, says in (
            (dict(smoothing=dict(ctol_mm=0.002, otol_deg=0.01)), "MD20480"),
            (dict(smoothing=dict(ctol_mm=0.002, otol_deg=0.05, contour_and_orientation=True)), "more than otol_deg"),
            (dict(gas=("$A_OUT[1]=1", "$A_OUT[1]=0")), "one output"),
            (dict(clearance=dict(height_sensor_max_tilt_deg=5)), "direction_axes"),
            (dict(power_at_full_mv=0), "power_at_full_mv"),
            (dict(beam_off_when_stopped=False), "stays on over one place"),
        ):
            with self.subTest(change), self.assertRaisesRegex(ValueError, says):
                siemens(**change)


class FinishedEdge(unittest.TestCase):
    """From the operation to the edge, by the words alone: every pass runs its own kerf off its own face, at its own
    power, on the lines and the arcs, and never nearer to the part."""

    def edge(self, control, name):
        _, machine, post, read, _ = MACHINES[control]
        done = post(programs(control, name)[1], machine())
        self.assertLess(done.report["max_tip_deviation_mm"], 0.01)
        self.assertLess(done.report["max_axis_deviation_deg"], 0.05)
        fed, fired = read(done.text)
        passes = SHAPES[name][2]
        order = [30] if name == "v" else [30, 0] if name == "land" else [30, 45, 0]
        self.assertEqual(fired, [[passes[t][0], True, 0.5] for t in order])
        nearest = {}
        for nozzle, axis, power in beams(control, fed):
            tilt = round(math.degrees(math.acos(min(1.0, axis[2]))))
            self.assertIn(tilt, passes)
            wanted, face = passes[tilt]
            self.assertAlmostEqual(power, wanted, places=6)
            for z in (0, 5, 10):
                x, y = foot(nozzle, axis, z)
                square = (beyond_stadium(x, y) - face(z)) * math.cos(math.radians(tilt))
                self.assertGreater(square, KERFS[tilt] / 2)
                where = "line" if 39 < x < 51 else "arc"
                key = (tilt, z, where)
                nearest[key] = min(nearest.get(key, math.inf), square)
        self.assertEqual(len(nearest), 6 * len(passes))
        for (tilt, z, where), square in nearest.items():
            self.assertAlmostEqual(square, KERFS[tilt] / 2 + KEPT, delta=0.005, msg=f"{tilt} {z} {where}")
        return done

    def test_a_v(self):
        for control in MACHINES:
            with self.subTest(control):
                self.edge(control, "v")

    def test_a_land(self):
        for control in MACHINES:
            with self.subTest(control):
                self.edge(control, "land")

    def test_a_k(self):
        for control in MACHINES:
            with self.subTest(control):
                self.edge(control, "k")

    def simulated(self, control, name, profile):
        """The program as it was read back, run on the sheet: nothing but the beam touches it, and the finished part
        stands where ``profile`` (how far outside the drawing, by height) says, on the rays along X past both arcs."""
        _, machine, post, _, _ = MACHINES[control]
        j, setups = programs(control, name, cell=0.5)
        done = post(setups, machine())
        config = j.compile().setups[0].simulation_options()
        options = {k: config[k] for k in ("tools", "stock", "revision", "sweep", "indexed", "verification")}
        moves = [e for e in done.setups[0]["events"] if isinstance(e, Motion)]
        with Simulation(**options, initial_position_mm=moves[0].curve.start) as sim:
            checked = [u.status for u in sim.run(moves) if isinstance(u, VerificationUpdate) and u.status is not None]
            state = sim.state.clone()
        self.assertEqual(set(checked), {"clear"})
        cells = state.grid["cells"]
        row = int(40 / (80 / cells[1]))
        y = (row + 0.5) * 80 / cells[1] - 40
        for k in range(cells[2]):
            z = (k + 0.5) * THICKNESS / cells[2]
            reach = math.sqrt((12 + profile(z)) ** 2 - y**2)
            possible, certain = state.ray("x", k * cells[1] + row)
            (most,) = [s for s in possible if s[0] < 45 < s[1]]
            (least,) = [s for s in certain if s[0] < 45 < s[1]]
            for side, edge, sign in ((0, 39 - reach, -1), (1, 51 + reach, 1)):
                # The program is within 0.01 mm of the plan; the rays are 0.5 mm apart.
                self.assertGreaterEqual((most[side] - edge) * sign, -0.012)
                self.assertLessEqual((least[side] - edge) * sign, 0.012)
                self.assertLess(abs(most[side] - edge), 0.6)
                self.assertLess(abs(least[side] - edge), 0.6)

    def test_the_sheet_a_v_is_cut_from(self):
        self.simulated("linuxcnc", "v", lambda z: (10 - z) * TAN30 + KEPT / COS30)

    def test_the_sheet_a_k_is_cut_from(self):
        # The innermost of the three faces at each height.
        self.simulated(
            "siemens",
            "k",
            lambda z: min(KEPT, (6 - z) * TAN30 + KEPT / COS30, z - 4 + KEPT * math.sqrt(2)),
        )


class OneFiring(unittest.TestCase):
    """A bevel and a straight edge cut one after the other with the beam on, each at its own power and kerf."""

    def test_the_power_changes_with_the_move(self):
        for control, (_, machine, post, read, _) in MACHINES.items():
            with self.subTest(control):
                fed, fired = read(post(programs(control, "mixed")[1], machine()).text)
                self.assertEqual(fired, [[90, True, 0.5]])
                powers = [p for _, _, p in fed]
                changes = [b for a, b in zip(powers, powers[1:]) if a != b]
                self.assertEqual(changes, [60, 90, 60, 90])
                nearest = {}
                for nozzle, axis, power in beams(control, fed):
                    tilt = math.degrees(math.acos(min(1.0, axis[2])))
                    x, y = foot(nozzle, axis, THICKNESS)
                    # Tilted, on the way to it or from it, the bevel's.
                    if tilt > 0.1:
                        self.assertEqual(power, 90)
                    if 29 < x < 43:
                        self.assertAlmostEqual(tilt, 30, delta=0.05)
                        nearest["bevel"] = min(nearest.get("bevel", math.inf), (abs(y - 28) - 12) * COS30)
                    if 24 < y < 32 and abs(x - 36) > 15:
                        self.assertEqual((round(tilt, 3), power), (0, 60))
                        nearest["straight"] = min(nearest.get("straight", math.inf), abs(x - 36) - 20)
                self.assertAlmostEqual(nearest["bevel"], AT30 / 2 + KEPT, delta=0.004)
                self.assertAlmostEqual(nearest["straight"], UPRIGHT / 2 + KEPT, delta=0.004)

    def test_a_sheet_that_leans_nowhere_is_cut_as_it_was_planned(self):
        switches = {"linuxcnc": ("M3 S1", "M5"), "siemens": ("$A_OUT[1]=1", "$A_OUT[1]=0")}
        for control, (_, machine, post, read, _) in MACHINES.items():
            with self.subTest(control):
                setups = programs(control, "upright")[1]
                plan = test_bevel.planned_path(setups[0][0])
                self.assertTrue(any(centre is not None for _, _, centre, _ in plan))
                done = post(setups, machine())
                path = test_bevel.upright_path(done.text, *switches[control])
                far = max(test_bevel.farthest(path, plan), test_bevel.farthest(plan, path))
                self.assertLess(far, 0.01)
                self.assertTrue(any(centre is not None for _, _, centre, _ in path))
                self.assertEqual(read(done.text)[1], [[60, True, 0.5]])

    def test_the_height_is_followed_all_round_a_sheet_that_leans_nowhere(self):
        lines = heads.post_linuxcnc_laser_bevel(
            programs("linuxcnc", "upright followed")[1], linuxcnc(height_output=2, height_sensor_max_tilt_deg=5)
        ).lines
        self.assertIn("M62 P2", lines)
        self.assertNotIn("M428", lines)
        # The clearance control moves the head by the transformation: it is on before that is.
        setups = programs("siemens", "upright followed")[1]
        done = sinumerik.post_siemens_laser_bevel(setups, siemens(clearance=CLEARANCE))
        self.assertLess(done.lines.index("TRAORI"), done.lines.index("CLC(3)"))
        self.assertIn("CLC_GAIN=1", done.lines)
        path = test_bevel.upright_path(done.text, "$A_OUT[1]=1", "$A_OUT[1]=0")
        plan = test_bevel.planned_path(setups[0][0])
        self.assertLess(max(test_bevel.farthest(path, plan), test_bevel.farthest(plan, path)), 0.01)

    def test_a_plasma_supply_is_told_what_it_cannot_do(self):
        words = heads.linuxcnc_words(
            decimals=4,
            axis_tolerance_deg=0.05,
            inverse_time_decimals=4,
            kinematics_words=("M428", "M429"),
            tool_length_wired=True,
            w_at_zero=True,
            blend_mm=0.002,
        )
        machine = heads.linuxcnc_machine(
            "table",
            setting(),
            BRIDGE,
            words,
            dwell_max_s=60,
            planes=("xy",),
            helices=False,
            tool_change_position_mode="preserve_tip",
            **settings(),
        )
        with self.assertRaisesRegex(ValueError, "takes none from the program"):
            heads.post_linuxcnc_bevel(programs("linuxcnc", "mixed")[1], machine)


class LinuxCNCWords(unittest.TestCase):
    def test_the_words_round_a_cut(self):
        done = heads.post_linuxcnc_laser_bevel(programs("linuxcnc", "k")[1], linuxcnc())
        lines = done.lines
        fire = [k for k, line in enumerate(lines) if line == "M3 S1"]
        self.assertEqual(len(fire), 3)
        for k, power in zip(fire, ("9", "10", "6")):
            self.assertEqual(lines[k - 3 : k + 2], ["M64 P1", "G4 P0.3", f"M68 E0 Q{power}", "M3 S1", "G4 P0.5"])
        # The header stops the beam too, and shuts what a stopped program leaves open.
        begin = lines.index("T1") if "T1" in lines else next(k for k, line in enumerate(lines) if line[:1] == "T")
        self.assertLess(lines.index("M5"), begin)
        self.assertLess(lines.index("M65 P1"), begin)
        for k in [k for k, line in enumerate(lines) if line == "M5"][1:]:
            self.assertEqual(lines[k + 1], "M65 P1")
        self.assertTrue(any("analog-out-00" in text for text in done.report["premises"]))
        cooled = heads.post_linuxcnc_laser_bevel(programs("linuxcnc", "v")[1], linuxcnc(gas=("M8", "M9"))).lines
        k = cooled.index("M3 S1")
        self.assertEqual(cooled[k - 3], "M8")
        self.assertEqual(cooled[cooled.index("M5", k) + 1], "M9")
        bare = heads.post_linuxcnc_laser_bevel(programs("linuxcnc", "v")[1], linuxcnc(gas=None, gas_flow_s=0.0))
        self.assertFalse([line for line in bare.lines if line.startswith(("M64", "M65"))])

    def test_one_wrong_word_is_refused(self):
        post, decoder = POSTS["linuxcnc"]
        for pattern, new, says in (
            ("^M64 P1$", None, "without its assist gas"),
            (r"^G4 P0\.3$", None, "not waited for"),
            ("^M68", None, "before its analog output"),
            ("^M68 E0 Q9$", "M68 E0 Q8", "beam event"),
            ("^M67 E0 Q6$", "M67 E0 Q7", "beam_power event"),
            ("^M67", "M68", "set at once only with the beam off"),
            ("^M65 P1$", None, "without its assist gas shut"),
            ("^M5$", None, "spindle_off"),
        ):
            edit = once(pattern, new)
            with self.subTest(pattern), self.assertRaisesRegex(ValueError, says):
                heads.post_setups(
                    programs("linuxcnc", "mixed")[1], linuxcnc(), post=changed(post, edit), decoder=decoder
                )
            self.assertTrue(edit.done, pattern)
        # After the cut, where the header has said the same before.
        for word, says in (("M5", "beam|rapid"), ("M65 P1", "gas")):
            edit = second(word)
            with self.subTest(second=word), self.assertRaisesRegex(ValueError, says):
                heads.post_setups(
                    programs("linuxcnc", "mixed")[1], linuxcnc(), post=changed(post, edit), decoder=decoder
                )
            self.assertEqual(len(edit.seen), 2, word)

    def test_the_height_follower_works_where_its_sensor_reads(self):
        machine = linuxcnc(height_output=2, height_sensor_max_tilt_deg=5)
        lines = heads.post_linuxcnc_laser_bevel(programs("linuxcnc", "straight")[1], machine).lines
        # In step with the motion over the two straight sides, and off at once
        # after the beam.
        self.assertEqual((lines.count("M62 P2"), lines.count("M63 P2")), (2, 2))
        stop = [k for k, line in enumerate(lines) if line == "M5"][1]
        self.assertEqual(lines[stop : stop + 3], ["M5", "M65 P1", "M65 P2"])
        self.assertLess(lines.index("M65 P2"), lines.index("M62 P2"))
        self.assertEqual(lines.count("M65 P2"), 2)
        with self.assertRaisesRegex(ValueError, r"tilted 30\.0 degrees.*height_sensor_max_tilt_deg"):
            heads.post_linuxcnc_laser_bevel(programs("linuxcnc", "all")[1], machine)
        with self.assertRaisesRegex(ValueError, "declares no height sensor"):
            heads.post_linuxcnc_laser_bevel(programs("linuxcnc", "straight")[1], linuxcnc())
        post, decoder = POSTS["linuxcnc"]
        for edit, says in (
            (once("^M65 P2$", None), "begins without its height follower off"),
            (second("M65 P2"), "rapid with the height follower on"),
        ):
            with self.subTest(says), self.assertRaisesRegex(ValueError, says):
                heads.post_setups(
                    programs("linuxcnc", "straight")[1], machine, post=changed(post, edit), decoder=decoder
                )

    def test_a_laser_starts_over_an_open_hole(self):
        for control, (_, machine, post, read, _) in MACHINES.items():
            with self.subTest(control):
                done = post(programs(control, "slug falls")[1], machine())
                _, fired = read(done.text)
                # The hole's land, its bevel where the slug has gone, and the outline: only plate is pierced.
                self.assertEqual(fired, [[60, True, 0.5], [90, True, 0], [60, True, 0.5]])
                started = [e for e in done.setups[0]["events"] if isinstance(e, BeamStart)]
                self.assertEqual([e.power_percent for e in started], [90])


class SiemensWords(unittest.TestCase):
    def test_the_words_round_a_cut(self):
        lines = sinumerik.post_siemens_laser_bevel(programs("siemens", "mixed")[1], siemens()).lines
        for word in ("$A_OUT[1]=0", "$A_OUT[2]=0", "CTOL=0.002", "OTOL=0.01", "G60"):
            self.assertIn(word, lines[:25])
        self.assertFalse({"M3", "M5", "M9"} & set(lines))
        k = lines.index("$A_OUT[1]=1")
        self.assertEqual(
            lines[k - 3 : k + 3],
            ["$A_OUT[2]=1", "G4 F0.3", "$A_OUTA[1]=9000", "$A_OUT[1]=1", "G642", "G4 F0.5"],
        )
        k = lines.index("STOPRE")
        self.assertEqual(lines[k : k + 4], ["STOPRE", "$A_OUT[1]=0", "G60", "$A_OUT[2]=0"])
        steps = [k for k, line in enumerate(lines) if line.startswith("WHEN TRUE DO")]
        self.assertEqual(len(steps), 4)
        for k in steps:
            self.assertTrue(lines[k + 1].startswith("G1 "))

    def test_one_wrong_word_is_refused(self):
        post, decoder = POSTS["siemens"]
        for pattern, new, says in (
            (r"^\$A_OUT\[2\]=1$", None, "without its assist gas"),
            (r"^G4 F0\.3$", None, "not waited for"),
            (r"^\$A_OUTA\[1\]=9000$", "$A_OUTA[1]=8000", "beam event"),
            (r"^WHEN TRUE DO \$A_OUTA\[1\]=6000$", "WHEN TRUE DO $A_OUTA[1]=7000", "cuts at 70 % power"),
            (r"^WHEN TRUE DO \$A_OUTA\[1\]=6000$", "$A_OUTA[1]=6000", "set at once with the beam on"),
            (r"^WHEN TRUE DO", None, "power here"),
            ("^G642$", None, "exact stop"),
            ("^STOPRE$", None, "come to its end"),
            ("^CTOL", None, "contour and orientation tolerance"),
        ):
            edit = once(pattern, new)
            with self.subTest(pattern, new=new), self.assertRaisesRegex(ValueError, says):
                sinumerik.post_setups(
                    programs("siemens", "mixed")[1], siemens(), post=changed(post, edit), decoder=decoder
                )
            self.assertTrue(edit.done, pattern)

    def test_the_clearance_control_is_let_go_by_its_gain(self):
        machine = siemens(clearance=CLEARANCE)
        lines = sinumerik.post_siemens_laser_bevel(programs("siemens", "straight")[1], machine).lines
        k = lines.index("G0 DX=0 DY=0 DZ=1")
        self.assertEqual(lines[k : k + 4], ["G0 DX=0 DY=0 DZ=1", "CLC_GAIN=0", "CLC(3)", "$A_OUT[2]=1"])
        # Held as it starts, and after each of the two straight sides.
        self.assertEqual((lines.count("CLC_GAIN=1"), lines.count("CLC_GAIN=0")), (2, 3))
        k = lines.index("STOPRE")
        self.assertEqual(lines[k + 4], "CLC(-1)")
        with self.assertRaisesRegex(ValueError, "height_sensor_max_tilt_deg"):
            sinumerik.post_siemens_laser_bevel(programs("siemens", "all")[1], machine)
        post, decoder = POSTS["siemens"]
        for pattern, says in (
            (r"^CLC\(-1\)$", "clearance control active"),
            (r"^CLC\(3\)$", "clearance control follow"),
        ):
            with self.subTest(pattern), self.assertRaisesRegex(ValueError, says):
                sinumerik.post_setups(
                    programs("siemens", "straight")[1],
                    machine,
                    post=changed(post, once(pattern, None)),
                    decoder=decoder,
                )


class WholeProgram(unittest.TestCase):
    """``Job.post_program``, as an application releases a program: planned, written, read back and run on the sheet."""

    def test_from_the_job_to_the_released_program(self):
        operation, box = planned("mixed")
        start = (0, 0, 35)
        for control, (kinematics, machine, _, read, _) in MACHINES.items():
            with self.subTest(control):
                index = kinematics.linear(start, (0, 0), head().gauge_length_mm)
                done, shown = test_bevel.WholeProgram.posted(
                    self, operation, kinematics, machine(), *POSTS[control], box, start, index
                )
                fed, fired = read(done.text)
                self.assertEqual(fired, [[90, True, 0.5]])
                # Every fed move with the beam on is shown at a line that cuts.
                lines = done.text.splitlines()
                cuts = [lines[k - 1] for k, motion in shown if motion["feed_mm_min"] is not None]
                # (A power that belongs to a move stands on the line before its G1.)
                self.assertTrue(all(line.startswith(("G1 ", "WHEN TRUE DO ")) for line in cuts))
                self.assertGreaterEqual(len(cuts), len(fed))
                # The V along y = 16 and y = 40, with the kerf of its own angle.
                state = self.sheet
                cells = state.grid["cells"]
                column = int(36 / (box[1][0] / cells[0]))
                for k in range(cells[2]):
                    z = (k + 0.5) * THICKNESS / cells[2]
                    out = (THICKNESS - z) * TAN30 + KEPT / COS30
                    possible, certain = state.ray("y", column * cells[2] + k)
                    (most,) = [s for s in possible if s[0] < 28 < s[1]]
                    (least,) = [s for s in certain if s[0] < 28 < s[1]]
                    for side, edge, sign in ((0, 16 - out, -1), (1, 40 + out, 1)):
                        self.assertGreaterEqual((most[side] - edge) * sign, -0.012)
                        self.assertLessEqual((least[side] - edge) * sign, 0.012)


if __name__ == "__main__":
    unittest.main()
