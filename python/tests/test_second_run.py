"""A program is run again for the next part, with the axes and the turret where the last run left them.

Each post's text runs in a control written here from the words alone: it keeps where the axes stand, does what a block
says and nothing else, and leaves them there at the end. The second run must do over the part what the first did."""

from dataclasses import replace
import json
import math
from pathlib import Path
import re
import sys
from types import SimpleNamespace
import unittest

from camlib._buffers import native
from camlib.machine import Axis
from camlib.motion import Line, Motion, Program, Spindle, ToolChange, WorkFrame, WorkOffset
from camlib.multiaxis_post import RotaryGCodePost, post_setups
from camlib.post import GCodeDialect, GCodePost, Machine, NativeGCodeDecoder, PostEngine, RotarySetup, ToolSetting
import test_haas_lathe_post as haas_lathe
import test_probing as probing
from test_drill_cycles import example
from test_grbl_post import ROUTER
from test_machine import model
from test_rotary_posts import one_axis, lathe_or_mill, program as rotary_program, cutting, words as rotary_words
from test_simulation import tool
from test_tapping import posted_text
from test_turning_tool_change import machine as lathe_machine, posts as lathe_posts

# (It imports the 808D's post, which it is made from.)
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "examples"))
try:
    import siemens828d_post
finally:
    sys.path.pop(0)

START = (5.0, 0.0, 50.0)
OEM = dict(tool_change="M6", spindle_cw="M3", spindle_ccw="M4", spindle_off="M5", coolant_off="M9", flood="M8")
WORD = re.compile(r"([A-Z])([-+]?(?:\d+\.?\d*|\.\d+))")
# Blocks whose axis letters are the parameters of a setting.
SETTINGS = ("G52", "G100", "G92", "G92.1", "G50.1", "TRANS")
# The tool's gauge length: with its offset cancelled, a Z word is the gauge line's.
LENGTH = 60.0


def run(text, at, *, scale=1.0, origin=(0.0, 0.0, 0.0)):
    """The moves (from, to) a mill makes of a program with its axes at ``at`` (work coordinates, mm). A tool change
    moves nothing: the tool it asks for is in the spindle already."""
    at, path = tuple(at), []
    for line in text.splitlines():
        body = re.sub(r"\([^)]*\)|;.*", " ", line).strip()
        if not body or body.split()[0] in SETTINGS:
            continue
        given = {a: float(v) * scale for a, v in WORD.findall(body) if a in "XYZ"}
        if "G53" in body.split():
            given = {a: v - origin["XYZ".index(a)] for a, v in given.items()}
        if "G49" in body.split() and "Z" in given:
            given["Z"] -= LENGTH
        if given:
            end = tuple(given.get(a, p) for a, p in zip("XYZ", at))
            path.append((at, end))
            at = end
    return path


def down(path):
    return [(a, b) for a, b in path if b[2] < a[2] - 1e-9]


def holes(start=START, places=((5.0, 0.0), (40.0, 30.0))):
    """Two holes, the first straight below where the program starts, each as its moves."""
    t, z = tool(), start[2]
    events = [WorkOffset(1), ToolChange("t1", 1, 1, start), Spindle(6000)]
    at = start
    for x, y in places:
        for end, feed, kind in (
            ((x, y, z), None, "rapid"),
            ((x, y, 3.0), None, "rapid"),
            ((x, y, -4.0), 300, "plunge"),
            ((x, y, z), None, "rapid"),
        ):
            if end != at:
                events.append(Motion(len(events), "holes", "t1", Line(at, end), feed, kind))
                at = end
    events.append(Spindle(0))
    return Program("holes", "r1", (t,), start, tuple(events))


COMMON = dict(
    max_feed_mm_min=10000,
    max_spindle_rpm=30000,
    max_sweep_rad=math.tau,
    max_tool_number=99,
    max_length_register=99,
    tool_changes=True,
    flood=True,
    rapid_mm_min=6000,
    output_units="mm",
    decimals=3,
    tool_change_position_mode="table",
)
FULL = dict(planes=("xy", "xz", "yz"), arcs=True, helices=True, mist=True)


def without(names, **settings):
    return {k: v for k, v in settings.items() if k not in names}


def table(p, **settings):
    t = p.tools[0]
    return (ToolSetting.for_tool(t, number=1, length_register=1, position_after_mm=p.initial_position_mm, **settings),)


def controls(p):
    """(name, machine, post, decoder, work zero on the machine) of every mill post."""
    t, zero = table(p), WorkFrame()
    linuxcnc = dict(dialect=GCodeDialect.linuxcnc(dwell_max_s=1e5), **FULL)
    yield "default", Machine("mill", t, **linuxcnc, **COMMON), GCodePost, NativeGCodeDecoder, (0, 0, 0)
    kept = dict(COMMON, tool_change_position_mode="preserve_tip")
    yield "default, M6 in place", Machine("mill", t, **linuxcnc, **kept), GCodePost, NativeGCodeDecoder, (0, 0, 0)
    m = example("haas_ngc_post")
    haas = m.define_machine(
        "Haas",
        t,
        traverse_feed_mm_min=3000,
        coordinate_system="fanuc",
        h_t_agreement=True,
        g92_shift_mm=(0, 0, 0),
        rotation_scaling=False,
        work_to_machine=zero,
        **without(("max_tool_number", "max_length_register"), **COMMON),
    )
    yield "Haas NGC", haas, m.HaasNGCPost, m.HaasNGCDecoder, (0, 0, 0)
    m = example("fanuc_0imb_post")
    fanuc = m.define_machine(
        "FANUC",
        t,
        startup_units="mm",
        startup_standard_modes=True,
        g92_shift_mm=(0, 0, 0),
        m_codes=OEM,
        traverse_feed_mm_min=3000,
        work_to_machine=zero,
        **without(("max_tool_number", "max_length_register"), **COMMON),
    )
    yield "FANUC 0i-MB", fanuc, m.Fanuc0iMBPost, m.Fanuc0iMBDecoder, (0, 0, 0)
    m = example("centroid_post")
    centroid = m.define_machine("Centroid", t, traverse_feed_mm_min=3000, work_to_machine=zero, **FULL, **COMMON)
    yield "Centroid", centroid, m.CentroidPost, m.CentroidDecoder, (0, 0, 0)
    m = example("lnc_mill_post")
    lnc = m.define_machine(
        "LNC",
        t,
        startup_standard_modes=True,
        g92_shift_mm=(0, 0, 0),
        m_codes=OEM,
        arc_radius_tolerance_mm=0.002,
        traverse_feed_mm_min=3000,
        work_to_machine=zero,
        **dict(without(("max_length_register",), **COMMON), max_sweep_rad=math.pi),
    )
    yield "LNC", lnc, m.LNCMillPost, m.LNCMillDecoder, (0, 0, 0)
    m = example("siemens808d_post")
    siemens = m.define_machine(
        "808D",
        t,
        tool_change="m6",
        coolant_codes={"off": "M9", "flood": "M8"},
        work_to_machine=zero,
        **without(("max_tool_number", "max_length_register", "flood"), **COMMON),
    )
    yield "Siemens 808D", siemens, m.Siemens808DPost, m.Siemens808DDecoder, (0, 0, 0)
    m = siemens828d_post
    siemens = m.define_828d_machine(
        "828D",
        t,
        compressor=True,
        tool_change="m6",
        coolant_codes={"off": "M9", "flood": "M8"},
        work_to_machine=zero,
        **without(("max_tool_number", "max_length_register", "flood"), **COMMON),
    )
    yield "Siemens 828D", siemens, m.Siemens828DPost, m.Siemens828DDecoder, (0, 0, 0)
    m = example("siemens808d_iso_post")
    iso = m.define_machine(
        "808D ISO",
        t,
        startup_units="mm",
        extern_toolprog_mode=0,
        cutting_edge_default=0,
        tool_corr_move_mode=0,
        tool_length_const=17,
        tool_change="m6",
        coolant_codes={"off": "M9", "flood": "M8"},
        traverse_feed_mm_min=3000,
        work_to_machine=zero,
        **without(("flood",), **COMMON),
    )
    yield "Siemens 808D ISO", iso, m.Siemens808DISOPost, m.Siemens808DISODecoder, (0, 0, 0)
    m = example("carvera_post")
    length = p.tools[0].gauge_length_mm
    origin = (0.0, 0.0, -3 - p.initial_position_mm[2] - length)
    carvera = m.define_machine(
        "Carvera",
        t,
        initial_gauge_length_mm=length,
        unmodified_coordinates=True,
        automatic_tool_length=True,
        work_to_machine=WorkFrame(origin),
        mist=True,
        **dict(without(("max_sweep_rad",), **COMMON), max_tool_number=6, max_length_register=6, flood=False),
    )
    # G53 Z-3 is the gauge line's; the tip is its length below.
    yield "Carvera", carvera, m.CarveraPost, m.CarveraDecoder, (0, 0, origin[2] + length)
    m = example("grbl_post")
    grbl = m.define_machine("GRBL", t[0], work_offset_machine_mm=(0, 0, 0), initial_machine_mm=START, **ROUTER)
    yield "GRBL", grbl, m.GrblPost, m.GrblDecoder, (0, 0, 0)


def with_travel(p, machine, error_mm=0.02, x=(-200, 200)):
    """The machine with its travel and its work offset's error declared."""
    declared = model(p, machine)
    axes = (Axis("head", *x), *declared.axes[1:])
    return replace(
        machine,
        crash_model=replace(
            declared,
            axes=axes,
            work_to_machine=machine.work_to_machine,
            work_error_min_mm=(-error_mm,) * 3,
            work_error_max_mm=(error_mm,) * 3,
        ),
    )


def posted(p, machine, post=GCodePost, decoder=NativeGCodeDecoder):
    """(the program's text, what it rests on)."""
    engine = PostEngine(machine, post, decoder=decoder)
    chunks = [engine.begin(replace(p, events=())), *engine.consume_events(p.events), engine.finish()]
    return "".join(c.text for c in chunks), engine.premises


def after(text, first, count):
    lines = text.splitlines()
    at = lines.index(first) + 1
    return lines[at : at + count]


class MillSecondRunTest(unittest.TestCase):
    def test_every_post_names_x_and_y_before_the_tool_first_comes_down(self):
        p = holes()
        for name, machine, post, decoder, origin in controls(p):
            with self.subTest(name):
                text, premises = posted(p, with_travel(p, machine), post, decoder)
                self.assertEqual(premises, ())
                first = run(text, START, origin=origin)
                self.assertEqual(len(down(first)), 4)
                # The last hole is where the machine stands as it is started again.
                self.assertEqual(first[-1][1], (40.0, 30.0, 50.0))
                second = run(text, first[-1][1], origin=origin)
                self.assertEqual(down(second), down(first))
                # It goes over at the height it stands at.
                a, b = next(m for m in second if m[0][:2] != m[1][:2])
                self.assertEqual((a, b), ((40.0, 30.0, 50.0), START))

                # A post that leaves it out is refused as its program is read.
                blind = type("Blind", (post,), dict(names_start=False))
                with self.assertRaisesRegex(Exception, "no block before has named X and Y"):
                    posted(p, with_travel(p, machine), blind, decoder)

                # Without a declared travel and error the program is as it was, and says what it rests on: this
                # control finds the first hole's rapid going down where the last one was.
                bare, premises = posted(p, machine, post, decoder)
                self.assertEqual(len(premises), 1)
                self.assertIn("does not name X and Y before the tool first comes down", premises[0])
                self.assertIn("stand at work X5 Y0 then", premises[0])
                self.assertIn("Machine.crash_model", premises[0])
                first = run(bare, START, origin=origin)
                self.assertNotEqual(down(run(bare, first[-1][1], origin=origin)), down(first))

    def test_the_blocks_word_for_word(self):
        p = holes()
        _, machine, *_ = next(controls(p))

        class Hooks(GCodePost):
            # The same post through the Python hooks alone.
            def on_motion(self, motion):
                return super().on_motion(motion)

        for post in (GCodePost, Hooks):
            text, _ = posted(p, with_travel(p, machine), post)
            self.assertEqual(
                after(text, "M3 S6000", 5),
                ["G0 X5 Y0", "G0 X5 Y0 Z3", "G1 X5 Y0 Z-4 F300", "G0 X5 Y0 Z50", "G0 X40 Y30 Z50"],
            )

    def test_an_axis_at_the_end_of_its_travel_is_left_out_and_named_as_a_premise(self):
        # Work X 5 is the end of X's travel, and the work offset is known to 0.02 mm: the word may stop the machine.
        p = holes()
        _, machine, *_ = next(controls(p))
        text, premises = posted(p, with_travel(p, machine, x=(5, 200)))
        self.assertEqual(after(text, "M3 S6000", 3), ["G0 Y0", "G0 Y0 Z3", "G1 X5 F300"])
        self.assertEqual(len(premises), 1)
        self.assertIn("does not name X before", premises[0])
        self.assertIn("stand at work X5 then", premises[0])
        self.assertIn("past the end of its travel", premises[0])
        # Known exactly, it is on the end of the travel, which is inside.
        text, premises = posted(p, with_travel(p, machine, error_mm=0, x=(5, 200)))
        self.assertEqual((after(text, "M3 S6000", 1), premises), (["G0 X5 Y0"], ()))

    def test_a_program_that_goes_over_first_is_as_it_was(self):
        p = holes(places=((40.0, 30.0), (5.0, 0.0)))
        for name, machine, post, decoder, _ in controls(p):
            with self.subTest(name):
                bare, premises = posted(p, machine, post, decoder)
                self.assertEqual(premises, ())
                self.assertEqual(posted(p, with_travel(p, machine), post, decoder), (bare, ()))

    def test_a_start_no_word_says_is_taken_where_its_words_put_it(self):
        # In inches at four decimals 10 mm is X0.3937, 9.99998 mm.
        p = holes((10.0, 20.0, 50.0), places=((10.0, 20.0), (40.0, 30.0)))
        _, machine, *_ = next(controls(p))
        machine = with_travel(p, replace(machine, output_units="inch", decimals=4))
        text, premises = posted(p, machine)
        self.assertEqual(premises, ())
        self.assertEqual(after(text, "M3 S6000", 2), ["G0 X0.3937 Y0.7874", "G0 X0.3937 Y0.7874 Z0.1181"])
        first = run(text, (10.0, 20.0, 50.0), scale=25.4)
        self.assertEqual([b[:2] for _, b in down(run(text, first[-1][1], scale=25.4))], [b[:2] for _, b in down(first)])

    def test_a_turned_work_offset_is_asked_where_the_tool_comes_down(self):
        # The work stands at 45 degrees on the table, so each word takes both machine axes along. Where the program
        # starts, machine X could pass the end of its travel; where it first comes down, after a way along work X
        # alone, it could not: Y is named there, whichever formatter writes the way.
        p = holes(places=((60.0, 0.0), (40.0, 30.0)))
        _, machine, *_ = next(controls(p))
        c = math.sqrt(0.5)
        turned = replace(machine, work_to_machine=WorkFrame(x=(c, c, 0), y=(-c, c, 0)))
        turned = with_travel(p, turned, x=(5 * c, 200))
        text, premises = posted(p, turned)
        self.assertEqual(premises, ())
        self.assertEqual(after(text, "M3 S6000", 3), ["G0 X60", "G0 Y0", "G0 X60 Y0 Z3"])

    def test_a_probe_is_sent_over_before_it_comes_down(self):
        # The first corner is probed from right below the start: the cycle's own first block goes down.
        start = (5.0, -7.0, 20.0)
        j = probing.job(probing.corner())
        j = replace(j, setups=(replace(j.setups[0], initial_position_mm=start),))
        header = j.compile().setup("top").program_header()
        bare = probing.g38(j)
        machine = with_travel(header, bare)
        nc = posted_text(j, machine)
        down = nc.index("G38.3 Z5 F1000")
        self.assertEqual(nc[down - 1], "G0 X5 Y-7")
        blind = type("Blind", (GCodePost,), dict(names_start=False))
        with self.assertRaisesRegex(Exception, "no block before has named X and Y"):
            posted_text(j, machine, blind, NativeGCodeDecoder)
        # As it was, with no travel declared.
        self.assertEqual(posted_text(j, bare), [line for i, line in enumerate(nc) if i != down - 1])

    def test_the_rust_posts_write_the_same(self):
        p = holes()
        for name, machine, post, decoder, _ in controls(p):
            if name not in ("default", "default, M6 in place", "Haas NGC", "FANUC 0i-MB", "Carvera"):
                continue
            for m in (with_travel(p, machine), with_travel(p, machine, x=(5, 200)), machine):
                with self.subTest(name, declared=m.crash_model is not None):
                    text, premises = posted(p, m, post, decoder)
                    rust = json.loads(native.post_program(json.dumps(dict(program=p.to_dict(), machine=m.to_dict()))))
                    self.assertEqual(rust["program"], text)
                    self.assertEqual(rust["premises"], list(premises))


class RotarySecondRunTest(unittest.TestCase):
    def test_a_program_that_does_not_begin_with_machine_positions_names_them(self):
        p = rotary_program("top", WorkFrame(), cutting())
        kin = one_axis()
        bare = lathe_or_mill(kin, rotary_words(wrapped=(False,)))
        declared = with_travel(p, bare)
        declared = replace(declared, crash_model=replace(declared.crash_model, kinematics=kin))
        still = RotarySetup(rotary_deg=(0,), start_rotary_deg=(0,))
        done = post_setups([(p, still)], declared)
        self.assertEqual(done.report["premises"], [])
        self.assertEqual(done.lines[done.lines.index("G43 H1") + 1], "G0 X0 Y0")
        # The tool stands at Z 150 after its change, and at (10, 0, 20) as the program ends.
        first = run(done.text, (0, 0, 150))
        self.assertEqual(first[-1][1], (10.0, 0.0, 20.0))
        second = run(done.text, (10.0, 0.0, 150.0))
        self.assertEqual(down(second), down(first))

        class Blind(RotaryGCodePost):
            def on_straight(self, rapid, axes, values, *rest):
                # The block of X and Y alone, without its X.
                if tuple(axes) == (0, 1):
                    axes, values = (1,), values[1:]
                return super().on_straight(rapid, axes, values, *rest)

        with self.assertRaisesRegex(ValueError, "no block has named X"):
            post_setups([(p, still)], declared, post=Blind)

        # Nothing declared: as it was, and said.
        done = post_setups([(p, still)], bare)
        self.assertEqual(done.lines[done.lines.index("G43 H1") + 1], "G0 Z20")
        self.assertIn("does not name X and Y before", " ".join(done.report["premises"]))

        # A program that begins with machine positions is right already.
        index = RotarySetup(rotary_deg=(0,), start_rotary_deg=(0,), index_position_mm=(0, 0, 200), goes_to_index=True)
        done = post_setups([(p, index)], declared)
        self.assertEqual(done.lines, post_setups([(p, index)], bare).lines)
        self.assertEqual(done.report["premises"], [])


def turn(text, carriage, tips):
    """The moves (from, to), as (radius, z), a lathe makes of a program with its carriage at ``carriage``: ``tips``
    is where each tool's tip is from it. A tool change moves nothing and puts another tip in the coordinates."""
    carriage, tip, path = list(carriage), None, []
    for line in text.splitlines():
        body = re.sub(r"\([^)]*\)|;.*", " ", line).strip()
        if not body or body.split()[0] in SETTINGS:
            continue
        change = re.match(r"T(\d+)", body)
        if change:
            number = int(change[1])
            tip = tips[number // 100 if number > 99 else number]
            continue
        given = {a: float(v) for a, v in WORD.findall(body) if a in "XZ"}
        if given:
            start = (carriage[0] + tip[0], carriage[1] + tip[1])
            end = (given["X"] / 2 if "X" in given else start[0], given.get("Z", start[1]))
            carriage = [end[0] - tip[0], end[1] - tip[1]]
            path.append((start, end))
    return path, tuple(carriage)


class LatheSecondRunTest(unittest.TestCase):
    TIPS = {1: (0.0, 0.0), 2: (-3.0, -12.0)}

    def lathes(self, program):
        plan = SimpleNamespace(program=program)
        bound = dict(mode="preserve_carriage", tool_change_tip_within_mm=(30.0, 40.0))
        for module, post, decoder in lathe_posts():
            yield module.__name__, program, lathe_machine(module, plan, **bound), post, decoder
        module = haas_lathe.HAAS
        yield "haas", program, haas_lathe.machine(program), module.HaasLathePost, module.HaasLatheDecoder
        # A LinuxCNC lathe: T1 M6 and G43 H1, which change the coordinates and move nothing. One tool.
        second = [i for i, e in enumerate(program.events) if isinstance(e, ToolChange)][1]
        one = replace(program, tools=program.tools[:1], events=program.events[:second])
        linuxcnc = Machine(
            "lathe",
            (ToolSetting.for_tool(program.tools[0], number=1, length_register=1),),
            dialect=GCodeDialect(x_diameter=True, css_limit_word="D").with_commands(
                lathe_diameter_mode="G7", css_on="G96", feed_per_rev="G95"
            ),
            planes=("xz",),
            arcs=True,
            helices=False,
            mist=False,
            **dict(COMMON, tool_change_position_mode="preserve_tip"),
        )
        yield "default", one, linuxcnc, GCodePost, NativeGCodeDecoder

    def test_the_first_tool_goes_to_the_start_by_its_words(self):
        program = haas_lathe.metric_by_hand()
        start = (program.initial_position_mm[0], program.initial_position_mm[2])
        for name, p, machine, post, decoder in self.lathes(program):
            with self.subTest(name):
                text, _ = posted(p, machine, post, decoder)
                first, carriage = turn(text, start, self.TIPS)
                self.assertEqual(first[0], (start, start))
                # The next part, from where the last tool was put away; one tool alone, after another program's.
                if carriage == start:
                    carriage = (start[0] + 3, start[1] + 12)
                second, _ = turn(text, carriage, self.TIPS)
                self.assertEqual(second[0], ((start[0] + 3, start[1] + 12), start))
                self.assertEqual(second[1:], first[1:])

                class Without(post):
                    def on_tool_change(self, event):
                        super().on_tool_change(event)
                        if event.tool == "cnmg":
                            self._lines = self._lines[:-1]

                with self.assertRaisesRegex(Exception, "first T word is followed by the rapid of X and Z"):
                    posted(p, machine, Without, decoder)

    def test_the_rust_post_writes_and_asks_for_the_same(self):
        *_, (_, p, machine, post, decoder) = self.lathes(haas_lathe.metric_by_hand())
        text, premises = posted(p, machine, post, decoder)
        self.assertEqual(after(text, "G43 H1", 1), ["G0 X60 Z20"])
        rust = json.loads(native.post_program(json.dumps(dict(program=p.to_dict(), machine=machine.to_dict()))))
        self.assertEqual((rust["program"], rust["premises"]), (text, []))
        self.assertEqual(premises, ())


if __name__ == "__main__":
    unittest.main()
