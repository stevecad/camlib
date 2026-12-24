"""Operations deeper than the flutes (#727), run as a job runs them: 24 mm deep in levels of 8 mm under flutes of 10.

The stock-contact check judges every move of the run, the shank, neck and holder of each against the stock as it is
then; the simulated stock is compared with the shape asked for. (`tests/deep_levels.rs` follows the moves without the
stock model.) A tool that cannot reach is refused by name."""

import unittest

import camlib
from camlib.planar import Boundary, Component, PlanarRegion
from camlib.simulation import OperationUpdate, ReachRefused, Simulation, Update, VerificationUpdate
from camlib.tools import Neck

from test_deep_roughing import pocket as pocket_part

TOP, FLOOR, CELL = 26.0, 2.0, 0.5
LOW, HIGH = (-40, -25), (40, 25)
BLOCK, PART = (-30, -15, 30, 15), (-20, -10, 20, 10)
CUTTING = dict(feed_mm_min=800, spindle_rpm=3000, tool_number=1, length_register=1, coolant="flood")
FED = dict(plunge_mm_min=200, **CUTTING)


def mill(slimmer_mm=0, stickout=34, flutes=10, make=camlib.EndMill, **end):
    """An 8 mm end mill; above its flutes its shank, or a neck this much slimmer on each side."""
    neck = Neck(8 - 2 * slimmer_mm, 22) if slimmer_mm else None
    cutter = make("e8", diameter=8, flute_length=flutes, overall_length=80, shank_diameter=8, neck=neck, **end)
    holder = (camlib.HolderSection(stickout, stickout + 40, 12, 12),)
    return camlib.ToolAssembly("d8", cutter, stickout, stickout + 40, holder)


def region(box, holes=()):
    def corners(b):
        x0, y0, x1, y1 = b
        return Boundary.polygon(((x0, y0), (x1, y0), (x1, y1), (x0, y1)))

    return PlanarRegion("r", (Component(corners(box), tuple(corners(h) for h in holes)),))


def pocket(tool, step=8, **options):
    return camlib.Pocket("deep", tool, region(BLOCK), TOP, FLOOR, step, 3, 36, **FED, **options)


def contour(tool, step=8, **options):
    return camlib.Contour("deep", tool, region(PART), FLOOR, step, 36, **FED, **options)


def slot(tool, step=8, **options):
    options = dict(dict(entry=camlib.HelicalEntry(3), boundary_tolerance_mm=0.05, entry_feed_mm_min=200), **options)
    return camlib.TrochoidalSlot("deep", tool, (-25, 0), (25, 0), 12, TOP, FLOOR, step, 36, **CUTTING, **options)


def bore(tool, step=8, **options):
    options = dict(dict(entry_feed_mm_min=200, retract_feed_mm_min=800), **options)
    return camlib.Bore("deep", tool, ((0, 0),), 20, FLOOR, step, 36, **CUTTING, **options)


def trace(tool, step, path, **options):
    return camlib.Trace("deep", tool, (path,), TOP, FLOOR, step, 36, **FED, **options)


GROOVE = camlib.TracePath((-25, -10), (camlib.TraceLine((25, -10)),))
RING = camlib.TracePath(
    (-20, -10),
    tuple(camlib.TraceLine(p) for p in ((20, -10), (20, 10), (-20, 10), (-20, -10))),
)

FOUR = (pocket, contour, slot, bore)


def run(tool, *operations):
    """The moves, the reports, the cells' (centre, upper bound) and what the stock-contact check said."""
    moves, reports, statuses = [], [], set()
    with Simulation(
        stock=camlib.StockSpec((*LOW, 0), (*HIGH, TOP), CELL),
        tools=(tool,),
        operations=operations,
        revision="1",
        initial_position_mm=(-60, -40, 40),
        verification=camlib.StreamChecks(stock_contact=camlib.StockContactOptions()),
    ) as sim:
        for u in sim.run_operations():
            if isinstance(u, Update):
                moves.append(u.motion)
            elif isinstance(u, OperationUpdate) and u.stage == "end":
                reports.append(u.report)
            elif isinstance(u, VerificationUpdate) and u.status is not None:
                statuses.add(u.status)
        s = sim.state
        cells = [
            ((LOW[0] + (i % s.nx + 0.5) * s.dx, LOW[1] + (i // s.nx + 0.5) * s.dy), s.heights[2 * i + 1])
            for i in range(s.nx * s.ny)
        ]
    return moves, reports, cells, statuses


def within(box, p, by):
    x0, y0, x1, y1 = box
    return x0 + by < p[0] < x1 - by and y0 + by < p[1] < y1 - by


class DeepLevels(unittest.TestCase):
    def cut(self, cells, inside, least):
        """The cells whose centre is ``inside`` are down to the floor."""
        heights = [upper for p, upper in cells if inside(p)]
        self.assertGreater(len(heights), least)
        self.assertLess(max(heights), FLOOR + 0.001)

    def test_each_operation_reaches_the_depth_in_levels_with_a_shank_and_with_a_neck(self):
        def band(p):
            return within((-27, -17, 27, 17), p, 0) and not within((-21, -11, 21, 11), p, 0)

        for slimmer in (0, 0.25):
            tool = mill(slimmer)
            for operation, inside, least in (
                (pocket(tool), lambda p: within(BLOCK, p, 1) and abs(p[0]) < 26, 3000),
                (pocket(tool, entry=camlib.HelicalEntry(3)), lambda p: within(BLOCK, p, 1) and abs(p[0]) < 26, 3000),
                # (Clear of the rounding outside the part's corners.)
                (contour(tool), lambda p: band(p) and (abs(p[0]) < 20 or abs(p[1]) < 10), 1500),
                (slot(tool), lambda p: abs(p[0]) < 25 and abs(p[1]) < 5, 900),
                (bore(tool), lambda p: p[0] ** 2 + p[1] ** 2 < 81, 900),
                (bore(tool, path_strategy="spiral"), lambda p: p[0] ** 2 + p[1] ** 2 < 81, 900),
            ):
                with self.subTest(type(operation).__name__, slimmer=slimmer):
                    moves, (report,), cells, statuses = run(tool, operation)
                    self.assertEqual(statuses, {"clear"})
                    self.assertIn("reach_proof", report)
                    self.assertEqual(report["depth_passes"], 3)
                    self.cut(cells, inside, least)
                    if isinstance(operation, camlib.Contour):
                        kept = [upper for p, upper in cells if within(PART, p, 1)]
                        self.assertEqual(min(kept), TOP)

    def test_a_flat_at_the_foot_of_a_deep_pocket_is_finished_after_roughing(self):
        # Roughing leaves 0.5 mm on the walls and 0.3 on the floor; the floor's passes keep 1.2 off the walls.
        for slimmer in (0, 0.25):
            tool = mill(slimmer)
            with self.subTest(slimmer=slimmer):
                rough = camlib.Roughing(
                    "rough",
                    tool,
                    pocket_part(),
                    top_z_mm=TOP,
                    floor_z_mm=FLOOR,
                    stepdown_mm=8,
                    clearance_z_mm=36,
                    clearing=camlib.OffsetClearing(3),
                    radial_allowance_mm=0.5,
                    bottom_allowance_mm=0.3,
                    **FED,
                )
                floor = camlib.Flat(
                    "floor",
                    tool,
                    pocket_part(),
                    0,
                    2.7,
                    36,
                    radial_stock_to_leave_mm=1.2,
                    entry=camlib.RampEntry(3, min_length_mm=5),
                    **FED,
                )
                _, reports, cells, statuses = run(tool, rough, floor)
                self.assertEqual(statuses, {"clear"})
                self.assertIn("reach_proof", reports[1])
                self.assertIn(2, [round(z, 6) for z in reports[1]["levels_z_mm"]])
                # It comes down on arcs, as with flutes that reach (#732).
                self.assertGreater(reports[1]["arc_ramps"], 0)
                self.cut(cells, lambda p: within(BLOCK, p, 4), 4000)
        # Without the roughing the same passes stand in solid stock.
        with self.assertRaises(ReachRefused) as caught:
            run(tool, floor)
        self.assertIn("remove that stock first (roughing)", str(caught.exception))

    def test_tabs_as_high_as_they_are_asked_for(self):
        def band(p):
            return within((-27, -17, 27, 17), p, 0) and not within((-21, -11, 21, 11), p, 0)

        leads = dict(lead_in_mm=1, lead_out_mm=1, lead_in_arc=camlib.ArcLead(3), lead_out_arc=camlib.ArcLead(3))
        for slimmer in (0, 0.25):
            tool = mill(slimmer)
            for height, step, shape in (
                (3, 10, "triangle"),
                (6, 10, "rectangle"),
                (9, 5, "triangle"),
                (9, 8, "rectangle"),
                (12, 8, "triangle"),
                (12, 10, "rectangle"),
            ):
                with self.subTest(slimmer=slimmer, height=height, step=step, shape=shape):
                    tabs = camlib.Tabs(4, height, 4, shape=shape)
                    _, (report,), cells, statuses = run(tool, contour(tool, step, tabs=tabs, **leads))
                    self.assertEqual(statuses, {"clear"})
                    self.assertIn("reach_proof", report)
                    beside = [upper for p, upper in cells if band(p) and (abs(p[0]) < 20 or abs(p[1]) < 10)]
                    self.assertLess(max(beside), FLOOR + height + 0.01)
                    self.assertGreater(max(beside), FLOOR + height - 0.01)
                    self.assertEqual(min(upper for p, upper in cells if within(PART, p, 1)), TOP)

    def test_a_ramp_under_wear_compensation_is_entered_at_every_level(self):
        def band(p):
            return within((-27, -17, 27, 17), p, 0) and not within((-21, -11, 21, 11), p, 0)

        for slimmer in (0, 0.25):
            with self.subTest(slimmer=slimmer):
                tool = mill(slimmer)
                operation = contour(tool, compensation="wear", entry=camlib.RampEntry(5), lead_in_mm=5, lead_out_mm=5)
                moves, (report,), cells, statuses = run(tool, operation)
                self.assertEqual(statuses, {"clear"})
                self.assertEqual(report["depth_passes"], 3)
                self.cut(cells, lambda p: band(p) and (abs(p[0]) < 20 or abs(p[1]) < 10), 1500)
                # Never fed straight down into the stock.
                for m in moves:
                    a, b = m["curve"]["start"], m["curve"]["end"]
                    if m["kind"] != "rapid" and a[:2] == b[:2]:
                        self.assertTrue(b[2] >= a[2] or b[2] >= TOP, m)

    def test_a_rounded_cutter_traces_in_levels_and_says_how_deep_one_may_be(self):
        ends = ((dict(make=camlib.BallEndMill), 6), (dict(make=camlib.BullEndMill, corner_radius=1), 9))
        for end, step in ends:
            for slimmer in (0, 0.25):
                tool = mill(slimmer, **end)
                for name, path, options in (
                    ("groove", GROOVE, {}),
                    ("ring", RING, {}),
                    ("ramped ring", RING, dict(entry=camlib.RampEntry(5))),
                ):
                    with self.subTest(name, end=end, slimmer=slimmer):
                        _, (report,), cells, statuses = run(tool, trace(tool, step, path, **options))
                        self.assertEqual(statuses, {"clear"})
                        self.assertIn("reach_proof", report)
                        # Along the first side, where the cells beside the path's middle lie, and beyond its edge.
                        along = [upper for p, upper in cells if abs(p[0]) < 15 and abs(p[1] + 10) < 0.5]
                        self.assertGreater(len(along), 100)
                        self.assertLess(max(along), FLOOR + 0.1)
                        self.assertEqual(min(u for p, u in cells if abs(p[0]) < 15 and p[1] < -14.5), TOP)
                with self.subTest("too deep", end=end, slimmer=slimmer):
                    with self.assertRaisesRegex(ReachRefused, f"no deeper than {step} mm") as caught:
                        run(tool, trace(tool, step + 0.5, GROOVE))
                    self.assertEqual(caught.exception.refusal.operation, "deep")

    def test_a_deep_slot_steps_as_far_in_every_pass_over_a_deep_pocket(self):
        for slimmer in (0, 0.25):
            with self.subTest(slimmer=slimmer):
                tool = mill(slimmer)
                across = camlib.Pocket("across", tool, region((-10, -15, 10, 15)), TOP, FLOOR, 8, 3, 36, **FED)
                _, (_, report), cells, statuses = run(tool, across, slot(tool))
                self.assertEqual(statuses, {"clear"})
                self.assertGreater(report["measured_steps"], 0)
                self.assertEqual(report["measured_steps"] % report["depth_passes"], 0)
                self.assertLessEqual(report["max_bounded_engagement_deg"], 90)
                self.cut(cells, lambda p: abs(p[0]) < 25 and abs(p[1]) < 5, 900)

    def test_a_holder_that_would_meet_the_stock_is_refused_naming_it(self):
        for make in FOUR:
            with self.subTest(make.__name__), self.assertRaises(ReachRefused) as caught:
                run(mill(stickout=14), make(mill(stickout=14)))
            r = caught.exception.refusal
            self.assertEqual((r.operation, r.tool, r.limit, r.holder_section), ("deep", "d8", "holder", 0))
            self.assertEqual((r.top_z_mm, r.depth_available_mm), (TOP, 14))

    def test_a_pass_deeper_than_the_flutes_is_refused(self):
        tool = mill()
        for make in FOUR:
            with self.subTest(make.__name__, step=24):
                with self.assertRaisesRegex(ReachRefused, "stepdown_mm 24.*cutting length 10") as caught:
                    run(tool, make(tool, step=24))
                self.assertEqual(caught.exception.refusal.limit, "cutting_length")

    def test_levels_as_deep_as_the_flutes_are_long_are_taken(self):
        for make in FOUR:
            for slimmer in (0, 0.25):
                with self.subTest(make.__name__, slimmer=slimmer):
                    tool = mill(slimmer, flutes=8)
                    _, (report,), _, statuses = run(tool, make(tool))
                    self.assertEqual(statuses, {"clear"})
                    self.assertIn("reach_proof", report)

    def test_a_depth_within_the_flutes_is_as_it_was(self):
        for make in FOUR:
            with self.subTest(make.__name__):
                # A hair over the depth, and well over it.
                near, (report,), *_ = run(mill(flutes=24.01), make(mill(flutes=24.01)))
                far, *_ = run(mill(flutes=30), make(mill(flutes=30)))
                self.assertEqual(near, far)
                self.assertNotIn("reach_proof", report)


if __name__ == "__main__":
    unittest.main()
