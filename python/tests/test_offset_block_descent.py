"""A machine that changes tools at the end of its Z travel (#600): the FANUC
0i-MB and LNC posts' first block after M6 is `G1 G43 H Z F`, a Z word in work
coordinates. With the gauge line declared at the travel limit that word is at
the limit less nothing, and the work frame's calibration error cannot be shown
inside the travel. Declared below it, the block is the move down, checked as
the route's waypoint after the exchange, and the job is released."""

import math
from pathlib import Path
import sys
import unittest

import camlib
from camlib import ToolChangePosition, ToolSetting
from camlib.export import ExportRefused
from camlib.machine import (
    AllowedContact,
    Axis,
    Box,
    MachineBody,
    MachineCheckOptions,
    MachineModel,
    ToolCalibration,
    ToolChangeRoute,
)
from camlib.motion import WorkFrame
from camlib.verification import StockContactOptions
from support.facing import facing_job

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'examples'))
try:
    from fanuc_0imb_post import Fanuc0iMBDecoder, Fanuc0iMBPost
    from fanuc_0imb_post import define_machine as define_fanuc
    from lnc_mill_post import LNCMillDecoder, LNCMillPost
    from lnc_mill_post import define_machine as define_lnc
finally:
    sys.path.pop(0)

# Work zero in machine coordinates: the mill homes at X 0, Y 0 (its travel
# minimums) and Z 0 (its maximum), where M6 exchanges the tools.
ORIGIN = (250.0, 200.0, -150.0)
OEM = dict(tool_change='M6', spindle_cw='M3', spindle_ccw='M4', spindle_off='M5', coolant_off='M9', flood='M8')
WORK_ERROR_MM = 0.02


def model(tool, after_change_z):
    """The mill: M6 takes the gauge line to machine Z 0, the end of the Z
    travel, X and Y unmoved; the program's G43 block then leaves it at
    `after_change_z`."""
    g = tool.gauge_length_mm
    down = () if after_change_z == 0 else ((None, None, after_change_z),)
    return MachineModel(
        1,
        'mm',
        'changes-at-the-top',
        '1',
        'milling',
        (Axis('head', 0, 500), Axis('head', 0, 400), Axis('head', -300, 0)),
        1,
        WorkFrame(ORIGIN),
        (-WORK_ERROR_MM,) * 3,
        (WORK_ERROR_MM,) * 3,
        (0, 0, 0),
        None,
        'linear',
        'synthetic exact-stop controller',
        (ToolCalibration(tool.id, 1, (), (0, 0, g), (0, 0, g)),),
        (MachineBody('head', 'spindle_head', 'head', (Box((-1, -1, 0), (1, 1, 10)),), {}),),
        {'column': 'synthetic stand', 'table': 'remote support', 'enclosure': 'open stand'},
        (AllowedContact(('head', '@tool'), 'tool mounted in spindle'),),
        {
            tool.id: ToolChangeRoute(
                'synthetic complete indexing enclosure',
                ((None, None, 0),),
                (Box((-20, -20, -g - 1), (20, 20, 1)),),
                ('@tool',),
                down,
            )
        },
        (),
        MachineCheckOptions(0.00001, 0.05, 1_000_000, 128, StockContactOptions()),
    )


def facing(after_change_z):
    spec = facing_job()
    tool = spec['tools'][0]
    setup = camlib.Setup(
        'top',
        stock=spec['stock'],
        tools=spec['tools'],
        operations=tuple(camlib.OperationNode(op, sources=()) for op in spec['operations']),
        initial_position_mm=(-ORIGIN[0], -ORIGIN[1], -ORIGIN[2]),
        tool_change=ToolChangePosition(gauge_z_mm=after_change_z - ORIGIN[2]),
    )
    return camlib.Job('changes-at-the-top', '1', (setup,)), tool


def settings(tool, after_change_z):
    return dict(
        startup_standard_modes=True,
        g92_shift_mm=(0, 0, 0),
        m_codes=OEM,
        traverse_feed_mm_min=3000,
        work_to_machine=WorkFrame(ORIGIN),
        dwell_max_s=1e5,
        max_feed_mm_min=10000,
        max_spindle_rpm=30000,
        tool_changes=True,
        flood=True,
        rapid_mm_min=6000,
        output_units='mm',
        decimals=3,
        tool_change_position_mode='z_home',
        tool_change_home_z_mm=after_change_z,
        crash_model=model(tool, after_change_z),
    )


def fanuc(tool, after_change_z):
    table = (ToolSetting.for_tool(tool, number=1, length_register=1),)
    return define_fanuc(
        'FANUC mill', table, startup_units='mm', max_sweep_rad=math.tau, **settings(tool, after_change_z)
    )


def lnc(tool, after_change_z):
    table = (ToolSetting.for_tool(tool, number=1, length_register=1),)
    return define_lnc(
        'LNC mill',
        table,
        arc_radius_tolerance_mm=0.002,
        max_sweep_rad=math.pi,
        max_tool_number=24,
        **settings(tool, after_change_z),
    )


POSTS = (
    ('FANUC 0i-MB', fanuc, Fanuc0iMBPost, Fanuc0iMBDecoder),
    ('LNC', lnc, LNCMillPost, LNCMillDecoder),
)


class OffsetBlockDescentTest(unittest.TestCase):
    def test_a_gauge_line_declared_below_the_change_height_is_released(self):
        for name, machine, post, decoder in POSTS:
            with self.subTest(post=name):
                job, tool = facing(-5)
                released = job.post_nc('top', machine=machine(tool, -5), post=post, decoder=decoder)
                lines = released.text.splitlines()
                # The block after M6 states the tip with the gauge line at
                # machine Z -5: work Z 145 less the 60 mm gauge length.
                self.assertEqual(lines[lines.index('M6') + 1], 'G1 G43 H1 Z85. F3000.')

    def test_a_gauge_line_declared_at_the_travel_limit_is_refused(self):
        # The G43 block's Z word is a work coordinate: at the limit itself
        # the work frame's +-0.02 mm cannot be shown inside the travel.
        for name, machine, post, decoder in POSTS:
            with self.subTest(post=name):
                job, tool = facing(0)
                with self.assertRaisesRegex(ExportRefused, 'axis Z.*straddles the maximum'):
                    job.post_nc('top', machine=machine(tool, 0), post=post, decoder=decoder)


if __name__ == '__main__':
    unittest.main()
