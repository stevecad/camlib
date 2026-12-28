"""SINUMERIK 828D / 840D sl native milling (examples/siemens828d_post.py): what their manuals say differently."""

from dataclasses import replace
import math
from pathlib import Path
import re
import sys
import unittest

from camlib.motion import Arc, Helix, Motion, Spindle, WorkFrame, WorkOffset
from camlib.post import PostEngine
from siemens828d_oracle import Oracle
from test_post import fixture
from test_tapping import CHANGE, job as tap_job, tapping, tool_table as tap_table

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'examples'))
try:
    from siemens828d_post import (
        Siemens828DDecoder,
        Siemens828DPost,
        define_828d_machine,
        define_840d_machine,
        define_machine,
        post_828d,
    )
finally:
    sys.path.pop(0)

OEM = dict(off='M9', flood='M8', mist='M7')  # explicit test PLC bindings, not inferred
LIMITS = dict(
    max_feed_mm_min=10000,
    max_spindle_rpm=30000,
    max_sweep_rad=math.tau,
    tool_changes=True,
    tool_change_position_mode='table',
    rapid_mm_min=6000,
    output_units='mm',
    decimals=3,
)
START = 'G710 G90 G17 G94 G40 D0 MCALL TRANS G60 M5 M9 G601 RNDM=0 CFTCP RTLION'.split()


def machine(control='828D', tools=None, **settings):
    program, plain = fixture()
    if control == '828D':
        settings.setdefault('compressor', False)
    values = dict(tool_change='m6', coolant_codes=OEM, work_to_machine=WorkFrame(origin_mm=(100, 200, 300)))
    made = define_machine('Test mill', tools or plain.tools, control=control, **{**values, **LIMITS, **settings})
    return program, made


def lines_of(chunks):
    return [line for chunk in chunks for line in chunk.text.splitlines()]


def changed(edit):
    """A deliberately wrong post: every line it writes goes through ``edit``."""

    class Changed(Siemens828DPost):
        def emit(self, *words):
            line = edit(' '.join(str(w) for w in words if w))
            return None if line is None else super().emit(line)

    return Changed


class Siemens828D(unittest.TestCase):
    def oracle(self, program, made, chunks, control):
        """The literal reader takes every line and finds the moves the decoder found."""
        oracle = Oracle(
            control=control,
            compressor=made.compressor,
            tools=made.tools,
            initial_position=program.initial_position_mm,
            tool_change=made.dialect.tool_change,
            coolant_codes=OEM,
            stop_window=made.stop_window,
            work_offset=made.work_offset,
        )
        seen = [e for line in lines_of(chunks) for e in oracle.read(line) if isinstance(e, Motion)]
        found = [motion for chunk in chunks for motion in chunk.motions]
        self.assertTrue(oracle.ended)
        self.assertTrue(found)
        self.assertEqual(
            [(e.tool, e.curve, e.feed_mm_min) for e in seen], [(e.tool, e.curve, e.feed_mm_min) for e in found]
        )

    def test_the_start_and_the_end_by_control(self):
        for control, settings, first in (
            ('828D', dict(compressor=False), ['G290']),
            ('828D', dict(compressor=True), ['G290', 'COMPOF']),
            ('840D', {}, ['G290', 'COMPOF']),
        ):
            for mode, change in (('m6', 'T2\nM6 D7\n'), ('direct_t', 'T2 D7\n')):
                with self.subTest(control=control, mode=mode, **settings):
                    program, made = machine(control, tool_change=mode, **settings)
                    chunks = list(post_828d(program, made))
                    self.assertEqual(chunks[0].text.splitlines(), first + START)
                    text = ''.join(chunk.text for chunk in chunks)
                    self.assertIn(change, text)
                    self.assertTrue(text.endswith('M1\nM9\nD0\nM30\n'))
                    self.oracle(program, made, chunks, control)

    def test_the_fifth_and_sixth_stored_offset_are_each_controls_own_words(self):
        for control, fifth, sixth in (('828D', 'G58', 'G59'), ('840D', 'G505', 'G506')):
            for number, word in ((5, fifth), (6, sixth), (4, 'G57')):
                with self.subTest(control=control, number=number):
                    program, made = machine(control, work_offset=number)
                    program = replace(program, events=(WorkOffset(number), *program.events[1:]))
                    chunks = list(post_828d(program, made))
                    self.assertIn(word, lines_of(chunks))
                    self.oracle(program, made, chunks, control)
        # The other control's word is refused, not read as an offset.
        for control, wrong in (('828D', 'G505'), ('840D', 'G58')):
            program, made = machine(control, work_offset=5)
            program = replace(program, events=(WorkOffset(5), *program.events[1:]))
            post = changed(lambda line, wrong=wrong: wrong if re.fullmatch(r'G5(8|05)', line) else line)
            engine = PostEngine(made, post, decoder=Siemens828DDecoder)
            engine.begin(program)
            with self.subTest(control=control), self.assertRaises(ValueError):
                engine.consume(program.events)

    def test_circles_and_helices_are_the_same_native_words(self):
        program, made = machine('840D', curve_policy='exact_ijk')
        points = ((5, 0, 3), (0, 5, 3), (5, 0, 3), (5, 0, 2))
        curves = (
            Arc(points[0], points[1], (0, 0, 3), math.pi / 2),
            Arc(points[1], points[2], (0, 0, 3), -math.pi / 2),
            Helix(points[2], points[3], (0, 0, 3), -math.tau),
        )
        moves = tuple(Motion(i + 1, 'round', 't1', c, 300) for i, c in enumerate(curves))
        program = replace(program, events=(*program.events[:3], *moves, Spindle(0)))
        chunks = list(post_828d(program, made))
        self.assertEqual(
            [line for line in lines_of(chunks) if re.match(r'G[23] ', line)],
            ['G3 X0 Y5 I-5 J0 F300', 'G2 X5 Y0 I0 J-5 F300', 'G2 X5 Y0 Z2 I-5 J0 F300 TURN=0'],
        )
        self.oracle(program, made, chunks, '840D')

    def test_a_start_that_leaves_something_unsaid_is_refused(self):
        for control, words in (('840D', ['G290', 'COMPOF', *START]), ('828D', ['G290', *START])):
            program, made = machine(control)
            for left_out in words:
                post = changed(lambda line, left_out=left_out: None if line == left_out else line)
                with self.subTest(control=control, left_out=left_out), self.assertRaises(ValueError):
                    engine = PostEngine(made, post, decoder=Siemens828DDecoder)
                    engine.begin(program)
                    engine.consume(program.events)
            # Each axis on its own, and a word this control doesn't have.
            for wrong in ('RTLIOF', 'COMPCAD', 'COMPOF' if control == '828D' else 'G58 X5'):
                post = changed(lambda line, wrong=wrong: wrong if line == 'RTLION' else line)
                with self.subTest(control=control, wrong=wrong), self.assertRaises(ValueError):
                    engine = PostEngine(made, post, decoder=Siemens828DDecoder)
                    engine.begin(program)
                    engine.consume(program.events)

    def test_what_the_machine_must_say(self):
        _, plain = fixture()
        given = dict(tool_change='m6', coolant_codes=OEM, work_to_machine=WorkFrame(), **LIMITS)
        with self.assertRaisesRegex(ValueError, 'declare compressor'):
            define_828d_machine('mill', plain.tools, **given)
        with self.assertRaisesRegex(ValueError, 'belongs to an 828D'):
            define_840d_machine('mill', plain.tools, compressor=False, **given)
        with self.assertRaisesRegex(ValueError, "'828D', '840D' or 'ONE'"):
            define_machine('mill', plain.tools, control='808D', **given)
        with self.assertRaises(ValueError):  # edges 1 to 8
            define_840d_machine('mill', (replace(plain.tools[0], length_register=9),), **given)
        self.assertEqual(define_840d_machine('mill', plain.tools, **given).control, '840D')
        self.assertIs(define_828d_machine('mill', plain.tools, compressor=True, **given).compressor, True)
        one = define_machine('mill', plain.tools, control='ONE', **given)
        self.assertEqual(one.dialect.work_offsets[4:], ('G505', 'G506'))


class Tapping(unittest.TestCase):
    """CYCLE84 by its 24-parameter table (Job Planning, pages 649-651): the pitch is stated in millimetres."""

    def posted(self, hand='right', post=Siemens828DPost, **settings):
        job = tap_job(lambda tap: tapping(tap, hand=hand), tool_change=CHANGE)
        premises = dict(position_controlled_spindle=True, tap_spindle_position_deg=90, work_to_machine=WorkFrame())
        _, made = machine('828D', tools=tap_table(job), **{**premises, **settings})
        done = job.post_nc('top', machine=made, post=post, decoder=Siemens828DDecoder, accept={'unchecked_machine'})
        return job, made, done.text.splitlines()

    def test_both_hands_and_the_literal_reading(self):
        for hand, after, pitch in (('right', '3', '1'), ('left', '4', '-1')):
            with self.subTest(hand):
                job, made, lines = self.posted(hand)
                self.assertEqual(
                    [line for line in lines if line.startswith('CYCLE84')],
                    [f'CYCLE84(11,11,,4,,,{after},,{pitch},90,600,600,3,1,0,0)'] * 2,
                )
                oracle = Oracle(
                    control='828D',
                    compressor=False,
                    tools=made.tools,
                    initial_position=job.compile().setup('top').program_header().initial_position_mm,
                    tool_change='m6',
                    coolant_codes=OEM,
                    spindle_position_deg=90,
                )
                for line in lines:
                    oracle.read(line)
                self.assertTrue(oracle.ended)
                turning = 3 if hand == 'right' else 4
                self.assertEqual(
                    oracle.taps, [(hand, turning, (x, 8.0, 11.0), (x, 8.0, 4.0), 600.0, 600.0) for x in (8.0, 20.0)]
                )

    def test_another_pitch_unit_or_technology_is_refused(self):
        for index, value in ((13, '0'), (13, '2'), (13, '3'), (14, '1000'), (15, '1')):

            def edit(line, index=index, value=value):
                if not line.startswith('CYCLE84('):
                    return line
                fields = line[8:-1].split(',')
                fields[index] = value
                return 'CYCLE84(' + ','.join(fields) + ')'

            with self.subTest(index=index, value=value), self.assertRaisesRegex(Exception, 'CYCLE84 subset'):
                self.posted(post=changed(edit))


if __name__ == '__main__':
    unittest.main()
