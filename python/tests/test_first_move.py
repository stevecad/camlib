"""A setup that starts a rounding off the point its first operation goes to:
the way there is shorter than a line can be, so it is no move, and the run goes
on from where the tool stands."""

from dataclasses import replace
import math
import tempfile
import unittest

import camlib
from camlib import LoweringOptions
from camlib.jobs import RegenerationCache
from camlib.simulation import OperationUpdate
from test_rust_post import example
from test_thermal_leads import cut_job


def run(job, start, **options):
    """Every move and every event of the first setup, started at ``start``."""
    job = replace(job, setups=(replace(job.setups[0], initial_position_mm=start), *job.setups[1:]))
    moves, seen = [], []
    with job.regenerate(**options) as updates:
        for item in updates:
            update = item.update
            if isinstance(update, OperationUpdate):
                seen += [('event', e['kind'], e.get('power_percent')) for e in update.events]
            elif getattr(update, 'motion', None):
                moves.append(update.motion)
                seen.append(('move', update.motion['kind']))
    return job, moves, seen


class FirstMoveTest(unittest.TestCase):
    def jobs(self):
        _, plate = cut_job(camlib.Lead(2, 2), camlib.Lead(2, 2), (55, 40))
        # Its lead-in is an arc: the curve that follows starts at the tool.
        _, arc = cut_job(camlib.Lead.arc(6, 45), camlib.Lead.arc(3, 150), (55, 40))
        return (('plate', plate), ('arc', arc), ('mill', example('standalone_job').build_job()))

    def test_a_start_a_rounding_off_the_first_point(self):
        for name, job in self.jobs():
            start = job.setups[0].initial_position_mm
            point = tuple(run(job, start)[1][0]['curve']['end'])
            _, at, seen = run(job, point)
            for off in ((0, 7e-15, 0), (3e-10, -3e-10, 0)):
                near = tuple(p + d for p, d in zip(point, off))
                if near == point:
                    near = (point[0], math.nextafter(point[1], math.inf), point[2])
                for cached in (False, True):
                    with self.subTest(name, off=off, cached=cached), tempfile.TemporaryDirectory() as folder:
                        options = dict(cache=RegenerationCache(folder)) if cached else {}
                        for _ in range(2 if cached else 1):
                            _, moves, events = run(job, near, **options)
                            # The same moves and events as from the point itself, numbered without a gap.
                            self.assertEqual(events, seen)
                            self.assertEqual([m['id'] for m in moves], [m['id'] for m in at])
                            self.assertEqual(tuple(moves[0]['curve']['start']), near)
                            for a, b in zip(moves, at):
                                self.assertLess(math.dist(a['curve']['end'], b['curve']['end']), 1e-9)

    def test_it_is_posted(self):
        _, plate = cut_job(camlib.Lead(2, 2), camlib.Lead(2, 2), (55, 40))
        point = tuple(run(plate, plate.setups[0].initial_position_mm)[1][0]['curve']['end'])
        from test_placed_axes import BeamUnderThePoseTest

        near = (point[0], math.nextafter(point[1], math.inf), point[2])
        texts = []
        for start in (tuple(round(v, 3) for v in point), near):
            job, machine = BeamUnderThePoseTest().beam_job(start)
            posted = job.post_nc(
                'sheet', machine=machine, lowering=LoweringOptions(native_arcs=True), accept={'unchecked_machine'}
            )
            texts.append(posted.text)
        self.assertEqual(texts[0], texts[1])


if __name__ == '__main__':
    unittest.main()
