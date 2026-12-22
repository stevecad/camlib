"""A solid with an edge so short that the kernel meshes it as one point (#714).

Offsetting a closed spline outline twice leaves edges a few nanometres long, longer than their own tolerance. The
kernel's mesher gives both ends of such an edge one node, which the adapter counted as a side of the face its mesh does
not have. The edge is welded to one vertex on every face it bounds, and how far that puts the mesh off a face is
measured there. Checked here against the solid and by the mesh's own incidence, none of it with the adapter's
bookkeeping.
"""

import math
import unittest

try:
    import cadquery as cq
except ImportError:  # pragma: no cover - CI installs CadQuery
    cq = None

from camlib.cadquery import export_surface_mesh

if cq is not None:
    from test_cad_watertight import distance_to_mesh, distance_to_solid, edge_points, surface_points, unmatched_edges

MAX_ERROR = 0.005


def pocket(short_mm):
    """A plate with a pocket whose outline is a spline closed by a straight edge `short_mm` long."""
    points = []
    for n in range(60):
        a = 2 * math.pi * n / 60
        points.append(((22 + 1.5 * math.sin(3 * a)) * math.cos(a), (14 + 1.5 * math.cos(2 * a)) * math.sin(a)))
    start, end = points[0], (points[0][0], points[0][1] - short_mm)
    spline = cq.Edge.makeSpline([cq.Vector(*p) for p in [*points, end]])
    outline = cq.Wire.assembleEdges([spline, cq.Edge.makeLine(cq.Vector(*end), cq.Vector(*start))])
    cut = cq.Workplane(obj=cq.Solid.extrudeLinear(outline, [], cq.Vector(0, 0, 5))).translate((0, 0, 10))
    return cq.Workplane("XY").box(60.0, 50.0, 15.0, centered=(True, True, False)).cut(cut).val()


def volume(triangles):
    return (
        sum(
            a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])
            for a, b, c in triangles
        )
        / 6
    )


@unittest.skipIf(cq is None, "needs CadQuery")
class PointEdgeTest(unittest.TestCase):
    def test_an_edge_meshed_as_one_point_leaves_a_watertight_mesh_within_its_error(self):
        # 1e-4 is meshed as an edge; the others came back as one node, and were refused.
        for short in (1e-4, 5e-6, 4e-7):
            with self.subTest(short_mm=short):
                shape = pocket(short)
                shortest = min(edge.Length() for edge in shape.Edges())
                self.assertAlmostEqual(shortest, short, delta=short / 100)
                surface = export_surface_mesh(
                    shape, source=dict(model="short edge", revision="1"), max_error_mm=MAX_ERROR
                )
                triangles = surface.triangles
                self.assertLessEqual(surface.surface_error_mm, MAX_ERROR)
                self.assertEqual(unmatched_edges(triangles), [])
                self.assertFalse([t for t in triangles if len(set(t)) < 3])
                self.assertLess(abs(volume(triangles) - shape.Volume()), MAX_ERROR * shape.Area())
                reach = surface.surface_error_mm + 1e-6
                self.assertLessEqual(distance_to_mesh(edge_points(shape), triangles, reach), reach)
                self.assertLessEqual(distance_to_mesh(surface_points(shape), triangles, reach), reach)
                self.assertLessEqual(distance_to_solid(shape, triangles), reach)


if __name__ == "__main__":
    unittest.main()
