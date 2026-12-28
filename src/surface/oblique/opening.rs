//! A cutter let into the part through one opening: a groove cut into a
//! surface goes through that surface, and through nothing else
//! (`docs/multi-axis.md` 8.7).
//!
//! The opening is a box on the part: along the cut, across it and out of the
//! part. **Claim:** the cutting part, as it is, stays more than the mesh's
//! error from everything of the part's facets that lies outside the box, and
//! the neck, shank and holder stay the clearance away from all of them. So
//! whatever the cutter opens lies inside the box, whose sides are the
//! groove's stated width and error. The facets are parted along the box's own
//! planes, and what is outside goes through the proof every other move has
//! (`ObliqueSurface::prove`), with a cutter that is not shrunk.
use super::{
    Body, Check, DEPTH, MOST_TURN_RAD, ObliqueSurface, PoseClearance, Stop, Stretch, SurfaceMesh,
    add, cancelled, cross, dot, extent, length, mul, sub,
};
use crate::{
    kinematics::PoseMove, motion::Vec3, stock::CancelSignal, tool::PreparedAssembly,
    tool::profile::Solid,
};

/// A facet this near to square with the box's third direction (the cosine of
/// 37 degrees) lies along the surface: it is a floor, not a wall.
const LEVEL: f64 = 0.8;

/// A place on the part: a point, and the directions along a cut, to the left
/// of it and out of the part (unit vectors, right-handed).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Place {
    pub origin: Vec3,
    pub axes: [Vec3; 3],
}
impl Place {
    pub fn local(&self, p: Vec3) -> Vec3 {
        let d = sub(p, self.origin);
        self.axes.map(|a| dot(d, a))
    }
}

/// Where a cutter may enter the part.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Opening {
    pub place: Place,
    /// Its extent along the cut and across it.
    pub low: [f64; 2],
    pub high: [f64; 2],
    /// Between which heights the surface it is let into lies there.
    pub surface: [f64; 2],
    /// The sine of the least angle between the third direction and a side of
    /// the cutter, whichever way round it.
    pub under: f64,
}

/// A convex polygon parted by the plane `beyond = 0`: what is on the near
/// side of it, and what is beyond. Fewer than three points are no polygon.
pub(crate) fn parted(polygon: &[Vec3], beyond: impl Fn(Vec3) -> f64) -> [Vec<Vec3>; 2] {
    let mut out = [vec![], vec![]];
    for (i, &p) in polygon.iter().enumerate() {
        let q = polygon[(i + 1) % polygon.len()];
        let (a, b) = (beyond(p), beyond(q));
        if a <= 0. {
            out[0].push(p);
        }
        if a >= 0. {
            out[1].push(p);
        }
        if (a < 0. && b > 0.) || (a > 0. && b < 0.) {
            let m = add(p, mul(sub(q, p), a / (a - b)));
            out[0].push(m);
            out[1].push(m);
        }
    }
    out
}

/// The outward unit normal of a facet; none without area.
pub(crate) fn facing(t: &[Vec3; 3]) -> Option<Vec3> {
    let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
    let size = length(n);
    (size > 0.).then(|| mul(n, 1. / size))
}

impl Opening {
    /// The heights a facet may be cut at; none: nowhere.
    ///
    /// The surface let into (`own`) may be cut wherever it faces out, but a
    /// wall of it no higher than the surface is there. Of the rest of the
    /// part a face that goes down from the surface's edge may be cut, where
    /// a groove runs out of the part. One that lies along the surface may only
    /// where it carries the surface on: deeper it is another face.
    ///
    /// The far side of a thin part or of a wedge faces down. One that lies
    /// along the surface may be cut nowhere. One that leans under it by less
    /// than every side of the cutter leans out is a side of the part: from a
    /// point of it inside the cutter the way up the face stays inside, for it
    /// is nearer the tool's axis than the cutter's side is, so what is opened
    /// there is open up to the surface. One that leans farther may only be cut
    /// at the surface's own height: deeper the cutter could come out through
    /// it with the edge still standing.
    fn heights(&self, normal: Vec3, own: bool) -> Option<[f64; 2]> {
        let up = dot(normal, self.place.axes[2]);
        let [low, high] = self.surface;
        if up < -LEVEL {
            None
        } else if up < -self.under || (up > LEVEL && !own) {
            Some([low, high])
        } else if up > LEVEL {
            Some([f64::NEG_INFINITY, f64::INFINITY])
        } else {
            Some([f64::NEG_INFINITY, high])
        }
    }
    /// What of a facet lies outside, as triangles added to `out`. A facet
    /// without area is the edge of its neighbours, which are asked themselves.
    fn outside(&self, t: &[Vec3; 3], own: bool, out: &mut Vec<[Vec3; 3]>) {
        let Some(normal) = facing(t) else {
            return;
        };
        let Some(heights) = self.heights(normal, own) else {
            out.push(*t);
            return;
        };
        let mut rest = t.to_vec();
        let sides = [
            [self.low[0], self.high[0]],
            [self.low[1], self.high[1]],
            heights,
        ];
        for (k, side) in sides.into_iter().enumerate() {
            for (at, sign) in [(side[0], -1.), (side[1], 1.)] {
                if !at.is_finite() {
                    continue;
                }
                let [within, beyond] = parted(&rest, |p| sign * (self.place.local(p)[k] - at));
                if beyond.len() > 2 {
                    for w in beyond[1..].windows(2) {
                        out.push([beyond[0], w[0], w[1]]);
                    }
                }
                if within.len() < 3 {
                    return;
                }
                rest = within;
            }
        }
    }
}

impl ObliqueSurface {
    /// The facets that come into a box of `place`'s coordinates.
    pub(crate) fn facets_in(&self, place: &Place, low: Vec3, high: Vec3) -> Vec<[Vec3; 3]> {
        let mut out = vec![];
        let mut stack = vec![0u32];
        while let Some(at) = stack.pop() {
            let node = &self.nodes[at as usize];
            let middle = place.local(node.center);
            let apart = (0..3).any(|k| {
                let half = extent(place.axes[k], node.half);
                middle[k] + half < low[k] || middle[k] - half > high[k]
            });
            if apart {
                continue;
            }
            if node.count == 0 {
                stack.extend([node.first, at + 1]);
                continue;
            }
            let first = node.first as usize;
            for t in &self.triangles[first..first + node.count as usize] {
                let p = t.map(|p| place.local(p));
                let within = (0..3).all(|k| {
                    p.iter().any(|p| p[k] >= low[k]) && p.iter().any(|p| p[k] <= high[k])
                });
                if within {
                    out.push(*t);
                }
            }
        }
        out
    }

    /// The facets not shown to stay `need` from `solid` over a stretch; none:
    /// the work limit was used up.
    fn not_clear<C: CancelSignal>(
        &self,
        stretch: &Stretch,
        solid: &Solid,
        need: f64,
        check: &mut Check<C>,
    ) -> Result<Option<Vec<u32>>, String> {
        let mut out = vec![];
        let mut stack = Vec::with_capacity(DEPTH);
        stack.push(0u32);
        while let Some(at) = stack.pop() {
            cancelled(check.cancel)?;
            let node = &self.nodes[at as usize];
            if stretch.node_clear(solid, need, node) {
                continue;
            }
            if node.count == 0 {
                stack.extend([node.first, at + 1]);
                continue;
            }
            for t in node.first..node.first + node.count {
                check.tests += 1;
                if check.tests >= check.max_tests {
                    return Ok(None);
                }
                if !stretch.triangle_clear(solid, need, &self.triangles[t as usize]) {
                    out.push(t);
                }
            }
        }
        Ok(Some(out))
    }

    /// The proof of a move whose cutting part is let into the part through
    /// `opening` (this module's claim). `self` is all of the part; `own` the
    /// faces it is let into, their facets counterclockwise seen from outside,
    /// and `rest` the others.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn check_opening(
        &self,
        own: &ObliqueSurface,
        rest: Option<&ObliqueSurface>,
        opening: &Opening,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        clearance_mm: f64,
        max_tests: usize,
        cancel: &impl CancelSignal,
    ) -> Result<PoseClearance, String> {
        let Some(solid) = tool.cutter().solid().copied() else {
            return Err(format!(
                "tool {}: a beam or an indexable cutter has no solid point to cut a groove with",
                tool.definition().id
            ));
        };
        let (start, end) = (pose.pose(0.)?, pose.pose(1.)?);
        let mut check = Check {
            pose,
            fixed: pose.fixed_axis(),
            guard: self.guard(start.tip).max(self.guard(end.tip)),
            tests: 0,
            max_tests,
            cancel,
        };
        let whole = pose.piece(0., 1.)?;
        if !check.fixed && whole.axis_error_rad > MOST_TURN_RAD {
            return Ok(PoseClearance::Unproven {
                at: 0.,
                reason: "the tool turns too far in one move".into(),
            });
        }
        let body = Body {
            name: "cutting part",
            real: solid,
            proven: solid,
            need: self.surface_error,
            tolerance: Some(0.),
            exact: true,
        };
        let stretch = Stretch::new(&whole, check.fixed, check.guard);
        let mut outside = vec![];
        for (surface, is_own) in [(Some(own), true), (rest, false)] {
            let Some(surface) = surface else {
                continue;
            };
            let Some(met) = surface.not_clear(&stretch, &solid, body.need, &mut check)? else {
                let spent = Stop {
                    at: 0.,
                    spent: true,
                };
                return self.explain(&body, spent, &check);
            };
            for t in met {
                opening.outside(&surface.triangles[t as usize], is_own, &mut outside);
            }
        }
        if !outside.is_empty() {
            let pieces = SurfaceMesh {
                version: 1,
                units: "mm".into(),
                triangles: outside.into(),
                surface_error_mm: self.surface_error,
                source: serde_json::Value::Null,
            };
            let pieces = ObliqueSurface::new(&pieces, cancel)?;
            if let Some(stop) = pieces.prove(&body, &mut check)? {
                return pieces.explain(&body, stop, &check);
            }
        }
        match self.assembly_stops(tool, clearance_mm, &mut check)? {
            Some((body, stop)) => self.explain(&body, stop, &check),
            None => Ok(PoseClearance::Clear),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn area(t: &[Vec3; 3]) -> f64 {
        length(cross(sub(t[1], t[0]), sub(t[2], t[0]))) / 2.
    }
    fn opening() -> Opening {
        Opening {
            place: Place {
                origin: [0.; 3],
                axes: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            },
            low: [-1., -0.5],
            high: [3., 0.5],
            surface: [-0.1, 0.1],
            under: 0.5,
        }
    }

    #[test]
    fn a_facet_is_parted_at_the_sides_of_the_box() {
        // A triangle of legs 40 at z = 0, the box's 4 x 1 whole inside it.
        let level = [[-10., -10., 0.], [30., -10., 0.], [-10., 30., 0.]];
        let mut out = vec![];
        opening().outside(&level, true, &mut out);
        let kept: f64 = out.iter().map(area).sum();
        assert!((kept - (800. - 4.)).abs() < 1e-9, "{kept}");
        for t in &out {
            let middle: Vec3 = std::array::from_fn(|k| (t[0][k] + t[1][k] + t[2][k]) / 3.);
            let inside = middle[0] > -1. && middle[0] < 3. && middle[1].abs() < 0.5;
            assert!(!inside, "{middle:?}");
        }
    }

    #[test]
    fn a_wall_may_go_down_from_the_surface_and_not_up() {
        // A wall square to the cut at x = 2, from z = -5 up to 5: what is
        // above 0.1 is outside, 4.9 high over the box's width of 1, and what
        // is beside the box, 10 high and 1 wide on either side.
        let wall = [
            [[2., -1.5, -5.], [2., 1.5, -5.], [2., 1.5, 5.]],
            [[2., -1.5, -5.], [2., 1.5, 5.], [2., -1.5, 5.]],
        ];
        for own in [true, false] {
            let mut out = vec![];
            for t in &wall {
                opening().outside(t, own, &mut out);
            }
            let kept: f64 = out.iter().map(area).sum();
            assert!((kept - (20. + 4.9)).abs() < 1e-9, "{own}: {kept}");
        }
    }

    #[test]
    fn the_far_side_of_a_thin_part_is_no_part_of_the_opening() {
        // Facing down 0.3 under the surface, whole inside the box's plan, and
        // a foil's, no deeper than the surface itself may be.
        let level = |z: f64| [[0., -0.2, z], [1., 0.2, z], [2., -0.2, z]];
        let under = level(-0.3);
        for t in [under, level(-0.05)] {
            for own in [true, false] {
                let mut out = vec![];
                opening().outside(&t, own, &mut out);
                assert_eq!(out, [t], "{own}");
            }
        }
        // The surface itself falls that far on a small dome: it is let into.
        let falling = [under[0], under[2], under[1]];
        let mut out = vec![];
        opening().outside(&falling, true, &mut out);
        assert!(out.is_empty(), "{out:?}");
    }

    #[test]
    fn a_side_may_lean_under_the_surface_no_farther_than_the_cutter_leans_out() {
        // The cutter's side is 30 degrees off the upright. A face 45 degrees
        // under, z = y - 0.3 from 0.5 to 0.1 deep, is the underside of a
        // wedge; one 20 degrees under, 0.5 to 0.2253 deep, a side of the part.
        let wedge = [[0., -0.2, -0.5], [0., 0.2, -0.1], [1., -0.2, -0.5]];
        let side = [[0., 0., -0.5], [0., 0.1, -0.2253], [1., 0., -0.5]];
        for own in [true, false] {
            let mut out = vec![];
            opening().outside(&wedge, own, &mut out);
            let kept: f64 = out.iter().map(area).sum();
            assert!((kept - area(&wedge)).abs() < 1e-9, "{own}: {kept}");
            let mut out = vec![];
            opening().outside(&side, own, &mut out);
            assert!(out.is_empty(), "{own}: {out:?}");
        }
    }
}
