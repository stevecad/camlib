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
//!
//! A side of the part may lean under the surface farther than the cutter leans
//! out. A cutter that comes out through it has more to answer for than one
//! move can say (`multiaxis::groove`, claim 4): `check_opening` then gives
//! back what of such sides it comes out through, and holds the move to one
//! thing more: past them it cuts nothing. What lies under a side it came out
//! through is another part of the work, with air between.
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
    /// Whether it may come out through a side that leans farther than that,
    /// deeper than the surface: whoever allows it answers for the edge over it.
    pub through: bool,
}

/// What is known of a move through an opening.
pub(crate) struct Passage {
    pub clearance: PoseClearance,
    /// The sides that lean under farther than the cutter leans out and that it
    /// comes out through, as far as they lie in the opening, up to the surface.
    /// Empty unless clear, and where it is through none deeper than that.
    pub through: Vec<[Vec3; 3]>,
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
    /// it with the edge still standing, and what is there is kept apart
    /// (`leans`).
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
    /// Whether a side of the part leans under the surface farther than the
    /// cutter leans out, and does not yet lie along it.
    pub(crate) fn leans(&self, t: &[Vec3; 3]) -> bool {
        facing(t).is_some_and(|normal| {
            let up = dot(normal, self.place.axes[2]);
            (-LEVEL..-self.under).contains(&up)
        })
    }
    /// What of a facet lies outside, as triangles added to `out`. A facet
    /// without area is the edge of its neighbours, which are asked themselves.
    /// What of a side that leans under too far lies in the box is no part of
    /// that, but added to `leaning`, where the opening may go `through` it.
    fn outside(
        &self,
        t: &[Vec3; 3],
        own: bool,
        out: &mut Vec<[Vec3; 3]>,
        leaning: &mut Leaning,
    ) {
        let Some(normal) = facing(t) else {
            return;
        };
        let Some(heights) = self.heights(normal, own) else {
            out.push(*t);
            return;
        };
        let through = self.through && self.leans(t);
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
                let deep = through && k == 2 && sign < 0.;
                let to = if deep { &mut leaning.deep } else { &mut *out };
                fan(&beyond, to);
                if within.len() < 3 {
                    return;
                }
                rest = within;
            }
        }
        if through {
            fan(&rest, &mut leaning.edge);
        }
    }
}

/// What of the sides that lean under too far lies in an opening.
#[derive(Default)]
struct Leaning {
    /// Deeper than the surface goes.
    deep: Vec<[Vec3; 3]>,
    /// At the surface's own height: the edge over it.
    edge: Vec<[Vec3; 3]>,
}

/// A convex polygon as triangles, added to `out`.
fn fan(polygon: &[Vec3], out: &mut Vec<[Vec3; 3]>) {
    if polygon.len() > 2 {
        for w in polygon[1..].windows(2) {
            out.push([polygon[0], w[0], w[1]]);
        }
    }
}

/// The part of the facet `t` with air between it and `over`, a facet of a side
/// that leans under the surface: straight below it, more than `off` from its
/// plane. Empty where `t` goes on from it, beside it or at its edge.
///
/// A wall that goes on down from the lower edge of `over` stands just at the
/// side of what is below it, and one that comes up to the middle of the side
/// may meet it where two of its facets join. Taken `off` into its own material
/// the first is out from under it and the second still there.
fn below(t: &[Vec3; 3], over: &[Vec3; 3], up: Vec3, off: f64) -> Vec<Vec3> {
    let (Some(own), Some(normal)) = (facing(t), facing(over)) else {
        return vec![];
    };
    let into = mul(own, -off);
    let mut rest: Vec<Vec3> = t.iter().map(|p| add(*p, into)).collect();
    // `over` faces down: seen from above its corners run clockwise.
    for i in 0..3 {
        let (a, b) = (over[i], over[(i + 1) % 3]);
        let out = cross(up, sub(b, a));
        [rest, _] = parted(&rest, |p| dot(sub(p, a), out));
    }
    [_, rest] = parted(&rest, |p| dot(sub(p, over[0]), normal) - off);
    let twice: f64 = rest
        .windows(2)
        .map(|w| length(cross(sub(w[0], rest[0]), sub(w[1], rest[0]))))
        .sum();
    // Numeric safety: a side seen edge on has none.
    if twice <= off * off {
        return vec![];
    }
    rest.iter().map(|p| sub(*p, into)).collect()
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
                let within = (0..3)
                    .all(|k| p.iter().any(|p| p[k] >= low[k]) && p.iter().any(|p| p[k] <= high[k]));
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
    ) -> Result<Passage, String> {
        let held = |clearance| {
            Ok(Passage {
                clearance,
                through: vec![],
            })
        };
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
            return held(PoseClearance::Unproven {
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
        let (mut outside, mut leaning) = (vec![], Leaning::default());
        let mut facets: Vec<[Vec3; 3]> = vec![];
        for (surface, is_own) in [(Some(own), true), (rest, false)] {
            let Some(surface) = surface else {
                continue;
            };
            let Some(met) = surface.not_clear(&stretch, &solid, body.need, &mut check)? else {
                let spent = Stop {
                    at: 0.,
                    spent: true,
                };
                return held(self.explain(&body, spent, &check)?);
            };
            for t in met {
                let t = &surface.triangles[t as usize];
                opening.outside(t, is_own, &mut outside, &mut leaning);
                facets.push(*t);
            }
        }
        let indexed = |triangles: Vec<[Vec3; 3]>| {
            let pieces = SurfaceMesh {
                version: 1,
                units: "mm".into(),
                triangles: triangles.into(),
                surface_error_mm: self.surface_error,
                source: serde_json::Value::Null,
            };
            ObliqueSurface::new(&pieces, cancel)
        };
        // Of the sides that lean too far under: what it does come out through,
        // the edge over that with it. All it met that lies past it is outside.
        let mut through = vec![];
        // Numeric safety: a mesh may say it has no error at all.
        let off = self.surface_error.max(1e-6);
        let deep = leaning.deep.into_iter().map(|t| (t, true));
        for (t, deep) in deep.chain(leaning.edge.into_iter().map(|t| (t, false))) {
            if !deep && through.is_empty() {
                break;
            }
            let piece = indexed(vec![t])?;
            let Some(stop) = piece.prove(&body, &mut check)? else {
                continue;
            };
            if stop.spent {
                return held(piece.explain(&body, stop, &check)?);
            }
            for past in &facets {
                let past = below(past, &t, opening.place.axes[2], off);
                fan(&past, &mut outside);
            }
            through.push(t);
        }
        if !outside.is_empty() {
            let pieces = indexed(outside)?;
            if let Some(stop) = pieces.prove(&body, &mut check)? {
                return held(pieces.explain(&body, stop, &check)?);
            }
        }
        match self.assembly_stops(tool, clearance_mm, &mut check)? {
            Some((body, stop)) => held(self.explain(&body, stop, &check)?),
            None => Ok(Passage {
                clearance: PoseClearance::Clear,
                through,
            }),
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
            through: false,
        }
    }
    /// What of a facet lies outside an opening through nothing but the surface.
    fn kept_outside(t: &[Vec3; 3], own: bool, out: &mut Vec<[Vec3; 3]>) {
        let mut leaning = Leaning::default();
        opening().outside(t, own, out, &mut leaning);
        assert!(leaning.deep.is_empty() && leaning.edge.is_empty());
    }

    #[test]
    fn a_facet_is_parted_at_the_sides_of_the_box() {
        // A triangle of legs 40 at z = 0, the box's 4 x 1 whole inside it.
        let level = [[-10., -10., 0.], [30., -10., 0.], [-10., 30., 0.]];
        let mut out = vec![];
        kept_outside(&level, true, &mut out);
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
                kept_outside(t, own, &mut out);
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
                kept_outside(&t, own, &mut out);
                assert_eq!(out, [t], "{own}");
            }
        }
        // The surface itself falls that far on a small dome: it is let into.
        let falling = [under[0], under[2], under[1]];
        let mut out = vec![];
        kept_outside(&falling, true, &mut out);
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
            kept_outside(&wedge, own, &mut out);
            let kept: f64 = out.iter().map(area).sum();
            assert!((kept - area(&wedge)).abs() < 1e-9, "{own}: {kept}");
            let mut out = vec![];
            kept_outside(&side, own, &mut out);
            assert!(out.is_empty(), "{own}: {out:?}");
        }
    }
    #[test]
    fn what_leans_farther_is_kept_apart_where_it_may_be_gone_through() {
        // The wedge's face of before carried on up to the surface, whose
        // heights end 0.1 deep: what is deeper and the edge over it are given
        // back apart.
        let mut open = opening();
        open.through = true;
        let wedge = [[0., -0.2, -0.5], [0., 0.3, 0.], [1., -0.2, -0.5]];
        let (mut out, mut leaning) = (vec![], Leaning::default());
        open.outside(&wedge, false, &mut out, &mut leaning);
        assert!(out.is_empty(), "{out:?}");
        // Of a triangle 0.5 high the top 0.1 is a twenty-fifth.
        for (part, share) in [(&leaning.deep, 0.96), (&leaning.edge, 0.04)] {
            let kept: f64 = part.iter().map(area).sum();
            assert!((kept - area(&wedge) * share).abs() < 1e-9, "{kept}");
        }
        // Lying along the surface it is the far side of a thin part.
        let flat = [[0., -0.2, -0.3], [0., 0.2, -0.29], [1., -0.2, -0.3]];
        let (mut out, mut leaning) = (vec![], Leaning::default());
        open.outside(&flat, false, &mut out, &mut leaning);
        assert_eq!(out, [flat]);
        assert!(leaning.deep.is_empty() && leaning.edge.is_empty());
    }

    #[test]
    fn what_stands_under_a_leaning_side_is_told_from_what_goes_on_from_it() {
        // A side from (0, y, 0) down and back to (-1, y, -1), its two facets.
        let over = [[0., -1., 0.], [-1., -1., -1.], [0., 1., 0.]];
        let other = [[0., 1., 0.], [-1., -1., -1.], [-1., 1., -1.]];
        for t in [&over, &other] {
            assert!(facing(t).unwrap()[2] < 0.);
        }
        let size = |t: &[Vec3; 3]| {
            let mut out = vec![];
            for over in [&over, &other] {
                fan(&below(t, over, [0., 0., 1.], 1e-3), &mut out);
            }
            out.iter().map(area).sum::<f64>()
        };
        // A wall on down from its lower edge, one beside it, and the surface.
        let on = [[-1., 1., -1.], [-1., -1., -1.], [-1., -1., -3.]];
        let beside = [[0., -1., 0.], [-2., -1., 0.], [-1., -1., -1.]];
        let top = [[0., -1., 0.], [0., 1., 0.], [-3., 0., 0.]];
        for t in [&on, &beside, &top, &over, &other] {
            assert_eq!(size(t), 0., "{t:?}");
        }
        // A floor under all 2 of it, a wall that comes up to the middle of it,
        // and one, either way round, that meets it where its two facets join.
        let floor = [[-9., -9., -2.], [9., -9., -2.], [0., 9., -2.]];
        assert!((size(&floor) - 2.).abs() < 0.01, "{}", size(&floor));
        let web = [[-0.3, -1., -0.3], [-0.3, -1., -3.], [-0.3, 0.4, -0.3]];
        assert!(size(&web) > 1., "{}", size(&web));
        let seam = [[0., 1., -0.2], [-1., -1., -1.2], [-1., -1., -3.]];
        for t in [seam, [seam[1], seam[0], seam[2]]] {
            assert!(size(&t) > 1., "{}", size(&t));
        }
    }
}
