//! A groove cut along a curve on a surface with a pointed cutter
//! (`docs/multi-axis.md` 8.7): a V-bit, an engraving or a chamfer mill, its
//! point led at a stated depth under the surface.
//!
//! A point has no round to set on a surface: at any axis within half its
//! angle of the normal the only thing that faces the surface is the point
//! itself, which would run along the surface and cut nothing. So it is not
//! set on the surface but under it, and what is proven is another claim.
//!
//! **The declared groove.** At a contact `p` of normal `n` the cutter's lowest
//! point is `depth` under the surface, its axis as the axis field says. The
//! centre of its tip is `p - D n`, `D = depth - t sin k` for a small flat of
//! radius `t` leaning by `k`. The width is the one that cutter leaves in a
//! flat face there. Across the groove the cone, half angle `h`, is a wedge:
//! the plane of outward normal `u` holds it where `u . a = -sin h`, which
//! gives each flank's direction, and it lies `t cos h` off the tip's centre.
//!
//! **Claims**, for the line the tool follows, which is within `path_error_mm`
//! of the curve:
//!
//! 1. *Nothing else is cut.* Each move goes through one opening of the
//!    surface no wider than the declared groove and `width_error_mm` on either
//!    side (`surface::oblique::opening`): cutter, neck, shank and holder stay
//!    off all the rest of the part. This is a proof for the whole move. The
//!    opening is made on the mesh, and a point of the true surface is up to
//!    `surface_error` from the mesh's, along the surface too: the mesh is held
//!    to the width's error less that (`Groove::margin`).
//! 2. *The depth.* The tip runs a straight line, the facets are flat, so the
//!    surface's height over that line is straight between the edges it
//!    crosses: its ends give the greatest error, held to `path_error_mm` and
//!    the mesh's own.
//! 3. *The width is there.* The surface within the declared groove less
//!    `width_error_mm` on either side is cut into cells, and every cell lies
//!    whole inside the cutter at one place of the cut, deeper than the mesh's
//!    error: its corners do, and the cutter is convex. So all of it is gone.
//!    The cells too reach out by that error for the true surface.
//! 4. *No edge is left standing.* A side of the part may lean under the surface
//!    farther than the cutter leans out: the point then comes out through it
//!    before the edge over it is cut. Such a side may be cut where the groove
//!    runs out over that edge, by all of its section:
//!    - the way straight up the side stays between the groove's flanks, seen
//!      along the cut, so from any place of the groove's section on that side
//!      it leads to the edge inside the section;
//!    - all of the side within the section, less the width's error, is gone, up
//!      to the edge: the cells of claim 3, laid on the side instead of the
//!      surface.
//!
//!    So the opening in the side is the groove's own section, open up to the
//!    surface. The tool stands no farther over than the cone leans out, so all
//!    straight above a point of it is in it too, and nothing under the side is
//!    cut (`surface::oblique::opening`): what is gone of the part lies between
//!    the opening in the surface and that in the side. A cut that ends short of
//!    the edge, or runs along it or too far askew, leaves cells of the side
//!    uncut, or a way up that leaves the section: it is refused.
//!
//! Where the surface bends across the groove its edges come out nearer or
//! farther than in a flat face, by about `x^2 tan(h) / 2R`; what that makes is
//! counted against `width_error_mm`, never hidden.
//!
//! Claim 3 holds for the stretch the cut covers. A tool that leads or trails
//! opens the groove to its full width a little beside its point, so as far as
//! that at either end of a curve, and at a corner of it, the groove has the
//! form of the cutter standing there.
use super::{
    along,
    contact::Contact,
    cross, distance, dot,
    field::{AxisField, Blocked, Placed, Placer},
    lerp, sub, tangent, turned, unit,
};
use crate::{
    kinematics::angle_between,
    motion::Vec3,
    stock::CancelSignal,
    surface::{
        SurfaceMesh,
        oblique::{
            ObliqueSurface, PoseClearance,
            opening::{Opening, Passage, Place, facing, parted},
        },
    },
    tool::{CutterShape, PreparedAssembly},
};
use serde::Serialize;
use std::f64::consts::{FRAC_PI_2, PI};

/// The tool's tip and axis.
type Pose = (Vec3, Vec3);

/// A flank nearer than this (radians, about a degree) to the surface, or to
/// standing upright on it, makes no edge where the depth says one is.
const NO_FLANK: f64 = 0.02;
/// Of the width's error: kept for the round the cutter leaves between two
/// places of the cut, so the cells of claim 3 have room.
const ROOM: f64 = 0.25;
/// Contacts nearer each other than this share of the path error are one
/// place, where the tool only turns (as in `finish`).
const ONE_PLACE: f64 = 0.1;
/// Directions of two moves with a dot product below this (26 degrees apart)
/// meet at a corner.
const CORNER: f64 = 0.9;
/// Budget of one move's proof, as `Placer`'s.
const MAX_TESTS: usize = 1 << 20;

/// What a contour is asked to cut into the surface.
#[derive(Clone, Copy, Debug)]
pub struct GrooveSpec {
    pub depth_mm: f64,
    pub width_error_mm: f64,
}

/// What was proven and found of the grooves cut.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct GrooveReport {
    pub depth_mm: f64,
    /// Least and greatest width the declared groove has at the surface, as
    /// the cutter leans along the curves.
    pub width_mm: [f64; 2],
    /// The most the depth is off along the cuts.
    pub depth_off_mm: f64,
    /// The most either edge is off the declared groove's, at the contacts:
    /// where the surface bends across it, or the tool leans otherwise than
    /// the axis field says.
    pub edge_off_mm: f64,
    /// What every edge is proven to keep to.
    pub width_error_mm: f64,
}
impl GrooveReport {
    fn new(spec: &GrooveSpec) -> Self {
        Self {
            depth_mm: spec.depth_mm,
            // Of no cut yet.
            width_mm: [f64::INFINITY, 0.],
            depth_off_mm: 0.,
            edge_off_mm: 0.,
            width_error_mm: spec.width_error_mm,
        }
    }
    pub(crate) fn join(&mut self, other: &Self) {
        self.width_mm = [
            self.width_mm[0].min(other.width_mm[0]),
            self.width_mm[1].max(other.width_mm[1]),
        ];
        self.depth_off_mm = self.depth_off_mm.max(other.depth_off_mm);
        self.edge_off_mm = self.edge_off_mm.max(other.edge_off_mm);
    }
}

/// The line along which a flank of the cone is seen edge on: where it leaves
/// the tip, from the tip's centre, and its direction for each mm out of the
/// surface.
#[derive(Clone, Copy, Debug)]
struct Flank {
    foot: Vec3,
    way: Vec3,
    /// The surface's normal it was made for.
    normal: Vec3,
}
impl Flank {
    /// Its point `height` above the tip's centre, from there.
    fn point(&self, height: f64) -> Vec3 {
        along(self.foot, self.way, height - dot(self.foot, self.normal))
    }
}

/// The groove a cutter leaves in a flat face, along one direction.
#[derive(Clone, Copy, Debug)]
struct Section {
    /// How far under the surface the tip's centre is.
    centre: f64,
    /// Its left and its right flank.
    flanks: [Flank; 2],
    /// How far the surface may be over or under its height in the opening.
    spread: f64,
}

/// One straight move of a cut, or the tool turning in one place.
struct Stretch {
    place: Place,
    length: f64,
    /// Where the contacts at its ends are, along it, the first first.
    span: [f64; 2],
    /// The surface's height over the tip's line at both.
    heights: [f64; 2],
    /// The declared edges at its ends, `[left, right]`, off the tip's line. A
    /// normal that turns about the curve between the two contacts puts them
    /// to one side of it at one end and to the other at the other.
    edges: [[f64; 2]; 2],
    /// How much the declared groove's own sides differ between its ends.
    change: f64,
    spread: f64,
}

/// The groove an operation cuts, with the cutter it cuts it with.
pub struct Groove {
    spec: GrooveSpec,
    field: AxisField,
    /// Sine and cosine of half the point's angle.
    sin: f64,
    cos: f64,
    /// Radius of the small flat, 0 for a point.
    tip: f64,
    /// The cone's upper end: its height over the tip and its radius.
    rim: [f64; 2],
    /// The faces it is cut into, and the others.
    own: ObliqueSurface,
    rest: Option<ObliqueSurface>,
    path_error: f64,
    surface_error: f64,
    clearance: f64,
}

/// The two directions across a cut.
fn sides(normal: Vec3, feed: Vec3) -> [Vec3; 2] {
    let left = cross(normal, feed);
    [left, left.map(|v| -v)]
}

/// Where a facet crosses the plane on which coordinate `k` of `place` is 0,
/// in its coordinates. A facet with a side in that plane is found from either
/// side of it.
fn crossing(t: &[Vec3; 3], place: &Place, k: usize) -> Option<[Vec3; 2]> {
    let p = t.map(|p| place.local(p));
    for sign in [1., -1.] {
        let mut ends = [None; 2];
        for i in 0..3 {
            let (a, b) = (p[i], p[(i + 1) % 3]);
            let (u, v) = (sign * a[k], sign * b[k]);
            if (u <= 0.) != (v <= 0.) {
                let at = lerp(a, b, u / (u - v));
                if ends[0].is_none() {
                    ends[0] = Some(at);
                } else {
                    ends[1] = Some(at);
                }
            }
        }
        if let [Some(a), Some(b)] = ends {
            return Some([a, b]);
        }
    }
    None
}

impl Groove {
    /// The groove, or why this cutter and these numbers make none.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn new(
        spec: GrooveSpec,
        field: AxisField,
        tool: &PreparedAssembly,
        surface: &SurfaceMesh,
        rest: Option<&SurfaceMesh>,
        path_error: f64,
        surface_error: f64,
        clearance: f64,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let cutter = &tool.definition().cutter;
        let CutterShape::Chamfer {
            included_angle_rad,
            tip_diameter_mm,
        } = cutter.shape
        else {
            return Err("depth_mm cuts a groove with a pointed cutter: a V-bit, an engraving or a chamfer mill (ChamferMill). Any other is set on the surface itself: leave depth_mm out".into());
        };
        let (sin, cos) = metallic::sincos(included_angle_rad / 2.);
        let tip = tip_diameter_mm / 2.;
        let GrooveSpec {
            depth_mm,
            width_error_mm,
        } = spec;
        let error = path_error + surface_error;
        if !(depth_mm.is_finite() && depth_mm > error && depth_mm <= 1e3) {
            return Err(format!(
                "depth_mm {depth_mm} must be more than path_error_mm and the surface's error together ({error} mm), and at most 1000"
            ));
        }
        let half = tip + depth_mm * sin / cos;
        let least = (surface_error + surface_error / cos) / (1. - ROOM);
        if !(width_error_mm.is_finite() && width_error_mm > least && width_error_mm < half) {
            return Err(format!(
                "width_error_mm {width_error_mm} must be more than {least:.4} (what the surface's own error takes of it) and less than half the groove's width, {half:.4}"
            ));
        }
        let radius = cutter.diameter_mm / 2.;
        let index = |mesh: &SurfaceMesh| {
            let mut mesh = mesh.clone();
            mesh.surface_error_mm = surface_error;
            ObliqueSurface::new(&mesh, cancel)
        };
        Ok(Self {
            spec,
            field,
            sin,
            cos,
            tip,
            rim: [(radius - tip) * cos / sin, radius],
            own: index(surface)?,
            rest: rest.map(index).transpose()?,
            path_error,
            surface_error,
            clearance,
        })
    }

    /// The flank seen edge on along a cut, on the side `side` (a unit vector
    /// square to `normal`). None: it lies in the surface, or the tool leans so
    /// far along the cut that its cone has no edge there.
    fn flank(&self, axis: Vec3, side: Vec3, normal: Vec3) -> Option<Flank> {
        let (across, up) = (dot(axis, side), dot(axis, normal));
        let share = self.sin / metallic::hypot(across, up);
        if share >= 1. {
            return None;
        }
        // The angle of the flank's outward normal from straight down.
        let angle = metallic::acos(share) - metallic::atan2(across, up);
        if angle <= NO_FLANK || angle >= PI - NO_FLANK {
            return None;
        }
        let (s, c) = metallic::sincos(angle);
        let out: Vec3 = std::array::from_fn(|i| s * side[i] - c * normal[i]);
        // The cone's radius toward it: `out` less its part along the axis.
        let radial = along(out, axis, self.sin).map(|v| v / self.cos);
        let way: Vec3 = std::array::from_fn(|i| self.cos * axis[i] + self.sin * radial[i]);
        let rise = dot(way, normal);
        (rise > 0.).then(|| Flank {
            foot: radial.map(|v| self.tip * v),
            way: way.map(|v| v / rise),
            normal,
        })
    }
    /// How far under the surface the tip's centre is, its lowest point at the
    /// depth.
    fn centre(&self, axis: Vec3, normal: Vec3) -> f64 {
        self.spec.depth_mm - self.tip * metallic::sin(angle_between(axis, normal))
    }
    /// The groove this axis makes in a flat face.
    fn section(&self, axis: Vec3, normal: Vec3, feed: Vec3) -> Result<Section, Blocked> {
        let half = metallic::atan2(self.sin, self.cos);
        let lean = angle_between(axis, normal);
        if lean + half >= FRAC_PI_2 - NO_FLANK {
            return Err(Blocked::Groove(format!(
                "the tool leans {:.1} degrees from the surface's normal, so the side of its {:.0} degree point would lie on the surface; lean it less, or use a more slender point",
                lean.to_degrees(),
                2. * half.to_degrees()
            )));
        }
        let centre = self.centre(axis, normal);
        if centre <= 0. {
            return Err(Blocked::Groove(format!(
                "the tool leans {:.1} degrees from the surface's normal, so the edge of its {:.3} mm tip reaches {} mm deep with its middle still over the surface; lean it less, or cut deeper",
                lean.to_degrees(),
                2. * self.tip,
                self.spec.depth_mm
            )));
        }
        let [left, right] = sides(normal, feed).map(|side| {
            self.flank(axis, side, normal)
                .filter(|f| dot(f.way, side) > NO_FLANK)
        });
        let (Some(left), Some(right)) = (left, right) else {
            return Err(Blocked::Groove(format!(
                "the tool leans {:.1} degrees from the surface's normal, more to one side than half of its {:.0} degree point: that side of the groove would lean under the surface; lean it less across the curve",
                lean.to_degrees(),
                2. * half.to_degrees()
            )));
        };
        let flanks = [left, right];
        let [to_left, to_right] = sides(normal, feed);
        let steep = dot(left.way, to_left).min(dot(right.way, to_right));
        // The height at which an edge is off by twice what it may be, and no
        // more than half of the groove's own depth.
        let spread = (2. * self.spec.width_error_mm / steep).min(centre / 2.)
            + self.path_error
            + self.surface_error;
        let [height, radius] = self.rim;
        let (s, c) = metallic::sincos(lean);
        let over = height * c - radius * s;
        if over <= centre + spread {
            return Err(Blocked::Groove(format!(
                "the groove is as deep as the cutter's point reaches ({over:.3} mm as it leans here): its sides would no longer be the point's; use a larger cutter of that angle, or cut less deep"
            )));
        }
        Ok(Section {
            centre,
            flanks,
            spread,
        })
    }
    /// The declared groove at a contact, for a cut along `feed`.
    fn declared(&self, contact: &Contact, feed: Vec3) -> Result<Section, Blocked> {
        let axis = self.field.axis(contact).map_err(Blocked::Field)?;
        self.section(axis, contact.normal, feed)
    }
    /// Its edges, `[left, right]`.
    fn edges(section: &Section, normal: Vec3, feed: Vec3) -> [f64; 2] {
        let to = sides(normal, feed);
        std::array::from_fn(|k| dot(section.flanks[k].point(section.centre), to[k]))
    }

    /// The tip's centre for the groove at `contact`.
    pub(crate) fn tip(&self, contact: &Contact, axis: Vec3) -> Vec3 {
        along(
            contact.point,
            contact.normal,
            -self.centre(axis, contact.normal),
        )
    }

    /// How far each edge of the groove the tool leaves at `contact` is off
    /// the declared one, outward positive: read where the flank's line meets
    /// the mesh, in the plane square to the cut. 0 on a side where the surface
    /// ends first.
    fn edges_off(
        &self,
        contact: &Contact,
        (tip, axis): Pose,
        declared: [f64; 2],
    ) -> Result<[f64; 2], Blocked> {
        let (n, f) = (contact.normal, contact.feed);
        let section = self.section(axis, n, f)?;
        let to = sides(n, f);
        let place = Place {
            origin: tip,
            axes: [f, to[0], n],
        };
        let far = 2. * (declared[0].max(declared[1]) + self.spec.width_error_mm);
        let facets = self
            .own
            .facets_in(&place, [0., -far, 0.], [0., far, self.rim[0]]);
        let mut off = [None::<f64>; 2];
        for t in &facets {
            if facing(t).is_none_or(|m| dot(m, n) <= 0.) {
                continue;
            }
            let Some(ends) = crossing(t, &place, 0) else {
                continue;
            };
            for (k, off) in off.iter_mut().enumerate() {
                let sign = if k == 0 { 1. } else { -1. };
                // How far outside the flank a point of the surface is.
                let out = |p: Vec3| sign * p[1] - dot(section.flanks[k].point(p[2]), to[k]);
                let (a, b) = (out(ends[0]), out(ends[1]));
                if (a <= 0.) == (b <= 0.) {
                    continue;
                }
                let edge = sign * lerp(ends[0], ends[1], a / (a - b))[1] - declared[k];
                if off.is_none_or(|o| edge.abs() < o.abs()) {
                    *off = Some(edge);
                }
            }
        }
        Ok(off.map(|o| o.unwrap_or(0.)))
    }
    /// The declared edges at a contact, and how far the tool's own are off
    /// them.
    fn set(&self, contact: &Contact, pose: Pose) -> Result<([f64; 2], [f64; 2]), Blocked> {
        let declared = self.declared(contact, contact.feed)?;
        let edges = Self::edges(&declared, contact.normal, contact.feed);
        Ok((edges, self.edges_off(contact, pose, edges)?))
    }
    /// Of the width's error, what an edge on the mesh may be off anywhere: a
    /// point of the true surface is up to the mesh's error beside it.
    fn margin(&self) -> f64 {
        self.spec.width_error_mm - self.surface_error
    }
    /// Of that, what an edge may be off at a contact: the rest is what the
    /// mesh's error makes of a flank, and the room of claim 3.
    fn allowed(&self) -> f64 {
        self.margin() - ROOM * self.spec.width_error_mm - self.surface_error / self.cos
    }

    /// The tool set for the groove at `contact`, proven to cut nothing but it.
    pub(crate) fn place(
        &self,
        placer: &Placer,
        contact: &Contact,
        axis: Vec3,
        cancel: &impl CancelSignal,
    ) -> Result<Result<Placed, Blocked>, String> {
        if cancel.is_cancelled() {
            return Err("multi-axis planning cancelled".into());
        }
        if !placer.reaches(axis)? {
            let why = placer
                .machine
                .as_ref()
                .map_or_else(String::new, |m| m.unreachable(axis));
            return Ok(Err(Blocked::Machine(why)));
        }
        let tip = self.tip(contact, axis);
        let (edges, off) = match self.set(contact, (tip, axis)) {
            Ok(found) => found,
            Err(why) => return Ok(Err(why)),
        };
        for (k, side) in ["left", "right"].into_iter().enumerate() {
            if off[k].abs() > self.allowed() {
                let slope = self.sin / self.cos;
                let need = (off[k].abs()
                    + slope * self.path_error
                    + self.surface_error
                    + self.surface_error / self.cos)
                    / (1. - ROOM);
                return Ok(Err(Blocked::Groove(format!(
                    "the surface bends across the groove here, or the tool leans otherwise than asked: on the {side} its edge comes out {:.4} mm {} than the {:.4} mm a flat face has; cut less deep, use a more slender point, or allow a width_error_mm of at least {:.4}",
                    off[k].abs(),
                    if off[k] > 0. { "farther" } else { "nearer" },
                    edges[k],
                    (need * 1e4).ceil() / 1e4
                ))));
            }
        }
        let pose = (tip, axis);
        Ok(self
            .check(placer, (contact, pose), (contact, pose), cancel)?
            .map(|()| Placed {
                tip,
                axis,
                lift_mm: 0.,
            }))
    }

    /// The stretch from one contact to another; none where they are one
    /// place, and the tool stands, turns, or comes and goes along its axis.
    fn stretch(
        &self,
        (from, a): (&Contact, Pose),
        (to, b): (&Contact, Pose),
    ) -> Option<Result<Stretch, Blocked>> {
        if distance(from.point, to.point) <= ONE_PLACE * self.path_error {
            return None;
        }
        // The tip under a hollow goes less far than the curve on it, and
        // stands or goes back where that is as tight as the groove is deep.
        let hollow = || {
            Some(Err(Blocked::Groove(
                "the surface is hollow along the curve here, as tightly as the groove is deep, so the point would stand still or go back under it; cut less deep"
                    .into(),
            )))
        };
        let Some(feed) = unit(sub(b.0, a.0)) else {
            return hollow();
        };
        let Some(normal) = tangent(along(from.normal, to.normal, 1.), feed) else {
            return hollow();
        };
        let place = Place {
            origin: a.0,
            axes: [feed, cross(normal, feed), normal],
        };
        let [p, q] = [from, to].map(|c| place.local(c.point));
        if q[0] <= p[0] {
            return hollow();
        }
        let left = place.axes[1];
        let mut spread = 0f64;
        let (mut wide, mut edges) = ([[0.; 2]; 2], [[0.; 2]; 2]);
        for (k, contact) in [from, to].into_iter().enumerate() {
            let Some(way) = tangent(feed, contact.normal) else {
                return hollow();
            };
            // The axis asked for along this stretch: at a corner the
            // contact's own feed is between two.
            let along_it = Contact {
                feed: way,
                ..*contact
            };
            match self.declared(&along_it, way) {
                Ok(section) => {
                    wide[k] = Self::edges(&section, contact.normal, way);
                    spread = spread.max(section.spread);
                }
                Err(why) => return Some(Err(why)),
            }
            let to = sides(contact.normal, way);
            let at = place.local(contact.point)[1];
            edges[k] = [
                at + wide[k][0] * dot(to[0], left),
                -at - wide[k][1] * dot(to[1], left),
            ];
        }
        let change = (wide[0][0] - wide[1][0])
            .abs()
            .max((wide[0][1] - wide[1][1]).abs());
        Some(Ok(Stretch {
            place,
            length: distance(a.0, b.0),
            span: [p[0], q[0]],
            heights: [p[2], q[2]],
            edges,
            change,
            spread,
        }))
    }

    /// The most the cutter reaches along `way`, from its tip's centre, at a
    /// height over that.
    fn reach(&self, axis: Vec3, way: Vec3, normal: Vec3, height: f64) -> Result<f64, Blocked> {
        self.flank(axis, way, normal)
            .map(|f| dot(f.point(height), way).max(0.))
            .ok_or_else(|| {
                Blocked::Groove(
                    "the tool leans so far that the side of its point lies along the surface; lean it less"
                        .into(),
                )
            })
    }

    /// Where the cutter may enter the part between two contacts.
    fn opening(
        &self,
        (from, a): (&Contact, Pose),
        (to, b): (&Contact, Pose),
        run: Option<&Stretch>,
    ) -> Result<Opening, Blocked> {
        let error = self.margin();
        // A side of the cone nowhere leans less from the normal than this.
        let steepest = |normal: Vec3| {
            let lean = angle_between(a.1, normal).max(angle_between(b.1, normal));
            let half = metallic::atan2(self.sin, self.cos);
            metallic::sin((half - lean).max(NO_FLANK))
        };
        // Claim 4 is asked of the whole cut, `edges_gone`.
        let open = |from: &Contact, to: &Contact| !(from.closed || to.closed);
        if let Some(run) = run {
            let [f, _, n] = run.place.axes;
            let [low, high] = [
                run.heights[0].min(run.heights[1]) - run.spread,
                run.heights[0].max(run.heights[1]) + run.spread,
            ];
            let behind = self.reach(a.1, f.map(|v| -v), n, high)? + error;
            let ahead = self.reach(b.1, f, n, high)? + error;
            let [left, right] = [0, 1].map(|k| run.edges[0][k].min(run.edges[1][k]) + error);
            let run_out = steepest(n) > metallic::sin(NO_FLANK);
            return Ok(Opening {
                place: run.place,
                low: [run.span[0].min(0.) - behind, -right],
                high: [run.span[1].max(run.length) + ahead, left],
                surface: [low, high],
                under: steepest(n),
                through: run_out && open(from, to),
            });
        }
        // In one place: as far each way as either pose reaches.
        let (n, f) = (from.normal, from.feed);
        let place = Place {
            origin: from.point,
            axes: [f, cross(n, f), n],
        };
        // Across the cut the declared edges hold for a tool that stands, or
        // goes along its axis, at one contact. One that turns round a corner
        // has none: there it is what the cutter reaches.
        let stands = from == to;
        let mut spread = 0f64;
        let mut ways = [[0f64; 2]; 2];
        for (contact, pose) in [(from, a), (to, b)] {
            let section = self.declared(contact, contact.feed)?;
            spread = spread.max(section.spread);
            let centre = self.centre(pose.1, contact.normal);
            let edges = Self::edges(&section, contact.normal, contact.feed);
            for (k, ways) in ways.iter_mut().enumerate() {
                for (way, sign) in ways.iter_mut().zip([1., -1.]) {
                    let most = if k == 1 && stands {
                        edges[usize::from(sign < 0.)]
                    } else {
                        let aside = place.axes[k].map(|v| sign * v);
                        let aside = tangent(aside, contact.normal).unwrap_or(aside);
                        self.reach(pose.1, aside, contact.normal, centre + section.spread)?
                    };
                    *way = way.max(most);
                }
            }
        }
        Ok(Opening {
            place,
            low: [-ways[0][1] - error, -ways[1][1] - error],
            high: [ways[0][0] + error, ways[1][0] + error],
            surface: [-spread, spread],
            under: steepest(n),
            // The tool standing, coming or going is in the groove it is at an
            // end of, or part of the way of. One that turns there is not.
            through: stands
                && a.1 == b.1
                && steepest(n) > metallic::sin(NO_FLANK)
                && open(from, to),
        })
    }

    /// Whether the move between two contacts cuts the groove and nothing
    /// else: claim 1, and on a stretch along the curve claim 2 and as much of
    /// claim 3 as one move can tell.
    pub(crate) fn check(
        &self,
        placer: &Placer,
        from: (&Contact, Pose),
        to: (&Contact, Pose),
        cancel: &impl CancelSignal,
    ) -> Result<Result<(), Blocked>, String> {
        let run = match self.stretch(from, to).transpose() {
            Ok(run) => run,
            Err(why) => return Ok(Err(why)),
        };
        if let Some(run) = &run
            && let Err(why) = self.follows(run, from.1, to.1)
        {
            return Ok(Err(why));
        }
        let opening = match self.opening(from, to, run.as_ref()) {
            Ok(opening) => opening,
            Err(why) => return Ok(Err(why)),
        };
        let found = self.passes(placer, &opening, from.1, to.1, cancel)?;
        if (from.0.closed || to.0.closed) && found.clearance != PoseClearance::Clear {
            // Whether it is only that no side may be come out through here.
            let ends = [from, to].map(|(c, pose)| {
                (
                    Contact {
                        closed: false,
                        ..*c
                    },
                    pose,
                )
            });
            let [a, b] = [&ends[0], &ends[1]].map(|(c, pose)| (c, *pose));
            let opening = match self.opening(a, b, run.as_ref()) {
                Ok(opening) => opening,
                Err(why) => return Ok(Err(why)),
            };
            let open = self.passes(placer, &opening, from.1, to.1, cancel)?;
            if let (PoseClearance::Clear, Some(t)) = (&open.clearance, open.through.first()) {
                return Ok(Err(Self::stands(t)));
            }
        }
        Ok(match found.clearance {
            PoseClearance::Clear => Ok(()),
            PoseClearance::Gouge {
                depth_mm, point, ..
            } => Err(Blocked::Groove(format!(
                "the tool would go {depth_mm:.4} mm into the part beside the groove, at ({:.3}, {:.3}, {:.3}); keep the curve farther from what stands there, lean the tool away from it, or cut less deep",
                point[0], point[1], point[2]
            ))),
            PoseClearance::Unproven { reason, .. } => Err(Blocked::Unproven(reason)),
        })
    }

    fn passes(
        &self,
        placer: &Placer,
        opening: &Opening,
        from: Pose,
        to: Pose,
        cancel: &impl CancelSignal,
    ) -> Result<Passage, String> {
        placer.part.check_opening(
            &self.own,
            self.rest.as_ref(),
            opening,
            &placer.tool,
            &super::field::straight(from, to)?,
            self.clearance,
            MAX_TESTS,
            cancel,
        )
    }

    /// The most the depth is off along a stretch, or why it is no groove as
    /// declared.
    fn follows(&self, run: &Stretch, a: Pose, b: Pose) -> Result<f64, Blocked> {
        let margin = self.margin();
        if run.change > ROOM * self.spec.width_error_mm {
            return Err(Blocked::Groove(
                "the tool leans against the surface ever more along the curve, so the groove's width changes faster than width_error_mm lets one move follow; use an axis that keeps to the surface (SurfaceAxis)".into(),
            ));
        }
        let place = &run.place;
        let [f, left, n] = place.axes;
        let [from, to] = run.span;
        let wide = run.edges.iter().flatten().copied().fold(0., f64::max);
        let facets: Vec<[Vec3; 3]> = self
            .own
            .facets_in(place, [from, -wide, 0.], [to, wide, self.rim[0]])
            .into_iter()
            .filter(|t| facing(t).is_some_and(|m| dot(m, n) > 0.))
            .collect();

        // Claim 2: the surface's height over the line of the tip's centre.
        let below = [a.1, b.1].map(|axis| self.tip * metallic::sin(angle_between(axis, n)));
        let (least, most) = (below[0].min(below[1]), below[0].max(below[1]));
        let mut worst = 0f64;
        let mut covered: Vec<[f64; 2]> = vec![];
        for t in &facets {
            let Some([p, q]) = crossing(t, place, 1) else {
                continue;
            };
            let (p, q) = if p[0] <= q[0] { (p, q) } else { (q, p) };
            let (low, high) = (p[0].max(from), q[0].min(to));
            if low > high {
                continue;
            }
            let height = |x: f64| {
                let run = q[0] - p[0];
                let share = if run > 0. { (x - p[0]) / run } else { 0. };
                p[2] + share * (q[2] - p[2])
            };
            for h in [height(low), height(high)] {
                for under in [least, most] {
                    let off = h + under - self.spec.depth_mm;
                    if off.abs() > worst.abs() {
                        worst = off;
                    }
                }
            }
            covered.push([low, high]);
        }
        if worst.abs() > self.path_error + self.surface_error {
            return Err(Blocked::Groove(format!(
                "the groove would come out {:.4} mm {} than asked here, more than path_error_mm: the surface has an edge or a step under the curve; end the groove before it",
                worst.abs(),
                if worst > 0. { "deeper" } else { "shallower" }
            )));
        }
        covered.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut done = from;
        for [low, high] in covered.into_iter().chain([[to, to]]) {
            // A crack between two facets no wider than the path error is one
            // of the mesh, not of the part.
            if low > done + self.path_error {
                return Err(Blocked::Groove(
                    "the surface has a gap under the curve here; end the groove before it".into(),
                ));
            }
            done = done.max(high);
        }

        // The surface inside the declared groove lies over both flanks.
        for (k, way) in [left, left.map(|v| -v)].into_iter().enumerate() {
            let sign = if k == 0 { 1. } else { -1. };
            let inner = run.edges[0][k].max(run.edges[1][k]) - margin;
            let mut flanks = vec![];
            for axis in [a.1, b.1] {
                flanks.push(self.flank(axis, way, n).ok_or(Blocked::Cutter)?);
            }
            for t in &facets {
                for p in Self::strip(t, place, sign, inner, [from, to], self.rim[0]) {
                    let p = place.local(p);
                    let room = flanks
                        .iter()
                        .map(|flank| dot(flank.point(p[2]), way) - sign * p[1])
                        .fold(f64::INFINITY, f64::min);
                    // Numeric safety: the rounding of a flat face.
                    if room < margin - self.allowed() - 1e-9 {
                        return Err(self.narrow(place, run, f));
                    }
                }
            }
        }
        Ok(worst.abs())
    }
    fn narrow(&self, place: &Place, run: &Stretch, feed: Vec3) -> Blocked {
        let p = along(place.origin, feed, run.length / 2.);
        Blocked::Groove(format!(
            "at ({:.3}, {:.3}, {:.3}) the surface falls away beside the curve, so the groove would come out more than width_error_mm {} narrower than declared; cut less deep, use a more slender point, or allow a larger width_error_mm",
            p[0], p[1], p[2], self.spec.width_error_mm
        ))
    }
    /// The part of a facet on one side of a stretch, within `inner` of its
    /// line, over a span of it and above it.
    fn strip(
        t: &[Vec3; 3],
        place: &Place,
        sign: f64,
        inner: f64,
        [from, to]: [f64; 2],
        top: f64,
    ) -> Vec<Vec3> {
        let limits = [
            (0, -1., from),
            (0, 1., to),
            (1, -sign, 0.),
            (1, sign, sign * inner),
            (2, -1., 0.),
            (2, 1., top),
        ];
        let mut rest = t.to_vec();
        for (k, side, at) in limits {
            let [within, _] = parted(&rest, |p| side * (place.local(p)[k] - at));
            if within.len() < 3 {
                return vec![];
            }
            rest = within;
        }
        rest
    }

    /// Whether there is a side of the part in an opening that leans under the
    /// surface too far to be cut without claim 4.
    fn may_come_through(&self, opening: &Opening) -> bool {
        let deep = 2. * self.spec.depth_mm;
        let [low, high] = [opening.low, opening.high];
        opening.through
            && std::iter::once(&self.own).chain(&self.rest).any(|surface| {
                surface
                    .facets_in(
                        &opening.place,
                        [low[0], low[1], opening.surface[0] - deep],
                        [high[0], high[1], opening.surface[0]],
                    )
                    .iter()
                    .any(|t| opening.leans(t))
            })
    }
    /// The refusal of claim 4 at a facet of the side.
    fn stands(t: &[Vec3; 3]) -> Blocked {
        let p: Vec3 = std::array::from_fn(|k| (t[0][k] + t[1][k] + t[2][k]) / 3.);
        Blocked::Edge(format!(
            "the tool would come out through a side of the part that leans under the surface, at ({:.3}, {:.3}, {:.3}), and go into the part beside the groove, with the edge over that place left standing; lead the curve out to that edge and square to it, end it farther from it, cut less deep, or use a blunter point",
            p[0], p[1], p[2]
        ))
    }

    /// Claims 2 to 4 for a whole cut, its contacts with the tool on each:
    /// what was found of it, or why the groove is not all there.
    pub(crate) fn whole(
        &self,
        placer: &Placer,
        cut: &[(Contact, Pose)],
        cancel: &impl CancelSignal,
    ) -> Result<Result<GrooveReport, Blocked>, String> {
        let mut report = GrooveReport::new(&self.spec);
        // The stretches, where each begins along the cut, and the poses at
        // its ends. The tool turning in one place is none.
        let mut runs: Vec<(Stretch, f64, [Pose; 2])> = vec![];
        // What each comes out through of sides that lean too far under.
        let mut through: Vec<Vec<[Vec3; 3]>> = vec![];
        let mut sum = 0.;
        for w in cut.windows(2) {
            if cancel.is_cancelled() {
                return Err("multi-axis planning cancelled".into());
            }
            let run = match self.stretch((&w[0].0, w[0].1), (&w[1].0, w[1].1)) {
                None => continue,
                Some(Err(why)) => return Ok(Err(why)),
                Some(Ok(run)) => run,
            };
            match self.follows(&run, w[0].1, w[1].1) {
                Ok(off) => report.depth_off_mm = report.depth_off_mm.max(off),
                Err(why) => return Ok(Err(why)),
            }
            let (from, to) = ((&w[0].0, w[0].1), (&w[1].0, w[1].1));
            let opening = match self.opening(from, to, Some(&run)) {
                Ok(opening) => opening,
                Err(why) => return Ok(Err(why)),
            };
            through.push(if self.may_come_through(&opening) {
                self.passes(placer, &opening, from.1, to.1, cancel)?.through
            } else {
                vec![]
            });
            let length = run.length;
            runs.push((run, sum, [w[0].1, w[1].1]));
            sum += length;
        }
        for (contact, pose) in cut {
            match self.set(contact, *pose) {
                Ok((edges, off)) => {
                    let wide = edges[0] + edges[1];
                    report.width_mm = [report.width_mm[0].min(wide), report.width_mm[1].max(wide)];
                    report.edge_off_mm = report.edge_off_mm.max(off[0].abs()).max(off[1].abs());
                }
                Err(why) => return Ok(Err(why)),
            }
        }
        // Where the cut goes on without a corner from and to, at each stretch.
        let mut smooth = vec![[0., sum]; runs.len()];
        let corner = |i: usize| dot(runs[i - 1].0.place.axes[0], runs[i].0.place.axes[0]) < CORNER;
        let (mut from, mut to) = (0., sum);
        for (i, run) in runs.iter().enumerate() {
            if i > 0 && corner(i) {
                from = run.1;
            }
            smooth[i][0] = from;
        }
        for (i, run) in runs.iter().enumerate().rev() {
            smooth[i][1] = to;
            if i > 0 && corner(i) {
                to = run.1;
            }
        }
        let pose_at = |u: f64| -> Pose {
            let i = runs.partition_point(|r| r.1 <= u).clamp(1, runs.len()) - 1;
            let (run, start, [a, b]) = &runs[i];
            let share = ((u - start) / run.length).clamp(0., 1.);
            (lerp(a.0, b.0, share), turned(a.1, b.1, share))
        };
        let solid = placer
            .tool
            .cutter()
            .solid()
            .ok_or("a groove needs a cutter with a solid point")?;
        let inside = |points: &[Vec3], (tip, axis): Pose| {
            points.iter().all(|p| {
                let d = sub(*p, tip);
                let h = dot(d, axis);
                let out = along(d, axis, -h);
                let gap = solid.separation([dot(out, out).sqrt(), h]).0;
                gap <= -self.surface_error
            })
        };
        // A cell this short that no place of the cut takes whole is not cut.
        let shortest = self.spec.width_error_mm / 16.;
        for ((run, start, [a, b]), &[first, last]) in runs.iter().zip(&smooth) {
            let place = &run.place;
            let [f, left, n] = place.axes;
            let span = run.span;
            let height = (run.heights[0] + run.heights[1]) / 2.;
            let axis = turned(a.1, b.1, 0.5);
            for (sign, k) in [(1., 0), (-1., 1)] {
                let way = left.map(|v| sign * v);
                let inner = run.edges[0][k].max(run.edges[1][k]) - self.margin();
                let Some(flank) = self.flank(axis, way, n) else {
                    return Ok(Err(Blocked::Cutter));
                };
                // The cutter is widest there this far ahead of its tip.
                let ahead = dot(flank.point(height), f);
                let [low, high] = if sign > 0. { [0., inner] } else { [-inner, 0.] };
                let polygons: Vec<Vec<Vec3>> = self
                    .own
                    .facets_in(place, [span[0], low, 0.], [span[1], high, self.rim[0]])
                    .iter()
                    .filter(|t| facing(t).is_some_and(|m| dot(m, n) > 0.))
                    .map(|t| Self::strip(t, place, sign, inner, span, self.rim[0]))
                    .filter(|p| !p.is_empty())
                    .collect();
                let mut cells = vec![(span, polygons)];
                while let Some(([from, to], polygons)) = cells.pop() {
                    if cancel.is_cancelled() {
                        return Err("multi-axis planning cancelled".into());
                    }
                    let points: Vec<Vec3> = polygons.iter().flatten().copied().collect();
                    if points.is_empty() {
                        continue;
                    }
                    let middle = (from + to) / 2.;
                    let at = start + middle - ahead;
                    let on_it = (first..=last).contains(&at);
                    let own = start + middle.clamp(0., run.length);
                    let near = [at.clamp(first, last), own];
                    if near.into_iter().any(|u| inside(&points, pose_at(u))) {
                        continue;
                    }
                    if to - from <= shortest {
                        if on_it {
                            return Ok(Err(self.narrow(place, run, f)));
                        }
                        continue;
                    }
                    let halves = polygons.iter().map(|polygon| {
                        parted(polygon, |p| place.local(p)[0] - middle)
                            .map(|half| (half.len() > 2).then_some(half))
                    });
                    let (mut before, mut after) = (vec![], vec![]);
                    for [one, two] in halves {
                        before.extend(one);
                        after.extend(two);
                    }
                    cells.extend([([middle, to], after), ([from, middle], before)]);
                }
            }
        }

        // Claim 4.
        for (i, side) in through.iter().enumerate() {
            if side.is_empty() {
                continue;
            }
            let (run, start, [a, b]) = &runs[i];
            let [first, last] = smooth[i];
            let place = &run.place;
            let [f, left, n] = place.axes;
            for t in side {
                let Some(out) = facing(t) else {
                    continue;
                };
                // Straight up the side, for each mm out of the surface.
                let slope = dot(out, n);
                let up = along(n, out, -slope).map(|v| v / (1. - slope * slope));
                let across = dot(up, left);
                let mut within = true;
                for axis in [a.1, b.1] {
                    for (way, sign) in [(left, 1.), (left.map(|v| -v), -1.)] {
                        let Some(flank) = self.flank(axis, way, n) else {
                            return Ok(Err(Blocked::Cutter));
                        };
                        within &= sign * across <= dot(flank.way, way);
                    }
                }
                if !within {
                    return Ok(Err(Self::stands(t)));
                }
            }
            // What lies beyond an end of the stretch is another's where the
            // cut goes on: as much farther as that turns from this one.
            let wide = run.edges.iter().flatten().copied().fold(0., f64::max);
            let bend = |j: Option<usize>| {
                let to = j.and_then(|j| runs.get(j)).map(|r| r.0.place.axes[0]);
                to.map_or(0., |to| {
                    let turn = angle_between(f, to).min(1.);
                    wide * metallic::tan(turn)
                })
            };
            let span = [
                if *start <= first {
                    f64::NEG_INFINITY
                } else {
                    run.span[0] - bend(i.checked_sub(1))
                },
                if start + run.length >= last {
                    f64::INFINITY
                } else {
                    run.span[1] + bend(Some(i + 1))
                },
            ];
            for (sign, way) in [(1., left), (-1., left.map(|v| -v))] {
                let mut polygons: Vec<Vec<Vec3>> = side.iter().map(|t| t.to_vec()).collect();
                let mut ahead = 0.;
                for axis in [a.1, b.1] {
                    let Some(flank) = self.flank(axis, way, n) else {
                        return Ok(Err(Blocked::Cutter));
                    };
                    ahead += dot(flank.way, f) / 2.;
                    // Inside the section, less the width's error.
                    for polygon in &mut polygons {
                        [*polygon, _] = parted(polygon, |p| {
                            let p = place.local(p);
                            sign * p[1] - dot(flank.point(p[2]), way) + self.margin()
                        });
                    }
                }
                for polygon in &mut polygons {
                    [*polygon, _] = parted(polygon, |p| -sign * place.local(p)[1]);
                    for (at, out) in [(span[0], -1.), (span[1], 1.)] {
                        if at.is_finite() {
                            [*polygon, _] = parted(polygon, |p| out * (place.local(p)[0] - at));
                        }
                    }
                }
                polygons.retain(|p| p.len() > 2);
                while let Some(polygon) = polygons.pop() {
                    if cancel.is_cancelled() {
                        return Err("multi-axis planning cancelled".into());
                    }
                    let (mut low, mut high) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
                    for p in &polygon {
                        let p = place.local(*p);
                        for k in 0..3 {
                            low[k] = low[k].min(p[k]);
                            high[k] = high[k].max(p[k]);
                        }
                    }
                    let [x, y, z]: Vec3 = std::array::from_fn(|k| (low[k] + high[k]) / 2.);
                    // The cutter is widest there this far ahead of its tip.
                    let at = [start + x - ahead * z, start + x]
                        .map(|u| u.clamp(first.min(last), last.max(first)));
                    if at.into_iter().any(|u| inside(&polygon, pose_at(u))) {
                        continue;
                    }
                    // Halved where it is longest: along the cut, across it, or
                    // up the side.
                    let size: Vec3 = std::array::from_fn(|k| high[k] - low[k]);
                    let k = (0..3).max_by(|&i, &j| size[i].total_cmp(&size[j]));
                    let k = k.unwrap_or(0);
                    if size[k] <= shortest {
                        let [p, q, r] = [polygon[0], polygon[1], polygon[2]];
                        return Ok(Err(Self::stands(&[p, q, r])));
                    }
                    let halves = parted(&polygon, |p| place.local(p)[k] - [x, y, z][k]);
                    polygons.extend(halves.into_iter().filter(|p| p.len() > 2));
                }
            }
        }
        Ok(Ok(report))
    }
}
