//! A lathe whose spindle is also the C axis, its turret and every tool on it
//! (#15), over the moves of a mill-turn program.
//!
//! The declaration is [`Model`] with one rotary joint, C, that turns the work
//! with the chuck and its jaws. The turret is one joint more on the tool's
//! side ([`Rig::with_turret`]): a [`crate::kinematics::Kinematics`] cannot
//! hold it, since it tilts no tool but takes another into its place, and its
//! axis is as a rule the spindle's. Every tool of the job is a body on it by
//! the tool's own id, placed by its measured offset at the angle the turret
//! has when that tool works. So the tools beside the one at work are where
//! they are, and a refusal names the one that would meet the part.
//!
//! Every pair of bodies on different carriers, and every body and the stock,
//! is proven apart over the whole move by [`Query`]; anything else refuses
//! it. The tool at work and the stock are the cutting kernels' to check.
use super::{
    Drive, Model, Mount, Placed, Prepared, Process, RapidMode, Solid, ToolRoute, assembly_shapes,
    gauge, gauge_error,
    geometry::{Budget, Shape, add, sub},
    rotary::{
        Command, Follows, Loose, Meeting, Put, Query, Rig, Rigid, Role, STILL_MM, StockTree,
        Target, Track, along, measures, norm, place_of,
    },
};
use crate::{
    dexel::DexelStock,
    kinematics::{Joints, RotaryJoint, Side},
    motion::{PreparedCurve, Vec3},
    stock::CancelSignal,
    tool::PreparedAssembly,
    turning::{
        mill::Turret,
        ops::{ControlledPoint, tool_geometry},
        stock::TurnStock,
        tool::{Insert, TurningTool},
    },
};
use std::f64::consts::{PI, TAU};

/// Two directions, or two angles, nearer than this are one (up to the
/// rounding of a conversion from degrees).
const SAME: f64 = 1e-9;
/// The turret's place among the rotary joints: after C.
const TURRET: usize = 1;

/// A tool on the turret.
pub(crate) enum LatheTool<'a> {
    Turning {
        tool: &'a TurningTool,
        controlled_point: ControlledPoint,
    },
    /// `axis`: from the tip along the tool, in the lathe's directions.
    Live {
        tool: &'a PreparedAssembly,
        axis: Vec3,
    },
}
impl LatheTool<'_> {
    fn id(&self) -> &str {
        match self {
            Self::Turning { tool, .. } => &tool.id,
            Self::Live { tool, .. } => &tool.definition().id,
        }
    }
}

/// What stands in the chuck.
#[derive(Clone, Copy)]
pub(crate) enum LatheStock<'a> {
    Turned(&'a TurnStock),
    Milled(&'a DexelStock),
}
/// Where the main spindle is during a move.
#[derive(Clone, Copy)]
pub(crate) enum WorkSpindle {
    /// C goes from one angle to the other.
    At([f64; 2]),
    /// It turns, or stopped where nobody knows.
    Any,
}
/// How the tip runs, in the lathe's own coordinates.
pub(crate) enum LathePath<'a> {
    /// Every axis straight from its one end to the other, together or
    /// (`independent`) each on its own.
    Line { ends: [Vec3; 2], independent: bool },
    /// A circle, C held.
    Curve(&'a PreparedCurve),
}

/// To a work position. The spindle's axis is the part's: the offset's error
/// along it does not turn, and there is none across it.
const WORK: Put = Put::Offset(Follows::Workpiece);
/// How well the slides' places are known over a move.
struct Known {
    command: Command,
    /// How far another tool's offset may have each off for its own.
    apart: Vec3,
}
impl Known {
    /// From one place to another, each put there as said.
    fn moved(put: &[Put; 2]) -> Self {
        Self::lent(put, [None; 2])
    }
    /// The same, where the offset with this `error` of another tool than the
    /// one at work has the slides at one end or both.
    fn lent(put: &[Put; 2], error: [Option<[Vec3; 2]>; 2]) -> Self {
        let lent = error.map(|e| [e.is_some(); 3]);
        Self {
            command: Command::stands(&put.map(|p| [p; 3]), &lent),
            apart: std::array::from_fn(|k| {
                (error.iter().flatten().flatten()).fold(0., |most: f64, e| most.max(e[k].abs()))
            }),
        }
    }
}
struct Station {
    id: String,
    gauge: Vec3,
    /// The calibration interval of `gauge` about it.
    error: [Vec3; 2],
    /// The turret's angle with this tool at work.
    angle: f64,
}
/// Boxes round the stock as it was after `made` moves. Stock is only ever
/// removed, so they enclose it afterwards too.
struct Boxes {
    made: u64,
    turned: bool,
    tree: StockTree,
}

pub(crate) struct Lathe {
    prepared: Prepared,
    /// The declared bodies, then the tools in the order of `stations`.
    bodies: Vec<Placed>,
    stations: Vec<Station>,
    turret: bool,
    boxes: Option<Boxes>,
}

/// Turning shapes need not fit their tool closer than this (mm), however fine
/// a resolution the model asks for: a drill of 50 is then some 500 planes, and
/// the work grows with them.
const FINEST_MM: f64 = 1e-3;

/// A turning tool as the convex solids it is made of, the controlled point at
/// the origin, in the lathe's directions. Each encloses its piece and passes
/// no face of it by more than `resolution` ([`Shape::enclosing`]): the pieces
/// of [`tool_geometry`] already stand round every arc of the insert, the
/// largest insert of its tolerance, and a bar.
///
/// A drill's outline is the half of its section on one side of the axis: the
/// drill is that turned about the axis, and its chuck stands on both sides.
pub(super) fn turning_shapes(
    tool: &TurningTool,
    controlled_point: ControlledPoint,
    resolution: f64,
    cancel: &impl CancelSignal,
) -> Result<Vec<Shape>, String> {
    let geometry = tool_geometry(tool, controlled_point)?;
    if tool
        .body
        .as_ref()
        .and_then(|b| b.insert.as_ref())
        .is_some_and(|b| b.curved_for_diameter_mm.is_some())
    {
        return Err(format!(
            "curved face-grooving tool {} needs complete ToolCalibration.body_solids: its axisymmetric stock envelope cannot locate the physical body in 3D",
            tool.id
        ));
    }
    let resolution = resolution.max(FINEST_MM);
    let tip = geometry.tip;
    let place = |v: &Vec3| [v[1] - tip[1], v[2], v[0] - tip[0]];
    let drill = matches!(tool.insert, Insert::Drill { .. });
    // A model of the holder is the whole of it.
    let half = drill && tool.body.as_ref().is_none_or(|b| b.model.is_none());
    let mut shapes = vec![];
    let mut enclose = |points: &[Vec3], resolution: f64| {
        if cancel.is_cancelled() {
            return Err("machine crash check cancelled".to_string());
        }
        shapes.push(Shape::enclosing(points, resolution));
        Ok(())
    };
    for piece in &geometry.insert_body {
        let points: Vec<Vec3> = piece.iter().map(place).collect();
        if drill {
            // Half of what it may be off goes to the round, half to the planes.
            enclose(&revolved(&points, resolution / 2.), resolution / 2.)?;
        } else {
            enclose(&points, resolution)?;
        }
    }
    for piece in &geometry.holder_body {
        let mut points: Vec<Vec3> = piece.iter().map(place).collect();
        enclose(&points, resolution)?;
        // Drawn on the side the tool's own side puts it.
        let one_side = [1., -1.]
            .iter()
            .any(|side| points.iter().all(|p| side * p[0] >= -SAME));
        if half && one_side {
            points.iter_mut().for_each(|p| p[0] = -p[0]);
            enclose(&points, resolution)?;
        }
    }
    Ok(shapes)
}
/// Points whose convex hull encloses that of `section`, (radius, 0, z), turned
/// about the axis: a regular polygon round each point's circle, by at most
/// `resolution`, all of them the same way round, with a side square to X and
/// one to Y, where it reaches no farther than the circle.
fn revolved(section: &[Vec3], resolution: f64) -> Vec<Vec3> {
    let most = section.iter().fold(0_f64, |m, p| m.max(p[0].abs()));
    if most == 0. {
        return section.to_vec();
    }
    let n = (PI / (most / (most + resolution)).acos()).ceil() as usize;
    let n = n.next_multiple_of(4).max(4);
    let out = 1. / (PI / n as f64).cos();
    let mut points = vec![];
    for p in section {
        if p[0] == 0. {
            points.push(*p);
            continue;
        }
        points.extend((0..n).map(|k| {
            let (sin, cos) = (TAU * (k as f64 + 0.5) / n as f64).sin_cos();
            [p[0] * out * cos, p[0] * out * sin, p[2]]
        }));
    }
    points
}

/// The greatest size anything in the box has.
fn size(range: &[Vec3; 2]) -> f64 {
    norm(std::array::from_fn(|k| {
        range[0][k].abs().max(range[1][k].abs())
    }))
}

/// The declaration fits the job's lathe: one C axis, turning the same way
/// about the same line, and nothing that belongs to another kind of check.
fn agrees(model: &Model, c: &RotaryJoint, independent_rapids: bool) -> Result<(), String> {
    if model.process != Process::Turning {
        return Err(
            "the machine model of a mill-turn job is a lathe's (process \"turning\")".into(),
        );
    }
    let declared = model
        .kinematics
        .as_ref()
        .filter(|k| k.joints.len() == 1 && k.joints[0].side == Side::Work)
        .ok_or("the machine model of a mill-turn job needs its C axis: kinematics with that one work side joint (LatheAxes.kinematics gives it)")?;
    let joint = &declared.joints[0];
    let near = |a: f64, b: f64| (a - b).abs() <= SAME * (1. + a.abs());
    let same_travel = match (joint.travel_rad, c.travel_rad) {
        (None, None) => true,
        (Some(a), Some(b)) => near(a[0], b[0]) && near(a[1], b[1]),
        _ => false,
    };
    if joint.word != c.word
        || (0..3).any(|k| !near(joint.axis[k], c.axis[k]))
        || !same_travel
        || !near(joint.max_rate_rad_s, c.max_rate_rad_s)
    {
        return Err(
            "the machine model's C axis is not the job's: declare the same direction, travel and rate in both"
                .into(),
        );
    }
    let place = &declared.part_to_machine;
    if [place.x, place.y, place.z] != [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
        return Err(
            "the machine model turns the part against the lathe's axes: part_to_machine of a lathe only shifts it"
                .into(),
        );
    }
    let off = [0, 1].map(|k| place.origin_mm[k] - joint.point_mm[k]);
    if metallic::hypot(off[0], off[1]) > model.options.tolerance_mm {
        return Err(
            "the machine model's C axis does not pass through the part's own axis (x = y = 0)"
                .into(),
        );
    }
    if (model.rapid_mode == RapidMode::AxisIndependent) != independent_rapids {
        return Err(
            "the machine model's rapid_mode and the lathe's independent_rapids say different things of a rapid"
                .into(),
        );
    }
    if !model.tool_change_routes.is_empty() || !model.program_end_route_mm.is_empty() {
        return Err("a mill-turn program states every move to and from a tool change itself, and the index is checked as the turret's turn: leave tool_change_routes and program_end_route_mm out of its machine model".into());
    }
    if let Some(b) = model.bodies.iter().find(|b| !b.indexed_solids.is_empty()) {
        return Err(format!(
            "machine body {}: on a mill-turn lathe the turret turns its bodies, so they have one shape: leave indexed_solids out",
            b.id
        ));
    }
    Ok(())
}

impl Lathe {
    pub fn new(
        declared: &Model,
        turret: Option<&Turret>,
        c: &RotaryJoint,
        independent_rapids: bool,
        tools: &[(u32, LatheTool<'_>)],
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        agrees(declared, c, independent_rapids)?;
        if let Some(t) = turret {
            if !t.point_mm.iter().all(|v| v.is_finite() && v.abs() <= 1e6)
                || (norm(t.axis) - 1.).abs() > SAME
            {
                return Err("the turret needs a unit axis and a finite point of it".into());
            }
            if let Some(id) = t
                .stations_rad
                .keys()
                .find(|id| !tools.iter().any(|(_, tool)| tool.id() == **id))
            {
                return Err(format!(
                    "the turret has a station for {id:?}, which is no tool of the job: declare what else it holds as bodies of the machine model (component other_tools)"
                ));
            }
        }
        if let Some(t) = declared
            .tools
            .iter()
            .find(|t| !tools.iter().any(|(_, tool)| tool.id() == t.tool))
        {
            return Err(format!(
                "the machine model calibrates {:?}, which is no tool of the job",
                t.tool
            ));
        }
        let mut model = declared.clone();
        // The index is checked as the turn it is ([`Lathe::change`]), so no
        // envelope stands for it: `Model::prepare` reads this one only as a
        // solid.
        model.tool_change_routes = declared
            .tools
            .iter()
            .map(|t| {
                let route = ToolRoute {
                    reference: "the turret's declared axis".into(),
                    before_index_mm: vec![],
                    index_envelopes: vec![Solid::Box {
                        min_mm: [-1.; 3],
                        max_mm: [1.; 3],
                    }],
                    replaces: vec!["@tool".into()],
                    after_index_mm: vec![],
                };
                (t.tool.clone(), route)
            })
            .collect();
        let mut prepared = model.prepare(cancel)?;
        if let Some(t) = turret {
            prepared.rig = prepared.rig.with_turret(t.axis, t.point_mm);
        }
        let rig = &prepared.rig;
        let mut bodies = prepared.state("")?;
        for b in &mut bodies {
            let on_turret = turret.is_some()
                && b.carrier == rig.mount(Mount::Head)
                && model.bodies.iter().any(|d| {
                    d.id == b.id && matches!(d.component.as_str(), "turret" | "other_tools")
                });
            if on_turret {
                b.carrier = rig.spindle();
            }
            b.measures = measures(rig, &b.shapes, b.carrier);
        }
        let mut work = Budget {
            remaining: model.options.max_axis_tests,
            cancel,
        };
        let mut stations = vec![];
        for (offset, tool) in tools {
            let id = tool.id();
            let calibration = model.tools.iter().find(|t| t.tool == id).ok_or_else(|| {
                format!("the machine model has no calibration of tool {id:?}: every tool on the turret is part of the check, so each needs its measured offset")
            })?;
            if calibration.length_register != *offset {
                return Err(format!(
                    "tool {id:?}: the machine model calibrates offset {}, and the job calls offset {offset}",
                    calibration.length_register
                ));
            }
            if bodies.iter().any(|b| b.id == id) {
                return Err(format!(
                    "{id:?} is both a tool of the job and a body of the machine model: the tool is checked by its own shape, so leave the body out"
                ));
            }
            let angle = match turret {
                None => 0.,
                Some(t) => *t.stations_rad.get(id).ok_or_else(|| {
                    format!("the turret has no station for tool {id:?}: give the angle it stands at with that tool at work")
                })?,
            };
            if !(angle.is_finite() && angle.abs() <= 1e6) {
                return Err(format!("the turret's angle for tool {id:?} must be finite"));
            }
            let shapes = if calibration.body_solids.is_empty() {
                match tool {
                    LatheTool::Turning {
                        tool,
                        controlled_point,
                    } => turning_shapes(
                        tool,
                        *controlled_point,
                        model.options.spatial_resolution_mm,
                        cancel,
                    )?,
                    LatheTool::Live { tool, axis } => {
                        let stand = along(*axis);
                        assembly_shapes(tool, model.options.spatial_resolution_mm, &mut work)?
                            .iter()
                            .map(|s| s.transformed(|p| stand.point(p), |v| stand.direction(v)))
                            .collect()
                    }
                }
            } else {
                calibration
                    .body_solids
                    .iter()
                    .map(|s| s.prepare(model.options.tolerance_mm, &mut work))
                    .collect::<Result<_, _>>()?
            };
            let station = Station {
                id: id.to_string(),
                gauge: gauge(calibration),
                error: gauge_error(calibration),
                angle,
            };
            let tip = rig.tip_zero(&Rigid::identity(), station.gauge);
            // From where it works back to the turret's own zero.
            let back = at_zero(rig, angle);
            let shapes: Vec<Shape> = shapes
                .iter()
                .map(|s| s.transformed(|p| back.point(add(tip, p)), |v| back.direction(v)))
                .collect();
            let carrier = rig.spindle();
            bodies.push(Placed {
                id: station.id.clone(),
                measures: measures(rig, &shapes, carrier),
                shapes,
                carrier,
                coefficients: model.coefficients(Mount::Head),
                workpiece: false,
                tip: false,
                enclosure_only: true,
            });
            stations.push(station);
        }
        Ok(Self {
            prepared,
            bodies,
            stations,
            turret: turret.is_some(),
            boxes: None,
        })
    }

    fn station(&self, tool: &str) -> Result<usize, String> {
        self.stations
            .iter()
            .position(|s| s.id == tool)
            .ok_or_else(|| format!("tool {tool:?} is not on the machine model's turret"))
    }
    /// Every joint with a tool's tip at a place of the lathe.
    fn joints(&self, k: usize, tip: Vec3, c: f64) -> Joints {
        let (rig, s) = (&self.prepared.rig, &self.stations[k]);
        Joints {
            linear_mm: sub(
                rig.place.point(tip),
                rig.tip_zero(&Rigid::identity(), s.gauge),
            ),
            rotary_rad: [c, s.angle],
        }
    }

    /// The linear axes, over the box from `lo` to `hi`, inside the travel the
    /// model declares, whatever the calibration is within its interval.
    fn travel(&self, k: usize, lo: Vec3, hi: Vec3) -> Result<(), String> {
        let m = &self.prepared.model;
        let work = size(&[m.work_error_min_mm, m.work_error_max_mm]);
        let error = self.stations[k].error;
        for (axis, name) in ["X", "Y", "Z"].into_iter().enumerate() {
            let a = &m.axes[axis];
            let inside = if a.drive == Drive::Fixed {
                [lo, hi]
                    .iter()
                    .all(|q| (q[axis] - a.min_mm).abs() <= m.options.tolerance_mm)
            } else {
                lo[axis] + error[0][axis] - work >= a.min_mm - STILL_MM
                    && hi[axis] + error[1][axis] + work <= a.max_mm + STILL_MM
            };
            if !inside {
                return Err(format!(
                    "machine axis {name} would run {:.3} to {:.3} with {:?}, outside the machine model's travel {} to {}",
                    lo[axis], hi[axis], self.stations[k].id, a.min_mm, a.max_mm
                ));
            }
        }
        Ok(())
    }

    /// One move with `tool` at work: every pair of bodies and the stock.
    /// `on_stock`: no kernel has shown the tool itself clear of the stock.
    /// `made` numbers the move; it only rises.
    #[allow(clippy::too_many_arguments)]
    pub fn check<C: CancelSignal>(
        &mut self,
        tool: &str,
        path: &LathePath<'_>,
        spindle: WorkSpindle,
        stock: LatheStock<'_>,
        on_stock: bool,
        made: u64,
        cancel: &C,
    ) -> Result<(), String> {
        let known = Known::moved(&[WORK; 2]);
        self.run(tool, path, spindle, stock, on_stock, known, made, cancel)
    }
    /// The control takes the turret from where `tool` was parked to a machine
    /// position, `ends` being the tool's tips, each axis at its own rate.
    pub fn leave<C: CancelSignal>(
        &mut self,
        tool: &str,
        ends: [Vec3; 2],
        spindle: WorkSpindle,
        stock: LatheStock<'_>,
        made: u64,
        cancel: &C,
    ) -> Result<(), String> {
        let path = LathePath::Line {
            ends,
            independent: true,
        };
        let known = Known::moved(&[WORK, Put::Machine]);
        self.run(tool, &path, spindle, stock, true, known, made, cancel)
    }
    #[allow(clippy::too_many_arguments)]
    fn run<C: CancelSignal>(
        &mut self,
        tool: &str,
        path: &LathePath<'_>,
        spindle: WorkSpindle,
        stock: LatheStock<'_>,
        on_stock: bool,
        known: Known,
        made: u64,
        cancel: &C,
    ) -> Result<(), String> {
        let k = self.station(tool)?;
        let [c0, c1] = match spindle {
            WorkSpindle::At(c) => c,
            WorkSpindle::Any => [0.; 2],
        };
        let angle = self.stations[k].angle;
        let rotary = [[c0, angle], [c1, angle]];
        let track = match path {
            LathePath::Line { ends, independent } => {
                let [from, to] = [self.joints(k, ends[0], c0), self.joints(k, ends[1], c1)];
                let (p, q) = (from.linear_mm, to.linear_mm);
                self.travel(
                    k,
                    std::array::from_fn(|i| p[i].min(q[i])),
                    std::array::from_fn(|i| p[i].max(q[i])),
                )?;
                Track::joints(&from, &to, *independent)
            }
            LathePath::Curve(curve) => {
                let curve: &PreparedCurve = curve;
                let bounds = curve.bounds();
                let at = |p: Vec3| self.joints(k, p, c0).linear_mm;
                self.travel(k, at(bounds.min), at(bounds.max))?;
                // The lathe's coordinates only shift into the machine's.
                let shift = at([0.; 3]);
                let position =
                    move |s: f64| -> Result<Vec3, String> { Ok(add(curve.position(s)?, shift)) };
                Track::along(&rotary, Box::new(position), curve.length_mm() * 1.00000001)
            }
        };
        self.apart(
            Some(k),
            track,
            rotary,
            matches!(spindle, WorkSpindle::Any),
            stock,
            on_stock,
            known,
            made,
            cancel,
        )
    }

    /// The turret indexed from one tool to another where the machine stands,
    /// whichever way it turns, and the new tool's tip then brought to `tip`,
    /// from where its own offset has put it. `from`: the tool before it and
    /// its tip; none at the start, where the model says how the machine
    /// stands. `placed`: the control took the turret to a machine position
    /// for it. `again`: at the start of a second run, where the program's last
    /// tool was put away.
    ///
    /// What put the axes there counts: a machine position, which the work
    /// offset has no part in, or the words of the tool before it, whose own
    /// offset's error is then not the new one's.
    #[allow(clippy::too_many_arguments)]
    pub fn change<C: CancelSignal>(
        &mut self,
        from: Option<(&str, Vec3)>,
        to: &str,
        tip: Vec3,
        c: Option<f64>,
        placed: bool,
        again: bool,
        stock: LatheStock<'_>,
        made: u64,
        cancel: &C,
    ) -> Result<(), String> {
        let k = self.station(to)?;
        let far = if again {
            "start and end the program (initial_position_mm)"
        } else {
            "declare a tool_change_position_mm"
        };
        let any = c.is_none();
        let c = c.unwrap_or(0.);
        let m = &self.prepared.model;
        let (independent, start) = (
            m.rapid_mode == RapidMode::AxisIndependent,
            m.initial_axes_mm,
        );
        let mut before = None;
        let stands = match (from, &m.initial_tool) {
            (Some((tool, at)), _) => {
                let j = self.station(tool)?;
                before = Some(j);
                self.joints(j, at, c).linear_mm
            }
            (None, Some(tool)) => {
                let j = self.station(tool)?;
                before = Some(j);
                let expected = self.joints(j, tip, c).linear_mm;
                if norm(sub(expected, start)) > m.options.tolerance_mm {
                    return Err(format!(
                        "the machine model starts at {start:?} with {tool:?}, whose tip is then not at the job's start position"
                    ));
                }
                start
            }
            (None, None) => start,
        };
        let put = if placed || from.is_none() {
            Put::Machine
        } else {
            WORK
        };
        let lent = before
            .filter(|j| *j != k && put != Put::Machine)
            .map(|j| self.stations[j].error);
        if self.turret && before != Some(k) {
            let here = Joints {
                linear_mm: stands,
                rotary_rad: [c, 0.],
            };
            let track = Track::joints(&here, &here, false).round(TURRET);
            self.apart(
                None,
                track,
                [[c, 0.], [c, TAU]],
                any,
                stock,
                true,
                Known::lent(&[put; 2], [lent; 2]),
                made,
                cancel,
            )
            .map_err(|e| {
                format!("indexing the turret to {to:?} where it stands: {e}; {far} farther from the work")
            })?;
        }
        let there = self.joints(k, tip, c);
        self.travel(k, there.linear_mm, there.linear_mm)?;
        let from = Joints {
            linear_mm: stands,
            ..there
        };
        let angle = self.stations[k].angle;
        self.apart(
            Some(k),
            Track::joints(&from, &there, independent),
            [[c, angle]; 2],
            any,
            stock,
            true,
            Known::lent(&[put, WORK], [lent, None]),
            made,
            cancel,
        )
        .map_err(|e| {
            let place = if again { "start" } else { "tool change" };
            format!("bringing {to:?} to the {place} position after the index: {e}")
        })
    }

    #[allow(clippy::too_many_arguments)]
    fn apart<C: CancelSignal>(
        &mut self,
        active: Option<usize>,
        mut track: Track<'_>,
        mut rotary: [[f64; 2]; 2],
        any: bool,
        stock: LatheStock<'_>,
        on_stock: bool,
        known: Known,
        made: u64,
        cancel: &C,
    ) -> Result<(), String> {
        let Self {
            prepared,
            bodies,
            stations,
            boxes,
            ..
        } = self;
        let (rig, m) = (&prepared.rig, &prepared.model);
        if any {
            track = track.spinning(rig);
            (rotary[0][0], rotary[1][0]) = (0., TAU);
        }
        // A gauge offset is measured in the lathe's directions, with its tool
        // at work.
        let measured = Rigid {
            shift: [0.; 3],
            ..at_zero(rig, rotary[0][TURRET])
        };
        let mut loose = Loose::new(
            rig,
            &measured,
            &rotary,
            [m.work_error_min_mm, m.work_error_max_mm],
            active.map_or([[0.; 3]; 2], |k| stations[k].error),
            known.apart,
            known.command,
            !track.certain(),
        );
        if any || active.is_none() {
            // The slides run nowhere while the spindle or the turret turns
            // by itself.
            loose.lag = 0.;
        }
        let query = Query {
            rig,
            track: &track,
            tolerance: m.options.tolerance_mm,
            resolution: m.options.spatial_resolution_mm,
        };
        let mut work = Budget {
            remaining: m.options.max_axis_tests,
            cancel,
        };
        let working = |b: &Placed| active.is_some_and(|k| stations[k].id == b.id);
        let role = |b: &Placed| Role {
            tip: working(b),
            ..Role::of(b)
        };
        // Another tool than the one the program positions is as far off as
        // its own calibration allows.
        let own = |b: &Placed| {
            stations
                .iter()
                .find(|s| s.id == b.id && !working(b))
                .map_or(0., |s| size(&s.error))
        };
        let wider = |e: [Vec3; 2], by: f64| [e[0].map(|v| v - by), e[1].map(|v| v + by)];
        let is_tool = |id: &str| stations.iter().any(|s| s.id == id);
        let refuse = |a: &str, b: &str, found: &Meeting| {
            let name = |id: &str| {
                if id == "@stock" {
                    "the part".to_string()
                } else if is_tool(id) {
                    format!("tool {id}")
                } else {
                    id.to_string()
                }
            };
            let beside = [a, b]
                .into_iter()
                .find(|id| is_tool(id) && active.is_none_or(|k| stations[k].id != **id));
            format!(
                "{} {} {} at {}{}",
                name(a),
                if found.overlap {
                    "would hit"
                } else {
                    "is not shown clear of"
                },
                name(b),
                place_of(rig, &found.joints),
                beside.map_or(String::new(), |id| format!(
                    ". Take {id} out of the turret for this job or put it on another station, or use a longer tool here"
                ))
            )
        };
        let (table, carried) = (rig.mount(Mount::Table), rig.mount(Mount::Workpiece));
        for (i, a) in bodies.iter().enumerate() {
            for b in &bodies[i + 1..] {
                // What stands on one carrier does not move against itself.
                if a.carrier == b.carrier || prepared.allows(&a.id, &b.id) {
                    continue;
                }
                let error = wider(loose.between(role(a), role(b)), own(a) + own(b));
                let target = Target::Body(b);
                if let Some(found) = query.meet(a, &target, error, f64::INFINITY, &mut work)? {
                    return Err(refuse(&a.id, &b.id, &found));
                }
            }
            if a.carrier == carried || prepared.allows(&a.id, "@stock") || working(a) && !on_stock {
                continue;
            }
            for renew in [false, true] {
                if renew && boxes.as_ref().is_some_and(|b| b.made == made) {
                    break;
                }
                if renew || boxes.is_none() {
                    *boxes = Some(Boxes::of(stock, made, cancel)?);
                }
                let Some(held) = boxes.as_ref() else { break };
                // A turned body looks the same however its spindle stands.
                let carrier = if held.turned { table } else { carried };
                if a.carrier == carrier {
                    break;
                }
                let target = Target::Stock {
                    tree: &held.tree,
                    place: rig.place,
                    carrier,
                };
                let part = Role {
                    slide: rig.slide(carrier),
                    workpiece: true,
                    tip: false,
                };
                let error = wider(loose.between(role(a), part), own(a));
                let Some(found) = query.meet(a, &target, error, f64::INFINITY, &mut work)? else {
                    break;
                };
                if renew || held.made == made {
                    return Err(refuse(&a.id, "@stock", &found));
                }
            }
        }
        Ok(())
    }
}
impl Boxes {
    fn of(stock: LatheStock<'_>, made: u64, cancel: &impl CancelSignal) -> Result<Self, String> {
        let (turned, tree) = match stock {
            LatheStock::Turned(s) => (true, StockTree::round(s, cancel)?),
            LatheStock::Milled(s) => (false, StockTree::dexel(s, cancel)?),
        };
        Ok(Self { made, turned, tree })
    }
}
/// What takes a body from its place with the turret at `angle` to its place
/// with the turret at zero.
fn at_zero(rig: &Rig, angle: f64) -> Rigid {
    rig.turned(rig.spindle(), &[0., angle]).inverse()
}

#[cfg(test)]
mod tests {
    use super::super::geometry::{Pair, dot};
    use super::super::{Axis, Body, Model, Options, ToolCalibration};
    use super::*;
    use crate::{
        motion::WorkFrame,
        stock::NEVER,
        turning::{
            body::{InsertBody, ToolBody, test_solid_bar},
            model::testing,
            ops::hull,
            size::SizeTolerance,
            stock::{TurnSide, TurnStockSpec},
            tool::{Bar, Hand, Holder, Outline, Segment},
        },
        verification::Status,
    };

    const RESOLUTION: f64 = 0.05;

    fn tool(insert: Insert, rn: f64, side: TurnSide, edge_deg: f64) -> TurningTool {
        let drill = matches!(insert, Insert::Drill { .. });
        TurningTool {
            id: "tool".into(),
            holder: Holder::rectangle(&insert, rn, side, 16., 60., 1.).unwrap(),
            insert,
            nose_radius_mm: rn,
            side,
            hand: Hand::Right,
            body: Some(ToolBody {
                insert: (!drill).then_some(InsertBody {
                    insert_thickness_mm: 3.18,
                    insert_clearance_deg: 7.,
                    rake_deg: 0.,
                    inclination_deg: 0.,
                    edge_deg,
                    curved_for_diameter_mm: None,
                    blade_clearance: None,
                    size_tolerance: None,
                }),
                holder_y_mm: [-8., 8.],
                bar_axis_y_mm: 0.,
                solid_bar: None,
                model: None,
            }),
        }
    }
    /// The neutral 35 degree insert: both its edges 17.5 degrees off X.
    fn neutral() -> TurningTool {
        let insert = Insert::iso_turning(35., 72.5, 14., 0.8).unwrap();
        tool(insert, 0.8, TurnSide::Outer, -17.5)
    }

    /// Each kind of insert, right-handed.
    fn kinds() -> Vec<(String, TurningTool)> {
        let mut all = vec![("wedge 35 neutral".to_string(), neutral())];
        for (code, approach) in [
            ("VNMG160408", 72.5),
            ("VNMG160408", 93.),
            ("DNMG150608", 93.),
            ("CNMG120408", 95.),
            ("WNMG080408", 95.),
            ("TNMG160408", 91.),
            ("SNMG120408", 75.),
            ("RCMT10T3M0", 95.),
        ] {
            for side in [TurnSide::Outer, TurnSide::Inner] {
                let (insert, rn) = Insert::iso_code(code, approach).unwrap();
                let mut t = tool(insert, rn, side, approach - 90.);
                // A clamped negative insert.
                if code.as_bytes()[1] == b'N' {
                    let b = t.body.as_mut().unwrap().insert.as_mut().unwrap();
                    (b.insert_clearance_deg, b.rake_deg, b.inclination_deg) = (0., -6., -6.);
                }
                if side == TurnSide::Inner {
                    t.holder.bar = Some(Bar {
                        diameter_mm: 16.,
                        axis_x_mm: 10.,
                        z_mm: [15., 90.],
                        min_bore_diameter_mm: None,
                    });
                }
                all.push((format!("{code} at {approach} {side:?}"), t));
            }
        }
        let (insert, rn) = Insert::iso_code("CNMG120408", 95.).unwrap();
        let mut sized = tool(insert, rn, TurnSide::Outer, 5.);
        sized
            .body
            .as_mut()
            .unwrap()
            .insert
            .as_mut()
            .unwrap()
            .size_tolerance = Some(SizeTolerance {
            d_mm: 0.08,
            m_mm: 0.13,
        });
        all.push(("CNMG120408 of the largest size".into(), sized));
        let groove = Insert::Groove {
            width_mm: 3.,
            depth_mm: 12.,
            side_turn_depth_mm: None,
        };
        let face = Insert::FaceGroove {
            width_mm: 3.,
            depth_mm: 12.,
        };
        let thread = Insert::Thread {
            profile_angle_deg: 60.,
            depth_mm: 2.,
        };
        let drill = |point_angle_deg| Insert::Drill {
            diameter_mm: 12.,
            point_angle_deg,
            flute_length_mm: 40.,
        };
        // A form tool with a notch in its back: not convex.
        let line = |to_mm| Segment::Line { to_mm };
        let notched = Insert::Outline {
            outline: Outline {
                start_mm: [-0.4, 0.],
                segments: vec![
                    Segment::Arc {
                        center_mm: [0., 0.],
                        radius_mm: 0.4,
                        start_deg: 180.,
                        end_deg: 270.,
                    },
                    line([10., -0.4]),
                    line([10., 6.]),
                    line([5., 2.]),
                    line([2., 6.]),
                    line([-0.4, 6.]),
                    line([-0.4, 0.]),
                ],
            },
            corner: 0,
            cutting: vec![0, 1, 6],
            programming_point_mm: [-0.4, -0.4],
        };
        for (name, insert, rn, side) in [
            ("groove", groove.clone(), 0.2, TurnSide::Outer),
            ("bore groove", groove, 0.2, TurnSide::Inner),
            ("face groove", face, 0.2, TurnSide::Outer),
            ("thread", thread.clone(), 0.1, TurnSide::Outer),
            ("bore thread", thread, 0.1, TurnSide::Inner),
            ("drill 118", drill(118.), 0., TurnSide::Inner),
            ("drill 180", drill(180.), 0., TurnSide::Inner),
            ("notched form", notched, 0.4, TurnSide::Outer),
        ] {
            all.push((name.into(), tool(insert, rn, side, 0.)));
        }
        all.push(("solid bar".into(), test_solid_bar(20., 5.5)));
        let mut modelled = neutral();
        let block = testing::loft(14.5, [16., 40., -8., 8.], 60., [20., 30., -12., 4.]);
        modelled.body.as_mut().unwrap().model = Some(testing::model(block, 0.01, 5.));
        all.push(("neutral, holder from a model".into(), modelled));
        all
    }
    /// Where the pieces truly are: as the planner has them, with a drill
    /// turned about its axis and its chuck on both sides of it.
    fn truth(t: &TurningTool) -> (Vec<Vec<Vec3>>, Vec<Vec<Vec3>>) {
        let g = tool_geometry(t, ControlledPoint::Tip).unwrap();
        let drill = matches!(t.insert, Insert::Drill { .. });
        let place = |piece: &Vec<Vec3>| -> Vec<Vec3> {
            piece
                .iter()
                .map(|v| [v[1] - g.tip[1], v[2], v[0] - g.tip[0]])
                .collect()
        };
        let insert = g.insert_body.iter().map(|piece| {
            let piece = place(piece);
            if !drill {
                return piece;
            }
            let round = |p: &Vec3| {
                let [r, _, z] = *p;
                (0..720).map(move |k| {
                    let (sin, cos) = (f64::from(k) * 0.5).to_radians().sin_cos();
                    [r * cos, r * sin, z]
                })
            };
            piece.iter().flat_map(round).collect()
        });
        let mut holder: Vec<Vec<Vec3>> = g.holder_body.iter().map(place).collect();
        if drill {
            let other = |piece: &Vec<Vec3>| piece.iter().map(|p| [-p[0], p[1], p[2]]).collect();
            holder.extend(holder.iter().map(other).collect::<Vec<_>>());
        }
        (insert.collect(), holder)
    }
    fn directions() -> Vec<Vec3> {
        let round = (0..720).map(|k| {
            let (sin, cos) = (f64::from(k) * 0.5).to_radians().sin_cos();
            [cos, 0., sin]
        });
        let sphere = (0..3000).map(|k| {
            let z = 1. - (2. * f64::from(k) + 1.) / 3000.;
            let (sin, cos) = (f64::from(k) * 2.399963229728653).sin_cos();
            let r = (1. - z * z).sqrt();
            [r * cos, r * sin, z]
        });
        round.chain(sphere).collect()
    }
    fn reach(points: &[Vec3], n: Vec3) -> f64 {
        points
            .iter()
            .fold(f64::NEG_INFINITY, |m, p| m.max(dot(n, *p)))
    }
    /// How far toward the chuck `solids` reach at the height `x`, seen along Y.
    fn front(solids: &[Vec<Vec3>], x: f64) -> f64 {
        let mut least = f64::INFINITY;
        for solid in solids {
            let around = hull(solid.iter().map(|p| [p[0], p[2]]).collect());
            for (i, a) in around.iter().enumerate() {
                let b = around[(i + 1) % around.len()];
                if (a[0] - x) * (b[0] - x) <= 0. && a[0] != b[0] {
                    least = least.min(a[1] + (x - a[0]) / (b[0] - a[0]) * (b[1] - a[1]));
                }
            }
        }
        least
    }

    /// No point of any piece is outside its solid, whatever the insert, the
    /// hand and the side; and no solid stands off its piece by more than the
    /// arcs' chords may. Prints what the box round each piece had over it.
    #[test]
    fn a_turning_tool_s_solids_hold_all_of_it_and_little_more() {
        let directions = directions();
        println!("the most a solid of the insert stands out of it, and how far toward the");
        println!("chuck it reaches past it 1 mm above the tip (mm): as a box, and as it is");
        for (name, right) in kinds() {
            for hand in [Hand::Right, Hand::Left] {
                let t = TurningTool {
                    hand,
                    ..right.clone()
                };
                // A model is placed as mounted, whatever the hand.
                let shapes = turning_shapes(&t, ControlledPoint::Tip, RESOLUTION, &NEVER).unwrap();
                let (insert, holder) = truth(&t);
                assert_eq!(shapes.len(), insert.len() + holder.len(), "{name}");
                let mut most = [0_f64; 2];
                for (k, (piece, s)) in insert.iter().chain(&holder).zip(&shapes).enumerate() {
                    let boxed = Shape::around(piece);
                    for n in directions.iter().chain(&s.normals) {
                        let own = reach(piece, *n);
                        let held = s.project(*n)[1];
                        assert!(held >= own, "{name} {hand:?} piece {k} {n:?}: {held} {own}");
                        assert!(
                            held <= boxed.project(*n)[1] + 1e-7,
                            "{name} {hand:?} piece {k}"
                        );
                        if k < insert.len() {
                            most[0] = most[0].max(boxed.project(*n)[1] - own);
                            most[1] = most[1].max(held - own);
                        }
                        // A corner two planes make stands out farther than
                        // either; the sharpest here is 35 degrees.
                        let off = 2.5 * RESOLUTION;
                        assert!(
                            held - own < off,
                            "{name} {hand:?} piece {k} {n:?}: {held} {own}"
                        );
                    }
                }
                let inner = t.side == TurnSide::Inner && !matches!(t.insert, Insert::Drill { .. });
                let x = if inner { -1. } else { 1. };
                let solids: Vec<Vec<Vec3>> = shapes[..insert.len()]
                    .iter()
                    .map(|s| s.vertices.clone())
                    .collect();
                let boxes: Vec<Vec<Vec3>> =
                    insert.iter().map(|p| Shape::around(p).vertices).collect();
                let at = front(&insert, x);
                let (old, new) = (at - front(&boxes, x), at - front(&solids, x));
                let sides: Vec<[usize; 2]> = shapes
                    .iter()
                    .map(|s| [s.normals.len(), s.edges.len()])
                    .collect();
                println!(
                    "{name}, {hand:?}: {:.3} -> {:.3}; front {old:.3} -> {new:.3}; planes, edges {sides:?}",
                    most[0], most[1]
                );
            }
        }
    }

    /// A curved face grooving blade is still asked for as solids.
    #[test]
    fn a_curved_face_groover_has_no_solids_of_its_own() {
        let insert = Insert::FaceGroove {
            width_mm: 3.,
            depth_mm: 12.,
        };
        let mut t = tool(insert, 0.2, TurnSide::Outer, 0.);
        t.body
            .as_mut()
            .unwrap()
            .insert
            .as_mut()
            .unwrap()
            .curved_for_diameter_mm = Some([40., 60.]);
        let e = turning_shapes(&t, ControlledPoint::Tip, RESOLUTION, &NEVER)
            .err()
            .unwrap();
        assert!(e.contains("body_solids"), "{e}");
    }

    /// The neutral insert goes 6 along Z past the corner of a stop that is
    /// 2 up from its tip. Worked by hand: the edge toward the chuck is 17.5
    /// degrees off X and touches the nose, 0.8 round about (0.8, 0.8) from the
    /// tip, so with n = (-sin 17.5, -cos 17.5) it is where
    /// n (x - 0.8, z - 0.8) = 0.8: at x 2 that is z -0.41718.
    #[test]
    fn a_lathe_lets_a_tool_pass_what_only_its_box_meets() {
        let edge = {
            let (sin, cos) = 17.5_f64.to_radians().sin_cos();
            0.8 - (0.8 + sin * (2. - 0.8)) / cos
        };
        assert!((edge + 0.41718).abs() < 1e-5, "{edge}");
        let cos = 17.5_f64.to_radians().cos();
        let t = neutral();
        let c = RotaryJoint {
            word: "C".into(),
            side: Side::Work,
            axis: [0., 0., 1.],
            point_mm: [0.; 3],
            travel_rad: None,
            wraps: true,
            max_rate_rad_s: 10.,
            max_acceleration_rad_s2: None,
        };
        let stock = TurnStock::new(TurnStockSpec {
            version: 1,
            units: "mm".into(),
            z_min_mm: -60.,
            z_max_mm: 2.,
            outer_radius_mm: 20.,
            bore_radius_mm: 0.,
            cell_mm: 0.5,
            max_cells: 10_000,
            sections: vec![],
        })
        .unwrap();
        // The stop's corner stands `off` from the edge with the tip at Z14.
        let pass = |off: f64| {
            let body = |id: &str, component: &str, min_mm: Vec3, max_mm: Vec3| Body {
                id: id.into(),
                component: component.into(),
                mount: Mount::Fixed,
                solids: vec![Solid::Box { min_mm, max_mm }],
                indexed_solids: Default::default(),
            };
            let top = 14. + edge - off / cos;
            let model = Model {
                version: 1,
                units: "mm".into(),
                id: "synthetic-lathe".into(),
                revision: "1".into(),
                process: Process::Turning,
                axes: std::array::from_fn(|k| Axis {
                    drive: if k == 1 { Drive::Fixed } else { Drive::Head },
                    min_mm: if k == 1 { 0. } else { -500. },
                    max_mm: if k == 1 { 0. } else { 500. },
                }),
                work_offset: 1,
                work_to_machine: WorkFrame::identity(),
                work_error_min_mm: [0.; 3],
                work_error_max_mm: [0.; 3],
                initial_axes_mm: [40., 0., 20.],
                initial_tool: Some("tool".into()),
                rapid_mode: RapidMode::Linear,
                controller_reference: "synthetic controller".into(),
                tools: vec![ToolCalibration {
                    tool: "tool".into(),
                    length_register: 1,
                    body_solids: vec![],
                    gauge_offset_min_mm: [0.; 3],
                    gauge_offset_max_mm: [0.; 3],
                }],
                bodies: vec![
                    body("chuck", "chuck", [-30., -30., -90.], [30., 30., -61.]),
                    body("stop", "tailstock", [30., -2., 4.], [42., 2., top]),
                ],
                absent_components: [
                    "turret",
                    "other_tools",
                    "quill",
                    "steady_rest",
                    "bed",
                    "enclosure",
                ]
                .map(|c| (c.to_string(), "synthetic lathe without one".to_string()))
                .into(),
                allowed_contacts: vec![],
                tool_change_routes: Default::default(),
                program_end_route_mm: vec![],
                options: Options {
                    tolerance_mm: 1e-5,
                    spatial_resolution_mm: RESOLUTION,
                    max_axis_tests: 1_000_000,
                    max_findings: 16,
                    stock_contact: Default::default(),
                },
                kinematics: Some(crate::kinematics::Kinematics {
                    joints: vec![c.clone()],
                    tool_axis: [1., 0., 0.],
                    gauge_mm: [0.; 3],
                    part_to_machine: WorkFrame::identity(),
                    prefer: None,
                }),
                initial_rotary_rad: None,
            };
            let turning = LatheTool::Turning {
                tool: &t,
                controlled_point: ControlledPoint::Tip,
            };
            let mut lathe = Lathe::new(&model, None, &c, false, &[(1, turning)], &NEVER).unwrap();
            let path = LathePath::Line {
                ends: [[40., 0., 20.], [40., 0., 14.]],
                independent: false,
            };
            let stock = LatheStock::Turned(&stock);
            lathe.check("tool", &path, WorkSpindle::Any, stock, true, 1, &NEVER)
        };
        pass(0.15).unwrap();
        let e = pass(-0.02).unwrap_err();
        assert!(e.contains("tool tool") && e.contains("stop"), "{e}");
        // The box round the insert is over that stop, 2 deep.
        let shapes = turning_shapes(&t, ControlledPoint::Tip, RESOLUTION, &NEVER).unwrap();
        let mut work = Budget {
            remaining: 100_000,
            cancel: &NEVER,
        };
        let stop = Shape::aabb([-10., -2., -20.], [2., 2., edge - 0.15 / cos]);
        let boxed = Pair::new(&Shape::around(&shapes[0].vertices), &stop, &mut work).unwrap();
        let hit = boxed
            .linear([0.; 3], [0.; 3], [[0.; 3]; 2], 1e-5, &mut work)
            .unwrap();
        assert!(
            hit.status == Status::Violation && hit.margin_mm > 1.9,
            "{hit:?}"
        );
    }
}
