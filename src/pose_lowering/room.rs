//! Whether a machine's rotary joints have the travel to follow a tool axis,
//! for a planner that can turn them back where the tool is out of the way.
//!
//! The lowering takes a path as it is: between two visits to the pole its
//! joints go one way, and a path that takes one past its travel is refused.
//! Here the same joints are carried along the path as it is planned.
use super::*;

/// Numeric safety for a joint at its end, inside the lowering's own.
const AT_END: f64 = -TRAVEL_RAD / 2.;
/// How far (rad) a planner keeps the joint that winds from its ends, in the
/// order to try: a control that turns the tool along a great circle may pass
/// the ends of a block by a little (`Lowering::run`), but a joint of one turn
/// has none to give, and may stand at an end.
const KEEP_OFF: [f64; 2] = [0.01, AT_END];
/// Where a cut is parted it ends this far from the joint's end, and goes on
/// half as far: far over the rounding of a joint carried on from there, and a
/// millionth of a millimetre on a part.
const PARTED: f64 = 2e-7;

/// One solution of the joints, followed since the pole or the start.
#[derive(Clone, Copy, Debug)]
struct Way {
    branch: i8,
    at: [f64; 2],
    low: [f64; 2],
    high: [f64; 2],
}
/// Where the joints may stand after the path so far.
#[derive(Clone, Debug)]
pub(crate) struct Stand {
    axis: Vec3,
    /// The path came from the pole: which whole turn the outer joint is on
    /// is still open.
    open: bool,
    /// It may be on any of the ways, so all of them have to stay inside.
    every: bool,
    /// The solutions that are inside the travel; at the pole any will do.
    ways: Option<Vec<Way>>,
}
/// The axis, in part coordinates, of the one joint that tilts a machine's tool:
/// the tool gets from one direction to another round it alone. None where two
/// do, or none.
pub(crate) fn only_tilt(machine: &PreparedKinematics) -> Option<Vec3> {
    match Wrist::of(machine) {
        Wrist::One { axis, .. } => Some(axis),
        _ => None,
    }
}
/// How far `to` is turned from `from` about `axis`, the shorter way.
pub(crate) fn turned_about(axis: Vec3, from: Vec3, to: Vec3) -> f64 {
    let square = |v: Vec3| sub(v, axis.map(|x| x * dot(v, axis)));
    let (a, b) = (square(from), square(to));
    metallic::atan2(dot(axis, cross(a, b)), dot(a, b))
}
/// How to come to a cut, and how much of it can be cut from there.
pub(crate) struct Route {
    /// The axes to turn through on the way, the last of them the cut's first,
    /// where the shortest way leaves a joint without the travel.
    pub by: Option<Vec<Vec3>>,
    /// The poses of the cut the joints can follow, one at least.
    pub follows: usize,
    /// The joints after them.
    pub stand: Stand,
}
pub(crate) struct TurningRoom {
    follow: Follower,
}
impl TurningRoom {
    /// None on a machine whose joints never run out.
    pub(crate) fn new(machine: &PreparedKinematics) -> Option<Self> {
        let follow = Follower::new(machine);
        let ends = |k: usize| machine.declared().joints[k].travel_rad.is_some();
        match follow.wrist {
            Wrist::Still => false,
            Wrist::One { joint, .. } => ends(joint),
            Wrist::Two { outer, inner, .. } => ends(outer) || ends(inner),
        }
        .then_some(Self { follow })
    }
    /// The machine as if the joint that winds had no end: what the tool axis
    /// asks of the joints from one place to the next, without a jump.
    pub(crate) fn endless(machine: &PreparedKinematics) -> Result<PreparedKinematics, String> {
        let mut declared = machine.declared().clone();
        if let Wrist::One { joint: k, .. } | Wrist::Two { outer: k, .. } = Wrist::of(machine) {
            declared.joints[k].travel_rad = None;
            declared.joints[k].wraps = true;
        }
        declared.prepare()
    }
    /// The joints at the start of an operation, which stand at `rotary`. The
    /// outer one of two may be whole turns on from there, as the operation
    /// before left it.
    pub(crate) fn stand(&self, axis: Vec3, rotary: [f64; 2]) -> Result<Stand, String> {
        let mut stand = Stand {
            axis,
            open: false,
            every: false,
            ways: None,
        };
        if self.follow.wrist.at_pole(axis) {
            return Ok(stand);
        }
        let mut starts = vec![rotary];
        if let Wrist::Two { outer, .. } = &self.follow.wrist
            && let Some([low, high]) = self.follow.machine.declared().joints[*outer].travel_rad
        {
            let first = ((low - TRAVEL_RAD - rotary[*outer]) / TAU).ceil() as i32;
            let last = ((high + TRAVEL_RAD - rotary[*outer]) / TAU).floor() as i32;
            starts = (first..=last)
                .map(|n| {
                    let mut at = rotary;
                    at[*outer] += TAU * f64::from(n);
                    at
                })
                .collect();
        }
        // At the edge of reach the two solutions are one: either is taken.
        let branch = match self.follow.branch(axis, rotary)?.0 {
            0 => 1,
            branch => branch,
        };
        stand.every = true;
        stand.ways = Some(
            starts
                .into_iter()
                .map(|at| Way {
                    branch,
                    at,
                    low: at,
                    high: at,
                })
                .collect(),
        );
        Ok(stand)
    }
    /// Whether the one joint there is stands at `rotary` again, on the same
    /// turn: the next operation starts from there.
    fn returned(&self, stand: &Stand, rotary: [f64; 2]) -> bool {
        let Wrist::One { joint, .. } = self.follow.wrist else {
            return true;
        };
        let at = |way: &Way| (way.at[joint] - rotary[joint]).abs() < START_RAD;
        stand.ways.as_ref().is_none_or(|ways| ways.iter().all(at))
    }
    /// The joints with the tool turned on to `axis` the shortest way; none
    /// where no solution stays inside the travel, `keep` off its ends.
    fn turn(&self, from: &Stand, axis: Vec3, keep: f64) -> Result<Option<Stand>, String> {
        // Opposite axes have no shortest way.
        let Ok(AxisLaw::Turn {
            start,
            about,
            angle_rad,
        }) = crate::kinematics::turn_between(from.axis, axis)
        else {
            return Ok(None);
        };
        if angle_rad == 0. {
            return Ok(Some(from.clone()));
        }
        let swing = Swing {
            start,
            about,
            angle: angle_rad,
        };
        if self.follow.reachable(&swing).is_err() {
            return Ok(None);
        }
        let mut stand = from.clone();
        for stretch in self.follow.stretches(&swing) {
            if stretch.held {
                stand.ways = None;
                continue;
            }
            if stretch.pole[0] {
                stand.ways = None;
            }
            let ways = stand.ways.take().unwrap_or_else(|| {
                (stand.open, stand.every) = (true, false);
                [1, -1]
                    .into_iter()
                    .filter_map(|branch| {
                        let at = self.follow.leave(&swing, stretch.s, branch).ok()?;
                        Some(Way {
                            branch,
                            at,
                            low: at,
                            high: at,
                        })
                    })
                    .collect()
            });
            let before = ways.len();
            let ways: Vec<Way> = ways
                .into_iter()
                .filter_map(|way| self.along(&swing, &stretch, way))
                .filter(|[way, on]| self.holds(way, on, stand.open, keep))
                .map(|[way, _]| way)
                .collect();
            if ways.is_empty() || stand.every && ways.len() < before {
                return Ok(None);
            }
            stand.ways = (!stretch.pole[1]).then_some(ways);
        }
        stand.axis = axis;
        Ok(Some(stand))
    }
    /// A way carried on over a stretch, with the places where the tilt turns,
    /// and how far the joints come on that stretch alone.
    fn along(&self, swing: &Swing, stretch: &Stretch, mut way: Way) -> Option<[Way; 2]> {
        let mut on = Way {
            low: [f64::INFINITY; 2],
            high: [f64::NEG_INFINITY; 2],
            ..way
        };
        let [first, last] = stretch.s;
        let mut from = first;
        let turns = match &self.follow.wrist {
            Wrist::Two { pole, .. } => swing.extremes(*pole),
            _ => vec![],
        };
        for s in turns {
            if first < s && s < last {
                let at = self
                    .follow
                    .lift(swing, [from, s], way.at, way.branch, 0)
                    .ok()?;
                (way, on, from) = (way.reached(at), on.reached(at), s);
            }
        }
        let rest = Stretch {
            s: [from, last],
            ..*stretch
        };
        let at = self.follow.arrive(swing, &rest, way.at, way.branch).ok()?;
        Some([way.reached(at), on.reached(at)])
    }
    /// Whether it is inside the travel, on some whole turn while that is open,
    /// and what it came to last (`on`) `keep` off the ends.
    fn holds(&self, way: &Way, on: &Way, open: bool, keep: f64) -> bool {
        let joints = &self.follow.machine.declared().joints;
        let winds = match self.follow.wrist {
            Wrist::One { joint, .. } => Some(joint),
            Wrist::Two { outer, .. } => Some(outer),
            Wrist::Still => None,
        };
        joints.iter().enumerate().all(|(k, joint)| {
            let Some([low, high]) = joint.travel_rad else {
                return true;
            };
            // Where it goes on from a turn already taken it may start at an end.
            let keep = if open && winds == Some(k) {
                keep
            } else {
                AT_END
            };
            let fits = |turn: f64| {
                way.low[k] + turn >= low + AT_END
                    && way.high[k] + turn <= high - AT_END
                    && on.low[k] + turn >= low + keep
                    && on.high[k] + turn <= high - keep
            };
            if open {
                let first = ((low + AT_END - way.low[k]) / TAU).ceil() as i32;
                let last = ((high - AT_END - way.high[k]) / TAU).floor() as i32;
                (first..=last).any(|n| fits(TAU * f64::from(n)))
            } else {
                fits(0.)
            }
        })
    }
    /// Ways to turn the tool from one axis to another that wind the joints
    /// back, for a tool out of everything's way: over the pole, where the
    /// outer joint may turn to any angle; round the one joint there is, the
    /// other way or whole turns on.
    fn detours(&self, from: Vec3, to: Vec3) -> Vec<Detour> {
        match &self.follow.wrist {
            Wrist::Still => vec![],
            Wrist::Two { pole, .. } => {
                let mut poles = vec![*pole, pole.map(|v| -v)];
                poles.sort_by(|a, b| angle_between(*a, from).total_cmp(&angle_between(*b, from)));
                poles.into_iter().map(Detour::Over).collect()
            }
            Wrist::One { joint, axis, .. } => {
                let travel = self.follow.machine.declared().joints[*joint].travel_rad;
                let most = travel.map_or(0, |[low, high]| ((high - low) / TAU).ceil() as i32);
                let turn = turned_about(*axis, from, to);
                (1..=most)
                    .flat_map(|n| [f64::from(n), -f64::from(n)])
                    .map(|n| Detour::Round {
                        about: *axis,
                        angle_rad: turn + n * TAU,
                    })
                    .collect()
            }
        }
    }
}
impl TurningRoom {
    /// How to turn from an axis, where the joints stand so, to a cut's first,
    /// so that they have the travel for the cut: the shortest way where they
    /// do, else the first that does, else the one that follows the cut
    /// farthest. None where no way comes to it at all.
    ///
    /// `swing`: the axes to pass through from one to another, the last the
    /// other's own, where the tool can be turned so. `home`: it is the way back
    /// to the joints' start, given there.
    pub(crate) fn route(
        &self,
        from: Vec3,
        stand: &Stand,
        cut: &[Vec3],
        home: Option<[f64; 2]>,
        swing: impl Fn(Vec3, Vec3) -> Option<Vec<Vec3>>,
    ) -> Result<Option<Route>, String> {
        self.route_off(KEEP_OFF, from, stand, cut, home, swing)
    }
    /// The same, so far off the ends of the travel.
    fn route_off(
        &self,
        off: [f64; 2],
        from: Vec3,
        stand: &Stand,
        cut: &[Vec3],
        home: Option<[f64; 2]>,
        swing: impl Fn(Vec3, Vec3) -> Option<Vec<Vec3>>,
    ) -> Result<Option<Route>, String> {
        let to = cut[0];
        let ways: Vec<(bool, Vec<Vec3>)> = std::iter::once((false, swing(from, to)))
            .chain(self.detours(from, to).into_iter().map(|way| {
                let axes = match way {
                    Detour::Over(by) => swing(from, by)
                        .zip(swing(by, to))
                        .map(|(up, down)| [up, down].concat()),
                    Detour::Round { about, angle_rad } => {
                        let n = (angle_rad.abs() / STEP).ceil().max(1.);
                        let on = |k: usize| rotate(about, angle_rad * k as f64 / n, from);
                        Some((1..n as usize).map(on).chain([to]).collect())
                    }
                };
                (true, axes)
            }))
            .filter_map(|(round, axes)| Some((round, axes?)))
            .collect();
        let mut best: Option<(f64, Route)> = None;
        for (keep, (round, axes)) in off
            .iter()
            .flat_map(|keep| ways.iter().map(move |way| (*keep, way)))
        {
            // On the way the joint may stay at the end it stands at.
            let loose = if keep < KEEP_OFF[0] { AT_END } else { keep };
            // No axis at all where there is nothing to turn.
            let way = &axes[..axes.len().saturating_sub(1)];
            let (turned, mut there) = self.follow(stand, way, loose)?;
            if turned < way.len() {
                continue;
            }
            if let Some(last) = axes.last() {
                match self.turn(&there, *last, keep)? {
                    Some(at) => there = at,
                    None => continue,
                }
            }
            let (follows, stand) = self.follow(&there, cut, keep)?;
            if home.is_some_and(|start| !self.returned(&stand, start)) {
                continue;
            }
            // Of two that come to the same pose, the one that goes on farther.
            let far = follows as f64
                + match cut.get(follows) {
                    Some(next) if follows > 0 => self.part_way(&stand, *next, keep)?,
                    _ => 0.,
                };
            if follows > 0 && best.as_ref().is_none_or(|b| far > b.0 + 1e-3) {
                let by = round.then(|| axes.clone());
                best = Some((far, Route { by, follows, stand }));
            }
            if follows == cut.len() {
                break;
            }
        }
        Ok(best.map(|b| b.1))
    }
    /// The share of the way on to an axis that the joints can follow.
    fn part_way(&self, stand: &Stand, to: Vec3, keep: f64) -> Result<f64, String> {
        let Ok(AxisLaw::Turn {
            start,
            about,
            angle_rad,
        }) = crate::kinematics::turn_between(stand.axis, to)
        else {
            return Ok(0.);
        };
        let mut share = [0., 1.];
        for _ in 0..10 {
            let s = (share[0] + share[1]) / 2.;
            let past = self
                .turn(stand, rotate(about, s * angle_rad, start), keep)?
                .is_none();
            share[usize::from(past)] = s;
        }
        Ok(share[0])
    }
    /// How many of these axes the joints can follow, and where they are then.
    fn follow(&self, stand: &Stand, axes: &[Vec3], keep: f64) -> Result<(usize, Stand), String> {
        let mut at = stand.clone();
        for (k, axis) in axes.iter().enumerate() {
            match self.turn(&at, *axis, keep)? {
                Some(next) => at = next,
                None => return Ok((k, at)),
            }
        }
        Ok((axes.len(), at))
    }
    /// Where a cut between two poses, `axis` at a share of the way, is parted
    /// when the joints run out on it: the shares at which it ends and at which
    /// it goes on, the joints turned back. The same place, but for a joint of
    /// one turn, which is a hair inside its ends at each. None where it does
    /// not go on.
    pub(crate) fn parting(
        &self,
        stand: &Stand,
        axis: impl Fn(f64) -> Result<Option<Vec3>, String>,
        swing: impl Fn(Vec3, Vec3) -> Option<Vec<Vec3>>,
    ) -> Result<Option<[f64; 2]>, String> {
        const HALVINGS: usize = 50;
        // Going on this share of the way will do: the joints may run out again
        // before the next pose, and the rest is parted there in its turn.
        const ON: f64 = 1e-3;
        let mut share = [0., 1.];
        let mut at = stand.clone();
        for _ in 0..HALVINGS {
            let s = (share[0] + share[1]) / 2.;
            let Some(to) = axis(s)? else { return Ok(None) };
            match self.turn(stand, to, PARTED)? {
                Some(there) => (share[0], at) = (s, there),
                None => share[1] = s,
            }
        }
        let end = share[0];
        let goes_on = |s: f64| -> Result<bool, String> {
            let (Some(to), Some(on)) = (axis(s)?, axis((s + ON).min(1.))?) else {
                return Ok(false);
            };
            let off = [KEEP_OFF[0], PARTED / 2.];
            let way = self.route_off(off, at.axis, &at, &[to, on], None, &swing)?;
            Ok(way.is_some_and(|way| way.follows == 2))
        };
        if goes_on(end)? {
            return Ok(Some([end; 2]));
        }
        let mut share = [end, 1.];
        for _ in 0..HALVINGS {
            let s = (share[0] + share[1]) / 2.;
            share[usize::from(goes_on(s)?)] = s;
        }
        // What is left between them: 0.01 mm at 100 mm from where the axis
        // turns about, and under a cutter of 3 mm radius a ridge of its square
        // over eight radii, 4e-6 mm.
        const LEFT: f64 = 1e-4;
        let (Some(from), Some(to)) = (axis(end)?, axis(share[1])?) else {
            return Ok(None);
        };
        let left = angle_between(from, to);
        Ok((left <= LEFT).then_some([end, share[1]]))
    }
}
/// The axis turns by at most this between two poses of a way round (radians).
const STEP: f64 = 0.5;
impl Way {
    fn reached(self, at: [f64; 2]) -> Self {
        Self {
            at,
            low: std::array::from_fn(|k| self.low[k].min(at[k])),
            high: std::array::from_fn(|k| self.high[k].max(at[k])),
            ..self
        }
    }
}
enum Detour {
    /// By way of this axis.
    Over(Vec3),
    /// Turned about this direction, by this much.
    Round { about: Vec3, angle_rad: f64 },
}
