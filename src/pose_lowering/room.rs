//! Whether a machine's rotary joints have the travel to follow a tool axis,
//! for a planner that can turn them back where the tool is out of the way.
//!
//! The lowering takes a path as it is: between two visits to the pole its
//! joints go one way, and a path that takes one past its travel is refused.
//! Here the same joints are carried along the path as it is planned.
use super::*;

/// How far (rad) a planner keeps the joint that winds from its ends, in the
/// order to try: a control that turns the tool along a great circle may pass
/// the ends of a block by a little (`Lowering::run`), but a joint of one turn
/// has none to give. The last is inside the lowering's own limit.
pub(crate) const KEEP_OFF: [f64; 2] = [0.01, -TRAVEL_RAD / 2.];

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
    pub(crate) fn returned(&self, stand: &Stand, rotary: [f64; 2]) -> bool {
        let Wrist::One { joint, .. } = self.follow.wrist else {
            return true;
        };
        let at = |way: &Way| (way.at[joint] - rotary[joint]).abs() < START_RAD;
        stand.ways.as_ref().is_none_or(|ways| ways.iter().all(at))
    }
    /// The joints with the tool turned on to `axis` the shortest way; none
    /// where no solution stays inside the travel, `keep` off its ends.
    pub(crate) fn turn(
        &self,
        from: &Stand,
        axis: Vec3,
        keep: f64,
    ) -> Result<Option<Stand>, String> {
        let AxisLaw::Turn {
            start,
            about,
            angle_rad,
        } = crate::kinematics::turn_between(from.axis, axis)?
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
                .filter(|way| self.holds(way, stand.open, keep))
                .collect();
            if ways.is_empty() || stand.every && ways.len() < before {
                return Ok(None);
            }
            stand.ways = (!stretch.pole[1]).then_some(ways);
        }
        stand.axis = axis;
        Ok(Some(stand))
    }
    /// A way carried on over a stretch, with the places where the tilt turns.
    fn along(&self, swing: &Swing, stretch: &Stretch, mut way: Way) -> Option<Way> {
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
                (way, from) = (way.reached(at), s);
            }
        }
        let rest = Stretch {
            s: [from, last],
            ..*stretch
        };
        let at = self.follow.arrive(swing, &rest, way.at, way.branch).ok()?;
        Some(way.reached(at))
    }
    /// Whether it is inside the travel, on some whole turn while that is open.
    fn holds(&self, way: &Way, open: bool, keep: f64) -> bool {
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
                KEEP_OFF[1]
            };
            let (least, most) = (low + keep - way.low[k], high - keep - way.high[k]);
            if open {
                (least / TAU).ceil() * TAU <= most
            } else {
                least <= 0. && most >= 0.
            }
        })
    }
    /// Ways to turn the tool from one axis to another that wind the joints
    /// back, for a tool out of everything's way: over the pole, where the
    /// outer joint may turn to any angle; round the one joint there is, the
    /// other way or whole turns on.
    pub(crate) fn detours(&self, from: Vec3, to: Vec3) -> Vec<Detour> {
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
                let square = |v: Vec3| sub(v, axis.map(|x| x * dot(v, *axis)));
                let (a, b) = (square(from), square(to));
                let turn = metallic::atan2(dot(*axis, cross(a, b)), dot(a, b));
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
pub(crate) enum Detour {
    /// By way of this axis.
    Over(Vec3),
    /// Turned about this direction, by this much.
    Round { about: Vec3, angle_rad: f64 },
}
