//! What passes emptied whose tool turns with the part about one line (#739):
//! wrapped work, and a lathe's live tools with C and X moving together.
//!
//! # The coordinates
//!
//! Such a tool keeps its direction in the axes of the machine's slides, which
//! turn with it about the line. A place of it is a *station*: where its axis
//! stands across itself in those axes (two lengths), the angle they are turned
//! by, and the height of its tip along itself.
//!
//! - A tool square to the line stands at `x` along the line and `side` beside
//!   the radius it is parallel to; its tip is `r` from the line, measured
//!   along that radius.
//! - A tool along the line stands at `rho` from it, at an angle. (With C and X
//!   moving and no Y, the slide it is on runs through the line.) Its tip's
//!   height is along the line.
//!
//! A straight move of the joints, all in proportion, is a straight line in
//! those coordinates, whatever curve the tip makes in the part.
//!
//! # The claim, and its proof
//!
//! A pass whose tip was at the height `z` at a station, with nothing standing
//! over its flutes, left everything within the cutter's radius `r` of the
//! tool's axis empty from `H = z + c` outward, `c` being where its full radius
//! begins. A section of radius `R <= r` whose bottom is at `B >= H` at the
//! *same* station lies in it: both are round the same line. So a section is
//! clear if at each point of its way there is a pass through that station with
//! `H <= B`. This is certificate 5 of `engagement::cover` with one coordinate
//! more, and is decided as it is there: on a common stretch of two straight
//! ways `B - H` is linear, and the stretches must cover the way from end to
//! end, to the last digits of the coordinates.
//!
//! Angles are compared as arc lengths at the stock's farthest place from the
//! line, so that no place in the stock is off by more than the digits allow,
//! and passes a whole turn apart are at one place.
//!
//! # Moves told by a straight tip
//!
//! A run without a machine tells a straight move of the joints in pieces with
//! a straight tip line each and the tool turning evenly (law P2,
//! `rotary::Writer`), within a stated tolerance of it. The way compared is the
//! joints' own, as one arc is compared with another and not its chords: a
//! pass and a section on it share that error. What it does to the height
//! matters, for two moves cut in different pieces dip differently. With the
//! turn `d` of a piece from `(r0, u0)` to `(r1, u1)` (height and side), the
//! straight tip is off the joints' place by at most
//!
//! ```text
//! down    r d^2 / 8                       (the chord's dip; inward only)
//! up/down d |u1 - u0| / 4 + |u| d^3 / 62
//! aside   |u| d^2 / 8 + d |r1 - r0| / 4 + r d^3 / 62
//! ```
//!
//! since on `s` in `[0, 1]`: `s (1 - s) <= 1/4`, and
//! `|s sin((1 - s) d) - (1 - s) sin(s d)| <= d^3 max s (1 - s) |2 s - 1| / 6 =
//! d^3 / (36 sqrt 3)`. A move that is aside by more than the run's stated
//! tolerance is not told here. `H` is taken higher by `up`, `B` lower by
//! `down` and `up`; but not where two such pieces have the same two ends: there
//! the way from one tip to the other is linear and at both ends along the
//! tool, and in between it is no longer than at the longer end, so a tip that
//! is `h` lower at the ends is never more than `h` lower.
use super::DexelStock;
use crate::{
    kinematics::PoseMove,
    motion::Vec3,
    rotary::RoundAxis,
    stock::{CancelSignal, cancelled},
};
use std::{f64::consts::TAU, sync::Arc};

/// Numeric safety: a tool this near to square to the line, or along it
/// (sine), is.
pub(super) const SQUARE: f64 = 1e-14;
/// As many passes are kept as of any setup.
const MOST: usize = crate::stock::MAX_COMMITTED_COLUMNS;

/// The last digits of coordinates up to `scale` (`engagement::cover`).
pub(super) fn last_digits(scale: f64) -> f64 {
    64. * f64::EPSILON * (1. + scale)
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}
fn norm(a: Vec3) -> f64 {
    dot(a, a).sqrt()
}

/// A move as its stations tell it.
#[derive(Clone, Debug)]
pub(super) struct Way {
    /// Its two ends: across the tool twice, and the angle as an arc length.
    ends: [Vec3; 2],
    /// The tip's height along the tool there.
    tip: [f64; 2],
    /// How far the true tip may be over and under that between the ends.
    up: f64,
    down: f64,
    /// Every joint moves in proportion (law P4), or the tip runs straight (P2).
    joints: bool,
}
impl Way {
    fn length(&self) -> f64 {
        norm(sub(self.ends[1], self.ends[0]))
    }
}

/// What one pass emptied.
#[derive(Clone, Debug)]
pub(crate) struct RoundPass {
    way: Way,
    /// Empty from here up at its two ends (but for `way.up`).
    from: [f64; 2],
    radius: f64,
}

#[derive(Debug)]
struct Node {
    low: Vec3,
    high: Vec3,
    lowest: f64,
    size: usize,
    kind: Kind,
}
#[derive(Debug)]
enum Kind {
    Leaf(RoundPass),
    Branch([Arc<Node>; 2]),
}

/// The passes made about one line, as a persistent forest (`stock::passes`).
#[derive(Clone, Debug)]
pub(super) struct Round {
    axis: RoundAxis,
    /// How far aside of the joints' way a move told by its tip may be.
    aside_mm: f64,
    /// The stock's farthest place from the line.
    reach: f64,
    roots: Vec<Arc<Node>>,
    count: usize,
    /// The longest any pass turned (as an arc length).
    longest: f64,
}

impl Round {
    fn new(axis: RoundAxis, aside_mm: f64, stock: &DexelStock) -> Self {
        let ends = [stock.spec().min_mm, stock.spec().max_mm];
        let reach = (0..8usize)
            .map(|c| axis.locate(std::array::from_fn(|k| ends[(c >> k) & 1][k]))[2])
            .fold(1., f64::max);
        Self {
            axis,
            aside_mm,
            reach,
            roots: vec![],
            count: 0,
            longest: 0.,
        }
    }

    /// The stations of a move; None when it is no straight way in them.
    pub(super) fn way(&self, pose: &PoseMove) -> Option<Way> {
        let along = self.axis.direction();
        let about = pose.turns_round(self.axis.point(), along)?;
        let (from, to) = (pose.pose(0.).ok()?, pose.pose(1.).ok()?);
        let place = |p: Vec3| sub(p, self.axis.point());
        let (p, q) = (place(from.tip), place(to.tip));
        let lean = dot(from.axis, along);
        let last = last_digits(self.reach);
        if lean.abs() <= SQUARE {
            let start = self.axis.angle(from.axis);
            let turns = [start, start + about.turn];
            if norm(sub(self.axis.outward(turns[1]), to.axis)) * self.reach > last {
                return None;
            }
            let [a, b] = [(p, turns[0]), (q, turns[1])].map(|(p, t)| {
                [
                    dot(p, along),
                    dot(p, self.axis.round(t)),
                    dot(p, self.axis.outward(t)),
                ]
            });
            let (mut up, mut down) = (0., 0.);
            if !about.joints {
                let d = about.turn.abs();
                let (r, u) = (a[2].abs().max(b[2].abs()), a[1].abs().max(b[1].abs()));
                let cube = d * d * d / 62.;
                let aside = u * d * d / 8. + d * (b[2] - a[2]).abs() / 4. + r * cube;
                if aside > self.aside_mm {
                    return None;
                }
                up = d * (b[1] - a[1]).abs() / 4. + u * cube;
                down = r * d * d / 8. + up;
            }
            return Some(Way {
                ends: [
                    [a[0], a[1], turns[0] * self.reach],
                    [b[0], b[1], turns[1] * self.reach],
                ],
                tip: [a[2], b[2]],
                up,
                down,
                joints: about.joints,
            });
        }
        // Along the line.
        if norm(sub(from.axis, along.map(|v| lean * v))) > SQUARE || !about.joints {
            return None;
        }
        let across = |p: Vec3| {
            let [x, y] = [self.axis.outward(0.), self.axis.round(0.)].map(|e| dot(p, e));
            (metallic::hypot(x, y), metallic::atan2(y, x))
        };
        let ((rho, angle), (end, end_angle)) = (across(p), across(q));
        let start = match (rho > last, end > last) {
            (true, _) => angle,
            (false, true) => end_angle - about.turn,
            (false, false) => return None,
        };
        // The slide runs through the line and stays on one side of it.
        let turns = [start, start + about.turn];
        let off = |p: Vec3, rho: f64, t: f64| {
            let to: Vec3 = self.axis.outward(t).map(|v| rho * v);
            norm(sub(sub(p, along.map(|v| dot(p, along) * v)), to))
        };
        if off(p, rho, turns[0]).max(off(q, end, turns[1])) > last {
            return None;
        }
        Some(Way {
            ends: [
                [rho, 0., turns[0] * self.reach],
                [end, 0., turns[1] * self.reach],
            ],
            tip: [dot(p, from.axis), dot(q, from.axis)],
            up: 0.,
            down: 0.,
            joints: true,
        })
    }

    /// What a cutter whose full `radius` begins `full_from` over its tip
    /// emptied along `way`; None for a move straight along the tool.
    pub(super) fn pass(&self, way: Way, radius: f64, full_from: f64) -> Option<RoundPass> {
        (way.length() > last_digits(self.reach)).then(|| RoundPass {
            from: way.tip.map(|z| z + full_from),
            way,
            radius,
        })
    }

    pub(super) fn append(&mut self, mut pass: RoundPass) {
        if self.count == MOST {
            // One proof less later on, never a wrong one.
            return;
        }
        // Brought into the first turn.
        let whole = TAU * self.reach;
        let ends = &mut pass.way.ends;
        let turns = (ends[0][2].min(ends[1][2]) / whole).floor();
        for e in ends.iter_mut() {
            e[2] -= turns * whole;
        }
        let ends = *ends;
        self.longest = self.longest.max((ends[1][2] - ends[0][2]).abs());
        let mut node = Arc::new(Node {
            low: std::array::from_fn(|k| ends[0][k].min(ends[1][k])),
            high: std::array::from_fn(|k| ends[0][k].max(ends[1][k])),
            lowest: pass.from[0].min(pass.from[1]),
            size: 1,
            kind: Kind::Leaf(pass),
        });
        while self.roots.last().is_some_and(|r| r.size == node.size) {
            let Some(left) = self.roots.pop() else { break };
            node = Arc::new(Node {
                low: std::array::from_fn(|k| left.low[k].min(node.low[k])),
                high: std::array::from_fn(|k| left.high[k].max(node.high[k])),
                lowest: left.lowest.min(node.lowest),
                size: 2 * node.size,
                kind: Kind::Branch([left, node]),
            });
        }
        self.roots.push(node);
        self.count += 1;
    }

    /// Whether the passes prove a section clear along `way`: everything
    /// within `radius` of the tool's axis from `height` over the tip up. Out
    /// of `work`, or not proven: `false`.
    pub(super) fn holds(
        &self,
        way: &Way,
        radius: f64,
        height: f64,
        work: &mut u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let bottom = way.tip.map(|z| z + height);
        let scale = way
            .ends
            .iter()
            .flatten()
            .chain(&bottom)
            .fold(self.reach, |a, v| a.max(v.abs()));
        let last = last_digits(scale);
        let whole = TAU * self.reach;
        let highest = bottom[0].max(bottom[1]) + last;
        let mut proven: Vec<[f64; 2]> = vec![];
        // Passes begin in the first turn: this way's turns that may meet one.
        let (lo, hi) = (
            way.ends[0][2].min(way.ends[1][2]),
            way.ends[0][2].max(way.ends[1][2]),
        );
        let (first, final_turn) = (
            ((lo - last - whole - self.longest) / whole).floor() as i64,
            ((hi + last) / whole).floor() as i64,
        );
        for turn in first..=final_turn {
            let ends = way.ends.map(|e| [e[0], e[1], e[2] - turn as f64 * whole]);
            let low: Vec3 = std::array::from_fn(|k| ends[0][k].min(ends[1][k]) - last);
            let high: Vec3 = std::array::from_fn(|k| ends[0][k].max(ends[1][k]) + last);
            let mut stack: Vec<&Node> = self.roots.iter().map(AsRef::as_ref).collect();
            while let Some(node) = stack.pop() {
                cancelled(cancel)?;
                if *work == 0 {
                    return Ok(false);
                }
                *work -= 1;
                if node.lowest > highest
                    || (0..3).any(|k| node.low[k] > high[k] || node.high[k] < low[k])
                {
                    continue;
                }
                match &node.kind {
                    Kind::Branch([left, right]) => stack.extend([left.as_ref(), right.as_ref()]),
                    Kind::Leaf(pass) if radius <= pass.radius => {
                        proven.extend(over(pass, way, ends, bottom, last));
                    }
                    Kind::Leaf(_) => {}
                }
            }
        }
        let length = way.length().hypot(way.tip[1] - way.tip[0]);
        let gap = if way.length() > last {
            last / length
        } else {
            0.
        };
        proven.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut covered = 0.;
        for [from, to] in proven {
            if from > covered + gap {
                return Ok(false);
            }
            covered = to.max(covered);
        }
        Ok(covered >= 1. - gap)
    }
}

/// The part of a way (its ends a number of whole turns on, `ends`) that lies
/// on the pass's own with its bottom, from `bottom[0]` to `bottom[1]`, no lower than the pass
/// emptied.
fn over(
    pass: &RoundPass,
    way: &Way,
    ends: [Vec3; 2],
    bottom: [f64; 2],
    last: f64,
) -> Option<[f64; 2]> {
    let [a, b] = pass.way.ends;
    let length = pass.way.length();
    let unit = sub(b, a).map(|v| v / length);
    let at = ends.map(|p| dot(sub(p, a), unit));
    for (p, k) in ends.iter().zip(at) {
        let foot: Vec3 = std::array::from_fn(|i| a[i] + k * unit[i]);
        if norm(sub(*p, foot)) > last {
            return None;
        }
    }
    let run = at[1] - at[0];
    let t = if run.abs() <= last {
        // A move straight along the tool, over one place.
        if at[0].min(at[1]) < -last || at[0].max(at[1]) > length + last {
            return None;
        }
        [0., 1.]
    } else {
        let share = |k: f64| (k - at[0]) / run;
        let (s, e) = (share(0.), share(length));
        let slack = last / run.abs();
        let (s, e) = (s.min(e) - slack, s.max(e) + slack);
        let t = [s.max(0.), e.min(1.)];
        if t[0] > t[1] {
            return None;
        }
        t
    };
    let same = |x: f64, y: f64| (x - y).abs() <= last;
    let alike = way.joints == pass.way.joints
        && (same(at[0], 0.) && same(at[1], length) || same(at[1], 0.) && same(at[0], length));
    let apart = if alike { 0. } else { pass.way.up + way.down };
    let clear = t.map(|t| {
        let k = ((at[0] + t * run) / length).clamp(0., 1.);
        let emptied = pass.from[0] + k * (pass.from[1] - pass.from[0]);
        let b = bottom[0] + t * (bottom[1] - bottom[0]);
        b - emptied - apart + last_digits(b.abs().max(emptied.abs()))
    });
    let zero = || t[0] + (t[1] - t[0]) * (clear[0] / (clear[0] - clear[1]));
    match clear.map(|c| c >= 0.) {
        [true, true] => Some(t),
        [true, false] => Some([t[0], zero()]),
        [false, true] => Some([zero(), t[1]]),
        [false, false] => None,
    }
}

impl DexelStock {
    /// The moves to come turn about `axis` (stock coordinates), within
    /// `aside_mm` of straight joint moves where they are told by their tips.
    /// What was emptied about the same line before stays known.
    pub(crate) fn turns_about(&mut self, axis: RoundAxis, aside_mm: f64) {
        match &mut self.round {
            Some(round) if round.axis == axis => round.aside_mm = aside_mm,
            _ => self.round = Some(Round::new(axis, aside_mm, self)),
        }
    }
    /// Whether what turned with the part before holds a section of the tool
    /// clear along `pose` (`Round::holds`).
    pub(super) fn cleared_round(
        &self,
        pose: &PoseMove,
        [radius, height]: [f64; 2],
        mut work: u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let Some((round, way)) = self.round.as_ref().and_then(|r| Some((r, r.way(pose)?))) else {
            return Ok(false);
        };
        round.holds(&way, radius, height, &mut work, cancel)
    }
    /// What a cutter empties along `pose`, where nothing stands over it.
    pub(super) fn round_pass(
        &self,
        pose: &PoseMove,
        radius: f64,
        full_from: f64,
    ) -> Option<RoundPass> {
        let round = self.round.as_ref()?;
        round.pass(round.way(pose)?, radius, full_from)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dexel::DexelStockSpec,
        kinematics::{Kinematics, RotaryJoint, Side},
        motion::{AxisLaw, Curve, Motion, MoveKind, WorkFrame},
        rotary::{RotaryAxis, Station},
        stock::NEVER,
    };

    const ASIDE: f64 = 1.25e-3;

    /// Along X through (0, 2, -3).
    fn axis() -> RoundAxis {
        RotaryAxis {
            point_mm: [0., 2., -3.],
            direction: [1., 0., 0.],
            zero: [0., 0., 1.],
        }
        .prepare()
        .unwrap()
    }
    fn round() -> Round {
        let spec: DexelStockSpec = serde_json::from_value(serde_json::json!({
            "version": 1, "units": "mm", "model": "tri_dexel", "min_mm": [0., -38., -43.],
            "max_mm": [60., 42., 37.], "cell_size_mm": 2., "max_rays": 1_000_000, "max_intervals": 4_000_000,
        }))
        .unwrap();
        Round::new(axis(), ASIDE, &DexelStock::new(spec).unwrap())
    }
    fn at(x: f64, turn: f64, r: f64, side: f64) -> Station {
        Station { x, turn, r, side }
    }
    fn motion(curve: Curve, law: AxisLaw) -> Motion {
        Motion {
            id: 1,
            operation: "o".into(),
            tool: "t".into(),
            kind: MoveKind::Cut,
            curve,
            feed_mm_min: Some(100.),
            axis: law,
        }
    }
    /// A piece as `rotary::Writer` writes it: a straight tip, an even turn.
    fn tip(a: Station, b: Station) -> PoseMove {
        let axis = axis();
        let m = motion(
            Curve::Line {
                start: axis.tip(&a),
                end: axis.tip(&b),
            },
            AxisLaw::Turn {
                start: axis.outward(a.turn),
                about: axis.direction().map(|v| -v),
                angle_rad: b.turn - a.turn,
            },
        );
        PoseMove::of(&m, &WorkFrame::identity(), 1e-5, None).unwrap()
    }
    /// The move from `a` to `b` in `n` such pieces.
    fn chain(a: Station, b: Station, n: usize) -> Vec<PoseMove> {
        let at = |k: usize| a.toward(&b, k as f64 / n as f64);
        (0..n).map(|k| tip(at(k), at(k + 1))).collect()
    }
    fn holds(round: &Round, pose: &PoseMove, radius: f64, height: f64) -> bool {
        round.way(pose).is_some_and(|w| {
            round
                .holds(&w, radius, height, &mut 1_000_000, &NEVER)
                .unwrap()
        })
    }
    fn cut(round: &mut Round, pose: &PoseMove, radius: f64, full: f64) {
        let way = round.way(pose).unwrap();
        let pass = round.pass(way, radius, full).unwrap();
        round.append(pass);
    }

    #[test]
    fn a_level_follows_the_one_above_however_either_is_cut_in_pieces() {
        let mut round = round();
        let (a, b) = (at(10., -0.4, 32., 0.), at(35., 0.9, 32., 0.));
        for p in chain(a, b, 41) {
            cut(&mut round, &p, 4., 0.);
        }
        let below = |deeper: f64, x: f64, turns: f64| {
            let on = |s: Station| at(s.x + x, s.turn + turns * TAU, s.r - deeper, s.side);
            chain(on(a), on(b), 29)
        };
        let all = |poses: &[PoseMove], radius, height| {
            poses.iter().all(|p| holds(&round, p, radius, height))
        };
        // 8 deeper with flutes of 10, at a whole turn on or back, too.
        for turns in [-2., 0., 1.] {
            assert!(all(&below(8., 0., turns), 4., 10.));
        }
        // As deep as the flutes: only what is cut in the same pieces.
        assert!(!below(10., 0., 0.).iter().any(|p| holds(&round, p, 4., 10.)));
        let same = chain(at(10., -0.4, 22., 0.), at(35., 0.9, 22., 0.), 41);
        assert!(same.iter().all(|p| holds(&round, p, 4., 10.)));
        let deeper = chain(at(10., -0.4, 21.99, 0.), at(35., 0.9, 21.99, 0.), 41);
        assert!(!deeper.iter().any(|p| holds(&round, p, 4., 10.)));
        // A nanometre beside it, or wider: not proven.
        assert!(
            !below(8., 1e-6, 0.)
                .iter()
                .any(|p| holds(&round, p, 4., 10.))
        );
        assert!(
            !below(8., 0., 0.)
                .iter()
                .any(|p| holds(&round, p, 4.0001, 10.))
        );
        // Down the tool at a place it passed, and at one it did not.
        let down = |x: f64, turn: f64| tip(at(x, turn, 32., 0.), at(x, turn, 24., 0.));
        assert!(holds(
            &round,
            &down(10. + 25. * 0.5, -0.4 + 1.3 * 0.5),
            4.,
            10.
        ));
        assert!(!holds(&round, &down(10. + 25. * 0.5, 0.4), 4., 10.));
        // Past its end.
        let past = tip(at(10., -0.4, 24., 0.), at(9.5, -0.426, 24., 0.));
        assert!(!holds(&round, &past, 4., 10.));
    }

    #[test]
    fn a_gap_in_the_level_above_is_no_proof() {
        let mut round = round();
        let (a, b) = (at(10., 0., 32., 3.), at(10., 1., 32., 3.));
        for (k, p) in chain(a, b, 40).iter().enumerate() {
            if k != 20 {
                cut(&mut round, p, 4., 0.);
            }
        }
        let low = |s: Station| Station { r: s.r - 7., ..s };
        let clear: Vec<bool> = chain(low(a), low(b), 20)
            .iter()
            .map(|p| holds(&round, p, 4., 10.))
            .collect();
        assert_eq!(clear.iter().filter(|c| !**c).count(), 1);
        assert!(!clear[10]);
    }

    #[test]
    fn a_ramp_is_judged_point_by_point_and_a_ball_from_its_full_width() {
        let mut round = round();
        let (a, b) = (at(10., 0., 36., 0.), at(40., 0.5, 30., 0.));
        for p in chain(a, b, 60) {
            cut(&mut round, &p, 4., 4.);
        }
        let low = |by: f64| chain(at(10., 0., 36. - by, 0.), at(40., 0.5, 30. - by, 0.), 37);
        // The ball's full width begins 4 up: 6 less the dip of a piece.
        assert!(low(5.99).iter().all(|p| holds(&round, p, 4., 10.)));
        assert!(!low(6.01).iter().any(|p| holds(&round, p, 4., 10.)));
        // A level way under it is clear only where the ramp was low enough.
        let level = chain(at(10., 0., 28., 0.), at(40., 0.5, 28., 0.), 60);
        let clear: Vec<bool> = level.iter().map(|p| holds(&round, p, 4., 10.)).collect();
        // 28 + 10 >= r + 4 from r = 34 down: a third of the way along.
        assert!((0..60).all(|k| clear[k] == (k >= 21)) || (0..60).all(|k| clear[k] == (k >= 20)));
    }

    #[test]
    fn the_straight_tip_is_no_farther_from_the_joint_move_than_stated() {
        let axis = axis();
        let mut state = 7u64;
        let mut random = |lo: f64, hi: f64| {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            lo + (hi - lo) * ((state >> 33) as f64 / (1u64 << 31) as f64)
        };
        let round = Round {
            aside_mm: 1e3,
            ..round()
        };
        for _ in 0..400 {
            let a = at(
                random(0., 60.),
                random(-7., 7.),
                random(5., 40.),
                random(-8., 8.),
            );
            let b = at(
                random(0., 60.),
                a.turn + random(-0.6, 0.6),
                a.r + random(-3., 3.),
                a.side + random(-3., 3.),
            );
            let pose = tip(a, b);
            let way = round.way(&pose).unwrap();
            let d = (b.turn - a.turn).abs();
            let r = a.r.abs().max(b.r.abs());
            let u = a.side.abs().max(b.side.abs());
            let aside = u * d * d / 8. + d * (b.r - a.r).abs() / 4. + r * d * d * d / 62.;
            for k in 0..=50 {
                let s = k as f64 / 50.;
                let (true_tip, on) = (pose.pose(s).unwrap().tip, a.toward(&b, s));
                let off = sub(true_tip, axis.tip(&on));
                let (up, side) = (
                    dot(off, axis.outward(on.turn)),
                    dot(off, axis.round(on.turn)),
                );
                assert!(
                    up <= way.up + 1e-9 && -up <= way.down + 1e-9,
                    "{up} {way:?}"
                );
                assert!(side.abs() <= aside + 1e-9, "{side} {aside}");
                assert!(dot(off, axis.direction()).abs() < 1e-9);
            }
        }
    }

    /// A lathe's spindle, and joint moves of a tool along or across it.
    fn spindle(tool_axis: Vec3) -> Kinematics {
        Kinematics {
            joints: vec![RotaryJoint {
                word: "C".into(),
                side: Side::Work,
                axis: [0., 0., 1.],
                point_mm: [0.; 3],
                travel_rad: None,
                wraps: true,
                max_rate_rad_s: 10.,
                max_acceleration_rad_s2: None,
            }],
            tool_axis,
            gauge_mm: [0.; 3],
            part_to_machine: WorkFrame::identity(),
            prefer: None,
        }
    }
    fn joints(tool_axis: Vec3, from: (Vec3, f64), to: (Vec3, f64)) -> PoseMove {
        let machine = spindle(tool_axis).prepare().unwrap();
        let tip = |(linear_mm, c): (Vec3, f64)| {
            machine
                .forward(
                    &crate::kinematics::Joints {
                        linear_mm,
                        rotary_rad: [c, 0.],
                    },
                    0.,
                )
                .tip
        };
        let m = motion(
            Curve::Line {
                start: tip(from),
                end: tip(to),
            },
            AxisLaw::Joints {
                from_rad: [from.1, 0.],
                to_rad: [to.1, 0.],
            },
        );
        PoseMove::of(&m, &WorkFrame::identity(), 1e-5, Some((&machine, 0.))).unwrap()
    }

    #[test]
    fn a_lathes_blocks_are_straight_ways_on_the_face_and_on_the_diameter() {
        let about = RotaryAxis {
            point_mm: [0.; 3],
            direction: [0., 0., 1.],
            zero: [1., 0., 0.],
        }
        .prepare()
        .unwrap();
        let empty = Round {
            axis: about,
            ..round()
        };
        // Along the spindle: X and C together, Z down from level to level.
        let mut face = empty.clone();
        let along = [0., 0., 1.];
        let block = |z: f64, c: [f64; 2]| joints(along, ([20., 0., z], c[0]), ([31., 0., z], c[1]));
        let way = face.way(&block(-8., [0.2, 0.9])).unwrap();
        assert!((way.ends[1][0] - 31.).abs() < 1e-12 && way.ends[0][1] == 0.);
        assert!(((way.ends[1][2] - way.ends[0][2]).abs() - 0.7 * face.reach).abs() < 1e-11);
        cut(&mut face, &block(-8., [0.2, 0.9]), 4., 0.);
        assert!(holds(&face, &block(-16., [0.2, 0.9]), 4., 10.));
        assert!(holds(&face, &block(-16., [0.2 - TAU, 0.9 - TAU]), 4., 10.));
        assert!(!holds(&face, &block(-16., [0.2, 0.8]), 4., 10.));
        assert!(!holds(&face, &block(-19., [0.2, 0.9]), 4., 10.));
        // The other side of the spindle with C half round is the same place.
        let other = joints(
            along,
            ([-20., 0., -16.], 0.2 + std::f64::consts::PI),
            ([-31., 0., -16.], 0.9 + std::f64::consts::PI),
        );
        assert!(holds(&face, &other, 4., 10.));
        // Through the middle, or with Y off it, it is no straight way here.
        assert!(
            face.way(&joints(along, ([5., 0., 0.], 0.), ([-5., 0., 0.], 0.3)))
                .is_none()
        );
        assert!(
            face.way(&joints(along, ([5., 1., 0.], 0.), ([9., 1., 0.], 0.3)))
                .is_none()
        );
        // Across it: Z and C, X down, and Y beside the middle.
        let mut wide = empty;
        let across = [1., 0., 0.];
        let block = |x: f64, y: f64| joints(across, ([x, y, 5.], 1.), ([x, y, 9.], 2.5));
        cut(&mut wide, &block(32., 2.), 4., 0.);
        assert!(holds(&wide, &block(22., 2.), 4., 10.));
        assert!(!holds(&wide, &block(22., 2.001), 4., 10.));
        assert!(!holds(&wide, &block(21.9, 2.), 4., 10.));
    }
}
