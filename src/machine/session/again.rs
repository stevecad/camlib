//! The program run again for the next part, on the declared machine.
//!
//! After the program's end route the axes stand where the run leaves them,
//! with its last tool, and the next blank is on the table. The program's
//! opening blocks (`crate::second_run::Opening`) are run from there: the
//! first tool's change over its declared route, then each block to the axes
//! it names, until the machine stands where it did on the first run. The
//! rest of the program is then the first run's, which was checked. The last
//! run's cuts are not repeated: the blank is the stock the program began
//! with.
//!
//! The machine's bodies are examined over that way by the check of a route,
//! in the box of its ends where rapids run each axis at its own rate. The
//! tool is held to the blank by its own profile, and to the setup's scene and
//! the first operation's avoid areas, which are no bodies of the machine.
//!
//! With rotary joints the same is done from their last angles, over the
//! program's machine positions (G53) and the turns it makes before its first
//! tool. A program that turns none of them back rests on them standing where
//! it was told they do (`RotarySetup.start_rotary_deg`, a premise its post
//! states), and is not followed: where they stand then is the operator's.
use super::*;
use crate::{
    limits::AvoidArea,
    machine::geometry::dot,
    second_run::{self, Around, Met, Opening, Passage, Story, Way, go, near, spot},
    verification::Scene,
};

/// Numeric safety: two joints stand at one angle.
const SAME_RAD: f64 = 1e-9;

/// What a second run is followed from.
pub(super) struct Again {
    pub opening: Opening,
    /// The run the program began with, and so the next one's.
    manifest: StreamManifest,
    scene: Option<Scene>,
    pub avoid: Vec<AvoidArea>,
    /// Where the first setup is in the part and the rotary joints stood, on
    /// a machine that has them.
    frame: WorkFrame,
    rotary: [f64; 2],
}
impl Again {
    pub fn new(
        definition: &serde_json::Value,
        manifest: &StreamManifest,
        scene: Option<Scene>,
    ) -> Option<Self> {
        Some(Self {
            opening: Opening::new(definition, manifest)?,
            manifest: manifest.clone(),
            scene,
            avoid: vec![],
            frame: WorkFrame::identity(),
            rotary: [0.; 2],
        })
    }
    /// How the machine stands as the program begins.
    pub fn begins(&mut self, session: &Session) {
        if let Some(c) = &session.carried {
            self.frame = c.setup_frame().clone();
            self.rotary = c.rotary();
        }
    }
    /// Whether the opening blocks bring every rotary joint to where the
    /// first run had it, from `ends`.
    fn turns_back(&self, ends: [f64; 2]) -> bool {
        let (mut now, mut then) = (ends, self.rotary);
        for to in &self.opening.axes {
            now = std::array::from_fn(|k| to.rotary_rad[k].unwrap_or(now[k]));
            then = std::array::from_fn(|k| to.rotary_rad[k].unwrap_or(then[k]));
        }
        for way in &self.opening.ways {
            then = way.turned.unwrap_or(then);
            now = turned(now, then, way.joints);
        }
        (0..2).all(|k| (now[k] - then[k]).abs() <= SAME_RAD)
    }
}
/// Rotary joints at `now` after a block that names some of them and left the
/// first run's at `then`.
fn turned(now: [f64; 2], then: [f64; 2], named: [bool; 2]) -> [f64; 2] {
    std::array::from_fn(|k| if named[k] { then[k] } else { now[k] })
}

/// Where a second run stands beside the first one.
#[derive(Clone, Copy)]
struct Stand {
    axes: Vec3,
    rotary: [f64; 2],
    /// The first run's, after the same blocks.
    first_axes: Vec3,
    first_rotary: [f64; 2],
}

impl Session {
    /// The avoid areas of the program's first operation, which the replayed
    /// moves do not have: a second run's way to its start keeps out of them.
    pub fn keep_off(&mut self, areas: Vec<AvoidArea>) {
        if let Some(again) = &mut self.again {
            again.avoid = areas;
        }
    }

    /// Follow the program's second run from where the first one ends. What
    /// it meets is a violation where the machine certainly passes there, and
    /// uncertain otherwise.
    pub(super) fn run_again(&mut self, cancel: &impl CancelSignal) -> Result<(), String> {
        let Some(again) = self.again.take() else {
            return Ok(());
        };
        let (Some((first, tip)), Some(last)) = (again.opening.first(), self.active.clone()) else {
            return Ok(());
        };
        let ends = self.carried.as_ref().map_or([0.; 2], Carried::rotary);
        if self.carried.is_some() && !again.turns_back(ends) {
            return Ok(());
        }
        let Again {
            opening,
            manifest,
            scene,
            avoid,
            frame,
            rotary: mut first_rotary,
        } = again;
        let mark = self.report.findings.len();
        let around = Around::new(scene.as_ref(), &avoid)?;
        self.replay = StreamProducer::new(manifest)?;
        if let Some(c) = &mut self.carried {
            c.begin_again(&frame);
        }
        let route = (self.prepared.model.tool_change_routes)
            .get(&first)
            .ok_or("decoded tool has no declared complete route")?;
        let moves = !route.before_index_mm.is_empty() || !route.after_index_mm.is_empty();
        let placed = moves || !self.prepared.model.program_end_route_mm.is_empty();
        let slack = if first == last && !placed {
            // Every axis stands where the program's own words left it, off by
            // what the blank is off by.
            [0.; 2]
        } else {
            self.placing_error(&[first.as_str(), last.as_str()])?
        };
        let remedy = if self.carried.is_none() {
            let longest = [&first, &last]
                .iter()
                .filter_map(|t| self.tools.get(*t))
                .map(|t| t.definition().gauge_length_mm)
                .fold(0., f64::max);
            second_run::remedy(
                around.top(Some(self.replay.stock()?)).map(|z| z + longest),
                (!opening.goes_over_first()).then_some(tip),
            )
        } else {
            second_run::remedy(None, None)
        };
        let end = self.stands_at(self.axes, &last)?;
        let mut story = Story {
            first: &first,
            last: &last,
            end: end.clone(),
            start: end,
            skipped: false,
            remedy,
        };

        // The next blank, with the last tool where the run left it.
        self.meet_blank(&last, &story, slack, mark, cancel)?;
        // Machine positions named before there is a tool.
        for to in &opening.axes {
            let from = self.report.findings.len();
            self.failed = false;
            let moved = self.axis_move(to, &on_second_run(), cancel);
            self.failed = true;
            moved?;
            self.retell(mark, from, &story, true);
            first_rotary = std::array::from_fn(|k| to.rotary_rad[k].unwrap_or(first_rotary[k]));
        }

        // A control that has the first tool in the spindle may skip its
        // change and the moves of its route.
        let ways: &[bool] = match (first == last, moves) {
            (true, true) => &[false, true],
            (true, false) => &[true],
            (false, _) => &[false],
        };
        let base = (
            self.axes,
            self.carried.as_ref().map_or([0.; 2], Carried::rotary),
        );
        for &kept in ways {
            self.axes = base.0;
            self.active = Some(last.clone());
            if let Some(c) = &mut self.carried {
                c.stand_at(base.1);
            }
            story.skipped = kept && moves;
            if !kept {
                let from = self.report.findings.len();
                self.mount(&first, &mut on_second_run(), true, cancel)?;
                self.retell(mark, from, &story, true);
            }
            story.start = self.stands_at(self.axes, &first)?;
            let mut stand = Stand {
                axes: self.axes,
                rotary: base.1,
                first_axes: self.axes_at(&first, tip, first_rotary)?,
                first_rotary,
            };
            // Without a change it stands where the run before ended.
            if !kept && !near(stand.axes, stand.first_axes) {
                let here = (stand.axes, stand.rotary);
                self.follow(&first, &around, here, false, slack, &story, mark, cancel)?;
            }
            for way in &opening.ways {
                stand = self.follow_way(&first, &around, stand, way, slack, &story, mark, cancel)?;
            }
            let columns = self.word_ways();
            let off: Vec3 = sub(stand.axes, stand.first_axes);
            if opening.cut_down && (0..2).any(|k| dot(off, columns[k]).abs() > 1e-6) {
                let at = self.stands_at(stand.axes, &first)?;
                let start = self.stands_at(stand.first_axes, &first)?;
                self.tell("program", Status::Uncertain, story.astray(&at, &start), mark)?;
            }
        }
        Ok(())
    }

    /// One opening block on the second run.
    #[allow(clippy::too_many_arguments)]
    fn follow_way(
        &mut self,
        first: &str,
        around: &Around,
        stand: Stand,
        way: &Way,
        slack: [f64; 2],
        story: &Story<'_>,
        mark: usize,
        cancel: &impl CancelSignal,
    ) -> Result<Stand, String> {
        let first_rotary = way.turned.unwrap_or(stand.first_rotary);
        let rotary = turned(stand.rotary, first_rotary, way.joints);
        let columns = self.word_ways();
        let first_axes = self.axes_at(first, way.to, first_rotary)?;
        let next = Stand {
            axes: go(stand.axes, first_axes, way.named, &columns),
            rotary,
            first_axes,
            first_rotary,
        };
        let turns = rotary != stand.rotary;
        let was = near(stand.axes, stand.first_axes) && still(stand.rotary, stand.first_rotary);
        let is = near(next.axes, first_axes) && still(rotary, first_rotary);
        // Where both runs stand together before and after, the block's move
        // is the first run's.
        if (turns || !near(stand.axes, next.axes)) && !(was && is) {
            self.axes = stand.axes;
            if let Some(c) = &mut self.carried {
                c.stand_at(stand.rotary);
            }
            let to = (next.axes, rotary);
            self.follow(first, around, to, !way.straight, slack, story, mark, cancel)?;
        }
        if way.keeps_level && dot(sub(stand.axes, stand.first_axes), columns[2]) < -1e-6 {
            let low = self.stands_at(stand.axes, first)?;
            let high = self.stands_at(stand.first_axes, first)?;
            self.tell("program", Status::Uncertain, story.sunk(&low, &high), mark)?;
        }
        self.axes = next.axes;
        if let Some(c) = &mut self.carried {
            c.stand_at(rotary);
        }
        Ok(next)
    }

    /// The first tool from where the machine stands to `to`, against
    /// everything declared.
    #[allow(clippy::too_many_arguments)]
    fn follow(
        &mut self,
        first: &str,
        around: &Around,
        (to, rotary): (Vec3, [f64; 2]),
        rapid: bool,
        slack: [f64; 2],
        story: &Story<'_>,
        mark: usize,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let own = rapid && self.prepared.model.rapid_mode == RapidMode::AxisIndependent;
        let from = self.report.findings.len();
        let turns = if let Some(c) = &self.carried {
            let turns = c.rotary() != rotary;
            self.carried_joints(to, rotary, own, None, &on_second_run(), cancel)?;
            turns
        } else {
            // The tool against the blank follows, by its own profile.
            let path = Path::absolute(self.axes, to, own);
            self.check_path(&path, on_second_run(), true, cancel)?;
            false
        };
        self.retell(mark, from, story, !story.skipped);
        // The scene, the avoid areas and a height-field blank are upright in
        // the setup, and so is the tool while the joints hold it there.
        let (frame, _) = self.placement(first)?;
        if turns || frame.z[0].hypot(frame.z[1]) > 1e-9 || frame.z[2] < 0. {
            return Ok(());
        }
        let passage = Passage {
            from: self.tip_at(self.axes, first)?,
            to: self.tip_at(to, first)?,
            // Machine X and Y in the setup's coordinates.
            own: own.then_some([[frame.x[0], frame.y[0]], [frame.x[1], frame.y[1]]]),
            slack,
        };
        let stock = match &self.carried {
            None => Some(self.replay.stock()?),
            // Examined with the machine's bodies.
            Some(_) => None,
        };
        let tool = self.tools.get(first).ok_or("machine tool missing")?;
        let found = around.met(stock, tool, &passage, cancel)?;
        let (a, b) = (spot(passage.from), spot(passage.to));
        for met in found {
            let status = second_run::status(&met, !story.skipped);
            self.tell(&met.id, status, story.way(&met, &a, &b, own), mark)?;
        }
        Ok(())
    }

    /// The last tool and the machine where the run before left them, against
    /// the next blank alone: everything else stood there already.
    fn meet_blank(
        &mut self,
        last: &str,
        story: &Story<'_>,
        slack: [f64; 2],
        mark: usize,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let from = self.report.findings.len();
        if self.carried.is_some() {
            self.carried_route(self.axes, false, None, &on_second_run(), cancel)?;
            let stock = |f: &Finding| f.bodies.iter().any(|b| b == "@stock");
            let found = self.report.findings.split_off(from);
            self.report.findings.extend(found.into_iter().filter(stock));
            self.settle_status();
            self.retell(mark, from, story, true);
            return Ok(());
        }
        let path = Path::absolute(self.axes, self.axes, false);
        let mut work = Budget {
            remaining: self.prepared.model.options.max_axis_tests,
            cancel,
        };
        for body in self.bodies()? {
            if body.id != "@tool" && !self.allowed(&body.id, "@stock") {
                self.check_stock(&body, &path, &on_second_run(), &mut work)?;
            }
        }
        self.retell(mark, from, story, true);
        let tool = self.tools.get(last).ok_or("machine tool missing")?;
        let still = Passage::still(self.tip_at(self.axes, last)?, slack);
        let found: Vec<Met> =
            Around::default().met(Some(self.replay.stock()?), tool, &still, cancel)?;
        for met in found {
            let status = second_run::status(&met, true);
            self.tell(&met.id, status, story.standing(&met), mark)?;
        }
        Ok(())
    }

    /// Whether the second run's findings, those since `mark`, have one about
    /// `bodies`: each pair is told once, the first time or the first time for
    /// certain.
    fn known(&mut self, mark: usize, bodies: &[String; 2], status: Status, detail: &str) -> bool {
        let Some(f) = (self.report.findings[mark..].iter_mut()).find(|f| f.bodies == *bodies)
        else {
            return false;
        };
        if status == Status::Violation && f.status != Status::Violation {
            f.status = status;
            f.detail = detail.into();
            self.report.status = Status::Violation;
        }
        true
    }
    /// A finding of the second run.
    fn tell(
        &mut self,
        with: &str,
        status: Status,
        detail: String,
        mark: usize,
    ) -> Result<(), String> {
        let bodies = ["@tool".to_string(), with.to_string()];
        if self.known(mark, &bodies, status, &detail) {
            return Ok(());
        }
        self.finding(status, second_run::KIND, bodies, 0., detail, &on_second_run())
    }
    /// The findings after `from`, which a check of a route made, in the
    /// second run's words. `sure`: the machine certainly goes there.
    fn retell(&mut self, mark: usize, from: usize, story: &Story<'_>, sure: bool) {
        let found = self.report.findings.split_off(from);
        for mut f in found {
            // An axis out of its travel on the first run is told already.
            let told = |g: &Finding| g.kind == f.kind && g.bodies == f.bodies;
            if f.kind == "machine_travel" && self.report.findings[..mark].iter().any(told) {
                continue;
            }
            if !sure {
                f.status = Status::Uncertain;
            }
            f.detail = story.route(&f.bodies, &f.detail);
            if self.known(mark, &f.bodies, f.status, &f.detail) {
                continue;
            }
            // Leaving the travel keeps its kind, which is never accepted.
            if f.kind != "machine_travel" {
                f.kind = second_run::KIND.into();
            }
            f.route = Some(second_run::KIND.into());
            self.report.findings.push(f);
        }
        self.settle_status();
    }
    /// The report's status from its findings.
    fn settle_status(&mut self) {
        let findings = &self.report.findings;
        self.report.status = if findings.iter().any(|f| f.status == Status::Violation) {
            Status::Violation
        } else if findings.is_empty() {
            Status::Clear
        } else {
            Status::Uncertain
        };
    }

    /// How far a tool may be from where machine positions and its calibration
    /// put it beside the work, in XY and in Z.
    fn placing_error(&self, tools: &[&str]) -> Result<[f64; 2], String> {
        let m = &self.prepared.model;
        let size = |k: usize| {
            m.work_error_min_mm[k]
                .abs()
                .max(m.work_error_max_mm[k].abs())
        };
        let mut z = size(2);
        for tool in tools {
            let [low, high] = gauge_error(self.calibration(tool)?);
            z += low[2].abs().max(high[2].abs());
        }
        Ok([size(0).hypot(size(1)), z])
    }
    /// The machine axes with `tool`'s tip at a program position of the first
    /// setup and the rotary joints at `rotary`.
    fn axes_at(&self, tool: &str, tip: Vec3, rotary: [f64; 2]) -> Result<Vec3, String> {
        let g = gauge(self.calibration(tool)?);
        let (frame, offset) = match &self.carried {
            None => (self.prepared.model.work_to_machine.clone(), g),
            Some(c) => c.placed(&self.prepared, &rotary, g),
        };
        Ok(add(transform(&frame, tip), offset))
    }
    /// `tool`'s tip in the setup's coordinates with the axes there, as the
    /// rotary joints stand.
    fn tip_at(&self, axes: Vec3, tool: &str) -> Result<Vec3, String> {
        let (frame, offset) = self.placement(tool)?;
        let from = sub(sub(axes, offset), frame.origin_mm);
        Ok([dot(from, frame.x), dot(from, frame.y), dot(from, frame.z)])
    }
    /// The same in words. With rotary joints, whose setups turn, it is the
    /// machine's own position.
    fn stands_at(&self, axes: Vec3, tool: &str) -> Result<String, String> {
        Ok(if self.carried.is_some() {
            format!("machine {}", spot(axes))
        } else {
            format!("work {}", spot(self.tip_at(axes, tool)?))
        })
    }
    /// Which way each word of the program moves the machine axes: along the
    /// work offset's axes, or, where explicit joint positions are written,
    /// along the machine's own.
    fn word_ways(&self) -> [Vec3; 3] {
        let f = &self.prepared.model.work_to_machine;
        if self.carried.is_some() {
            [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]]
        } else {
            [f.x, f.y, f.z]
        }
    }
}
fn still(a: [f64; 2], b: [f64; 2]) -> bool {
    (0..2).all(|k| (a[k] - b[k]).abs() <= SAME_RAD)
}
/// Where the findings of a second run are.
fn on_second_run() -> Attribution {
    Attribution {
        route: Some(second_run::KIND.into()),
        ..Default::default()
    }
}
