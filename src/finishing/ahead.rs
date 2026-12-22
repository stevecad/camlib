//! A finishing pass's moves worked out before their turn, on every core (#39).
//!
//! `Cutter::step` makes a move out of where the cutting stands and nothing
//! else, so a move may be worked out at any time, by any thread, from any state
//! somebody expects. The plan is cut into parts, whole passes or stretches of a
//! long one between two of its vertices; a worker takes each part's start to be
//! the tool at that vertex with nothing left over from before, and goes step by
//! step from there, noting the state each step was made from.
//!
//! The plan itself still goes move by move through the states it comes to. Where
//! a noted state is the very state it is in, bit for bit, the noted step is the
//! one it would have made, and it takes it; where none is, it makes the step
//! itself. An expectation that turns out wrong costs the time spent on it and
//! nothing else. So the moves, their order, the report with its counts of work,
//! and the errors are those of a plan made by one thread, whatever the number of
//! cores and however the parts fall.
//!
//! At a part's first vertex the expectation is wrong as a rule: the tool comes
//! there with the next segment already looked at. One step on the two agree, so
//! the worker before goes that one step past its end.
//!
//! What is worked out ahead is held to a window, so that a run stops within
//! milliseconds of being cancelled, its first move does not wait for the last
//! and the memory stays bounded. On one core, or where threads cannot be had
//! (WebAssembly reports no parallelism), nothing is worked out ahead.
use super::cutting::{CutState, Cutter, LIFT_RUN, Rules, Scratch, Step};
use super::*;
use std::collections::VecDeque;

/// A part's least weight (`weight`), one to a few milliseconds of work:
/// starting a thread takes some hundredths of one.
const PART: f64 = 256.;
/// The most a pass may weigh to be one part, lifted and cut by one worker.
const WHOLE: f64 = 4. * PART;
/// A part's greatest weight, but for a last pair of vertices: past this it
/// ends where the pass runs on.
const LONGEST: f64 = 8. * PART;
/// The most threads: past this the stock's sweep, which is one thread's, is
/// all that is left of the time.
const MOST_WORKERS: usize = 16;
/// Points of a long pass lifted by one worker at a time. A multiple of
/// `LIFT_RUN`, so that a part looks at the facets the whole would.
const LIFT_PART: usize = 8 * LIFT_RUN;
/// Stretches between two points of a long pass given their vertices
/// (`row_vertices`) by one worker at a time.
const DENSE_PART: usize = 8;

/// The signal a worker is given. One type of its own: the planner is compiled
/// for it once, not once more for every caller's signal (#194).
struct Stop<'a>(&'a dyn CancelSignal);
impl CancelSignal for Stop<'_> {
    fn is_cancelled(&self) -> bool {
        self.0.is_cancelled()
    }
}

/// About how many chords the pass from `a` to `b` is cut in: one, and one more
/// each eighth of the cutter's radius. Only the sharing out rests on it.
fn weight(a: [f64; 2], b: [f64; 2], radius: f64) -> f64 {
    1. + (b[0] - a[0]).hypot(b[1] - a[1]) / (radius / 8.)
}

/// Where the passes run, before they are lifted onto the part. Shared between
/// threads.
#[derive(Clone, Copy)]
pub(super) struct Course<'a> {
    pub(super) rules: Rules<'a>,
    /// The passes, empty for the plain rows of a raster.
    pub(super) passes: &'a [Pass],
    /// Those rows: their coordinates where they are not evenly spaced
    /// (`ParallelPlan::raster_coordinates`), their number and pitch, and how
    /// far they run outside the stock before the cutter comes down.
    pub(super) coordinates: &'a [f64],
    pub(super) rows: usize,
    pub(super) pitch: f64,
    pub(super) low: f64,
    pub(super) high: f64,
}
/// A pass on the part.
pub(super) struct Lifted {
    pub(super) vertices: Vec<Vec3>,
    pub(super) air_start: Vec3,
    pub(super) air_end: Vec3,
    pub(super) work: SurfaceWork,
}
impl Course<'_> {
    /// A raster row's ends, from the pass's start to its end, and which way
    /// it runs along the axis.
    fn row(&self, row: usize) -> ([[f64; 2]; 2], bool) {
        let r = &self.rules;
        let cross = 1 - r.axis;
        let c = self.coordinates.get(row).copied().unwrap_or_else(|| {
            raster_coordinate(r.spec, r.radius, cross, self.rows, self.pitch, row)
        });
        let outside = (r.spec.min_mm[cross] - c)
            .max(c - r.spec.max_mm[cross])
            .max(0.);
        let extension = (r.radius * r.radius - outside * outside).max(0.).sqrt();
        let reverse = r.op.row_reversed(row);
        let at = |along: f64| {
            let mut p = [0.; 2];
            p[r.axis] = along;
            p[cross] = c;
            p
        };
        let ends = [
            at(r.spec.min_mm[r.axis] - extension),
            at(r.spec.max_mm[r.axis] + extension),
        ];
        let [low, high] = ends;
        (if reverse { [high, low] } else { ends }, reverse)
    }
    /// Lift pass `row` onto the part.
    ///
    /// A pattern pass is entered and left vertically. Above a contact the
    /// cutter only moves away from the protected solid, which is extruded
    /// downward, so those vertical moves need no further clearance proof. A
    /// raster row is entered and left along itself, which is proven here.
    pub(super) fn lift(
        &self,
        row: usize,
        scratch: &Scratch,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        let cutter = Cutter {
            rules: self.rules,
            vertices: &[],
            scratch,
        };
        let mut work = SurfaceWork::default();
        let (vertices, air) = if self.passes.is_empty() {
            let (ends, reverse) = self.row(row);
            let vertices = cutter.lift(&ends, &mut work, cancel)?;
            let (a, b) = (vertices[0], vertices[1]);
            let (mut air_start, mut air_end) = (a, b);
            let axis = self.rules.axis;
            air_start[axis] = if reverse { self.high } else { self.low };
            air_end[axis] = if reverse { self.low } else { self.high };
            if !cutter.clear(air_start, a, &mut work, cancel)?
                || !cutter.clear(b, air_end, &mut work, cancel)?
            {
                return Err("parallel exterior entry/exit is not continuously clear".into());
            }
            (vertices, [air_start, air_end])
        } else {
            let vertices = cutter.lift(&self.passes[row], &mut work, cancel)?;
            let ends = [vertices[0], vertices[vertices.len() - 1]];
            (vertices, ends)
        };
        Ok(Lifted {
            vertices: cutter.row_vertices(vertices, &mut work, cancel)?,
            air_start: air[0],
            air_end: air[1],
            work,
        })
    }
    /// `lift` for a long pass, its points shared out.
    fn lift_together(
        &self,
        row: usize,
        workers: usize,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        let pass = &self.passes[row];
        let parts: Vec<_> = pass.chunks(LIFT_PART).collect();
        let lifted = spread(parts.len(), workers, cancel, |i, stop| {
            self.lift_points(parts[i], &Stop(stop))
        })?;
        let mut work = SurfaceWork::default();
        let mut vertices = Vec::with_capacity(pass.len());
        for (points, more) in lifted {
            vertices.extend(points);
            work += more;
        }
        let (air_start, air_end) = (vertices[0], vertices[vertices.len() - 1]);
        if self.rules.dense_rows() {
            let stretches = (vertices.len() - 1).div_ceil(DENSE_PART);
            let dense = spread(stretches, workers, cancel, |i, stop| {
                let first = i * DENSE_PART;
                let last = (first + DENSE_PART).min(vertices.len() - 1);
                self.dense_points(vertices[first..=last].to_vec(), &Stop(stop))
            })?;
            vertices.truncate(1);
            for (points, more) in dense {
                vertices.extend_from_slice(&points[1..]);
                work += more;
            }
        }
        Ok(Lifted {
            vertices,
            air_start,
            air_end,
            work,
        })
    }
    fn lift_points(
        &self,
        points: &[[f64; 2]],
        stop: &Stop<'_>,
    ) -> Result<(Vec<Vec3>, SurfaceWork), String> {
        let mut work = SurfaceWork::default();
        let scratch = self.rules.scratch();
        let cutter = Cutter {
            rules: self.rules,
            vertices: &[],
            scratch: &scratch,
        };
        let vertices = cutter.lift(points, &mut work, stop)?;
        Ok((vertices, work))
    }
    fn dense_points(
        &self,
        points: Vec<Vec3>,
        stop: &Stop<'_>,
    ) -> Result<(Vec<Vec3>, SurfaceWork), String> {
        let mut work = SurfaceWork::default();
        let scratch = self.rules.scratch();
        let cutter = Cutter {
            rules: self.rules,
            vertices: &[],
            scratch: &scratch,
        };
        let vertices = cutter.row_vertices(points, &mut work, stop)?;
        Ok((vertices, work))
    }
    /// Pass `row` lifted and cut to its end; None where that is refused: the
    /// plan finds the refusal itself when it comes to it.
    fn whole_pass(
        &self,
        row: usize,
        stop: &Stop<'_>,
    ) -> Result<Option<(Lifted, Vec<Noted>)>, String> {
        let scratch = self.rules.scratch();
        let lifted = match self.lift(row, &scratch, stop) {
            Ok(lifted) => lifted,
            Err(e) if stop.is_cancelled() => return Err(e),
            Err(_) => return Ok(None),
        };
        let cutter = Cutter {
            rules: self.rules,
            vertices: &lifted.vertices,
            scratch: &scratch,
        };
        let start = cutter.expected(0);
        let steps = cutter.go_on(start, lifted.vertices.len(), stop)?;
        Ok(Some((lifted, steps)))
    }
    fn weight(&self, row: usize) -> f64 {
        let radius = self.rules.radius;
        if self.passes.is_empty() {
            let ([a, b], _) = self.row(row);
            return weight(a, b, radius);
        }
        self.passes[row]
            .windows(2)
            .map(|w| weight(w[0], w[1], radius))
            .sum()
    }
}
impl Rules<'_> {
    /// Scratch for one thread.
    fn scratch(&self) -> Scratch {
        self.flat.map_or_else(Scratch::default, |f| f.scratch())
    }
    /// A stretch of a lifted pass cut from `start` to the step after it has
    /// passed vertex `end`.
    fn stretch(
        &self,
        vertices: &[Vec3],
        start: Option<&CutState>,
        first: usize,
        end: usize,
        stop: &Stop<'_>,
    ) -> Result<Vec<Noted>, String> {
        let scratch = self.scratch();
        let cutter = Cutter {
            rules: *self,
            vertices,
            scratch: &scratch,
        };
        let start = start.cloned().unwrap_or_else(|| cutter.expected(first));
        cutter.go_on(start, end, stop)
    }
}
/// A step, and the state it was made from.
pub(super) struct Noted {
    before: CutState,
    step: Step,
}
impl Cutter<'_> {
    /// The tool at `vertex` with nothing left over from before it.
    fn expected(&self, vertex: usize) -> CutState {
        let mut tip = self.vertices[vertex];
        tip[2] -= self.tip_offset;
        CutState::at(tip, vertex)
    }
    /// The steps from `state` on, to the first made from a state past vertex
    /// `end`, the pass's end, or a step that is refused.
    fn go_on(
        &self,
        mut state: CutState,
        end: usize,
        stop: &Stop<'_>,
    ) -> Result<Vec<Noted>, String> {
        let mut steps = vec![];
        loop {
            let past = state.cursor > end;
            let step = match self.step(&state, stop) {
                Ok(step) => step,
                Err(e) if stop.is_cancelled() => return Err(e),
                // Refused from a state the plan may never come to; if it
                // does, it makes the step and is refused itself.
                Err(_) => return Ok(steps),
            };
            let last = past || step.moved.is_none();
            let after = step.after.clone();
            steps.push(Noted {
                before: state,
                step,
            });
            if last {
                return Ok(steps);
            }
            state = after;
        }
    }
}

/// `roughing::parallel::ordered`, with this planner's words for its refusals
/// and the workers' profile spans added to the caller's.
pub(super) fn spread<T: Send>(
    count: usize,
    workers: usize,
    cancel: &impl CancelSignal,
    job: impl Fn(usize, &dyn CancelSignal) -> Result<T, String> + Sync,
) -> Result<Vec<T>, String> {
    use crate::roughing::parallel::ordered;
    #[cfg(feature = "profile-planning")]
    let done = {
        use crate::planning_profile::{absorb, capture, is_active};
        let profiled = is_active();
        let job = |i: usize, stop: &dyn CancelSignal| {
            if profiled && !is_active() {
                let (value, spans) = capture(|| job(i, stop));
                value.map(|v| (v, spans))
            } else {
                job(i, stop).map(|v| (v, Default::default()))
            }
        };
        ordered(count, workers, cancel, job, |_| Ok(())).map(|values| {
            values
                .into_iter()
                .map(|(value, spans)| {
                    absorb(spans);
                    value
                })
                .collect()
        })
    };
    #[cfg(not(feature = "profile-planning"))]
    let done = ordered(count, workers, cancel, job, |_| Ok(()));
    done.map_err(|e| {
        if e.contains("cancelled") {
            "parallel planning cancelled".into()
        } else {
            e.replace("roughing layer", "parallel planning")
        }
    })
}

/// What has been worked out before its turn.
pub(super) struct Ahead {
    pub(super) workers: usize,
    /// Passes after the current one, in order.
    passes: VecDeque<(usize, Lifted, Vec<Noted>)>,
    /// Steps of the current pass, in order.
    steps: VecDeque<Noted>,
    /// The first cursor past what has been shared out of the current pass.
    until: usize,
    /// Parts of the least weight in the next window: as many as there are
    /// workers at first, so that the first move comes soon, then more, so that
    /// threads are started less often.
    parts: usize,
    /// Steps taken from those noted, and steps made by the plan itself while
    /// there were noted ones to take.
    taken: usize,
    missed: usize,
}
impl Default for Ahead {
    fn default() -> Self {
        let workers = std::thread::available_parallelism().map_or(1, usize::from);
        Self::with(workers.min(MOST_WORKERS))
    }
}
impl Ahead {
    pub(super) fn with(workers: usize) -> Self {
        Self {
            workers,
            passes: VecDeque::new(),
            steps: VecDeque::new(),
            until: 0,
            parts: workers,
            taken: 0,
            missed: 0,
        }
    }
    fn grow(&mut self) {
        self.parts = (2 * self.parts).min(8 * self.workers);
    }
    /// The current pass is not the one the steps noted for it were made on.
    pub(super) fn forget_pass(&mut self) {
        self.steps.clear();
        self.until = 0;
    }
    /// Pass `row`, lifted; the short passes that follow it are lifted and cut
    /// with it.
    pub(super) fn pass(
        &mut self,
        course: &Course<'_>,
        row: usize,
        scratch: &Scratch,
        cancel: &impl CancelSignal,
    ) -> Result<Lifted, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("finishing.lift");
        self.forget_pass();
        while self.passes.front().is_some_and(|(r, ..)| *r < row) {
            self.passes.pop_front();
        }
        if self.workers > 1 && self.passes.front().is_none_or(|(r, ..)| *r != row) {
            self.passes.clear();
            // As many passes as fill the window, all short enough to be parts.
            let (mut rows, mut total) = (vec![], 0.);
            for r in row..course.rows {
                let weight = course.weight(r);
                if weight > WHOLE || total >= PART * self.parts as f64 {
                    break;
                }
                total += weight;
                rows.push(r);
            }
            if rows.len() > 1 && total >= PART {
                let passes = spread(rows.len(), self.workers, cancel, |i, stop| {
                    course.whole_pass(rows[i], &Stop(stop))
                })?;
                for (r, pass) in rows.into_iter().zip(passes) {
                    if let Some((lifted, steps)) = pass {
                        self.passes.push_back((r, lifted, steps));
                    }
                }
                self.grow();
            }
        }
        if self.passes.front().is_some_and(|(r, ..)| *r == row)
            && let Some((_, lifted, steps)) = self.passes.pop_front()
        {
            self.steps = steps.into();
            self.until = lifted.vertices.len();
            return Ok(lifted);
        }
        if self.workers > 1 && course.passes.get(row).is_some_and(|p| p.len() > LIFT_PART) {
            return course.lift_together(row, self.workers, cancel);
        }
        course.lift(row, scratch, cancel)
    }
    /// The step from `state`, made now or taken from those noted.
    pub(super) fn step(
        &mut self,
        cutter: &Cutter<'_>,
        state: &CutState,
        cancel: &impl CancelSignal,
    ) -> Result<Step, String> {
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("finishing.step");
        if self.workers <= 1 {
            return cutter.step(state, cancel);
        }
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        let mut found = self.find(state);
        if found.is_none() && state.cursor >= self.until {
            self.share_out(cutter, state, cancel)?;
            found = self.find(state);
        }
        let Some(at) = found else {
            self.missed += usize::from(!self.steps.is_empty());
            return cutter.step(state, cancel);
        };
        // Taken only once nothing can stop the move any more: a run cancelled
        // here goes on with this very step.
        if cancel.is_cancelled() {
            return Err("parallel planning cancelled".into());
        }
        self.taken += 1;
        self.steps.drain(..at);
        self.steps
            .pop_front()
            .map_or_else(|| cutter.step(state, cancel), |noted| Ok(noted.step))
    }
    /// Where among the noted steps the one from `state` is.
    fn find(&self, state: &CutState) -> Option<usize> {
        self.steps
            .iter()
            .take_while(|noted| noted.before.cursor <= state.cursor)
            .position(|noted| noted.before.is(state))
    }
    /// Share out the pass from `state` on: the first part from there, each
    /// further one from the vertex where the one before it ends.
    fn share_out(
        &mut self,
        cutter: &Cutter<'_>,
        state: &CutState,
        cancel: &impl CancelSignal,
    ) -> Result<(), String> {
        let vertices = cutter.vertices;
        self.steps.clear();
        // Expectations that go wrong more often than not are not worth their
        // threads: chords merged two by two from an odd vertex never meet
        // those merged from an even one.
        if self.missed > 256 && self.missed > self.taken {
            self.workers = 1;
            return Ok(());
        }
        let mut starts = vec![state.cursor];
        let (mut total, mut part, mut end) = (0., 0., state.cursor);
        while end + 1 < vertices.len() {
            let (a, b) = (vertices[end], vertices[end + 1]);
            let more = weight([a[0], a[1]], [b[0], b[1]], cutter.radius);
            (total, part) = (total + more, part + more);
            end += 1;
            // A part ends at a corner where one is not too far: chords are
            // never merged across it, so the expectation there comes right.
            let corner = vertices
                .get(end + 1)
                .is_none_or(|c| xy_off_chord(b, a, *c) > cutter.off_chord());
            if part < PART || !(corner || part >= LONGEST) {
                continue;
            }
            starts.push(end);
            part = 0.;
            if starts.len() > self.workers && total >= PART * self.parts as f64 {
                break;
            }
        }
        // The last start is where the window ends: the pass's end where it
        // was reached.
        if starts.last() != Some(&end) {
            starts.push(end);
        }
        if starts.len() <= 2 {
            // One part: no better than making its steps in turn.
            self.until = end + 1;
            return Ok(());
        }
        #[cfg(feature = "profile-planning")]
        let _profile = crate::planning_profile::span("finishing.window");
        let rules = cutter.rules;
        let parts = spread(starts.len() - 1, self.workers, cancel, |i, stop| {
            let from = (i == 0).then_some(state);
            rules.stretch(vertices, from, starts[i], starts[i + 1], &Stop(stop))
        })?;
        self.steps = parts.into_iter().flatten().collect();
        self.until = end + 1;
        self.grow();
        Ok(())
    }
}

#[cfg(test)]
mod tests;
