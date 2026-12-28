//! The check of a path beside an open run of strokes (`planar::chain`).
//!
//! An open run encloses nothing, so there is no inside to ask of. The path is
//! one line from a start to an end, which its maker checks (`chain::measured`).
//!
//! **Claim.** For a run `S`, the distance `d` to one side of it and the
//! tolerance `t`, let `D(p)` be the distance from `p` to the run. Then
//!
//! 1. all of the path has `d - t <= D <= d + t`, whole pieces of it, on the
//!    asked side of the run and going its way, and none of it goes round an end
//!    of the run;
//! 2. at every place at `d + 2 t` beside the run, on that side of a piece or
//!    round a corner, that no other part of the run is as near to, the path
//!    passes within `4 t`. So nothing is missing: where the run can be followed
//!    at `d`, the path does.
//!
//! **Proof.** The first is measured as for a region (`Check::in_band`). For the
//! second those places are lines that can be written down, from each piece and
//! each corner. Of each line, whole parts either are nearer than `d + 2 t` to
//! one other piece, or are within `3 t` of one piece of the path (the farthest
//! point of a part from a piece is known, `Edge::farthest`). What is neither
//! is halved, and a part no longer than `2 t` is told by its middle.
use super::*;

impl Edge {
    /// The pieces of a stroke: two where it is an arc of more than half a turn.
    fn of_stroke(s: &Stroke) -> impl Iterator<Item = Self> {
        let Some((centre, sweep)) = s.arc else {
            return [Some(Self::line(s.a, s.b)), None].into_iter().flatten();
        };
        let w = sub(s.a, centre);
        let radius = norm(w);
        let halves = sweep.abs() > std::f64::consts::PI;
        let bulge = metallic::tan(sweep / if halves { 8. } else { 4. });
        let arc = |start: Point| Arc::new(centre, radius, turned(start, bulge), bulge);
        let first = arc(unit(w));
        if !halves {
            let whole = Self {
                a: s.a,
                b: s.b,
                arc: Some(first),
            };
            return [Some(whole), None].into_iter().flatten();
        }
        let across = first.toward(1.);
        let at = along(centre, across, radius);
        let pieces = [
            Self {
                a: s.a,
                b: at,
                arc: Some(first),
            },
            Self {
                a: at,
                b: s.b,
                arc: Some(arc(across)),
            },
        ];
        pieces.map(Some).into_iter().flatten()
    }
}

impl Check<'_> {
    /// Claim 2 for the line at `level` from one piece of the run or its corner.
    fn followed(&self, line: &Edge, level: f64, near: usize, on: &mut usize) -> Result<(), Miss> {
        let reach = level - self.size + self.tolerance;
        let mut stack = vec![(0f64, 1f64)];
        while let Some((from, to)) = stack.pop() {
            let q = line.part(from, to);
            let m = q.middle();
            let half = q.half(m);
            let (i, distance) = self.source.nearest(m, near);
            if distance + half < level - self.guard
                || q.farthest(&self.source.edges[i]) < level - self.guard
            {
                continue;
            }
            let (k, gap) = self.result.nearest(m, *on);
            *on = k;
            if gap + half <= reach || q.farthest(&self.result.edges[k]) <= reach {
                continue;
            }
            if half > self.tolerance {
                let middle = (from + to) / 2.;
                stack.extend([(middle, to), (from, middle)]);
            } else if distance >= level - self.guard && gap > reach {
                return Err(self.miss(MISSING, m, distance));
            }
        }
        Ok(())
    }
}

/// Whether `path` is the run `source` beside it as asked (this module's claim),
/// a positive offset to the left. Which strokes of the run it reaches: it comes
/// within the tolerance of the line at `offset` from them.
pub(in crate::planar) fn beside(
    source: &[Stroke],
    path: &[Stroke],
    asked: Asked,
) -> Result<Vec<bool>, Miss> {
    let run = |strokes: &[Stroke]| {
        let edges: Vec<_> = strokes.iter().flat_map(Edge::of_stroke).collect();
        let loops = vec![0, edges.len()];
        Outline::of(edges, loops, true)
    };
    let of: Vec<_> = source
        .iter()
        .enumerate()
        .flat_map(|(i, s)| Edge::of_stroke(s).map(move |_| i))
        .collect();
    let (source_run, result) = (run(source), run(path));
    let mut check = Check {
        source: &source_run,
        result: &result,
        size: asked.offset.abs(),
        side: asked.offset.signum(),
        tolerance: asked.tolerance,
        guard: guard(&source_run),
        past: vec![],
    };
    let mut near = 0;
    for q in &result.edges {
        check.in_band(q, &mut near)?;
    }
    let level = check.size + 2. * check.tolerance;
    let mut on = 0;
    for i in 0..source_run.edges.len() {
        if let Some(line) = source_run.beside(i, level, check.side) {
            check.followed(&line, level, i, &mut on)?;
        }
        if let Some(round) = source_run.corner(i, level, check.side) {
            check.followed(&Edge::about(round), level, i, &mut on)?;
        }
    }
    let mut reached = vec![false; source.len()];
    for (i, &stroke) in of.iter().enumerate() {
        reached[stroke] |= source_run
            .beside(i, check.size, check.side)
            .is_some_and(|line| !no_nearer(&result, &line, check.tolerance, check.guard));
    }
    Ok(reached)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    const RIGHT: Asked = Asked {
        offset: -2.,
        tolerance: 1e-5,
    };
    fn line(a: Point, b: Point) -> Stroke {
        Stroke::line(a, b)
    }
    fn arc(a: Point, b: Point, centre: Point, sweep: f64) -> Stroke {
        Stroke {
            a,
            b,
            arc: Some((centre, sweep)),
        }
    }
    /// East, round three quarters of a turn to the left about (10, 5), and a
    /// little south; and the path 2 to the right of it, worked out by hand.
    fn hook() -> (Vec<Stroke>, Vec<Stroke>) {
        let source = vec![
            line([0., 0.], [10., 0.]),
            arc([10., 0.], [5., 5.], [10., 5.], 1.5 * PI),
            line([5., 5.], [5., 4.5]),
        ];
        let path = vec![
            line([0., -2.], [10., -2.]),
            arc([10., -2.], [3., 5.], [10., 5.], 1.5 * PI),
            line([3., 5.], [3., 4.5]),
        ];
        (source, path)
    }

    #[test]
    fn an_arc_of_more_than_half_a_turn_is_two_pieces_of_it() {
        let whole = hook().0[1];
        let pieces: Vec<_> = Edge::of_stroke(&whole).collect();
        assert_eq!(pieces.len(), 2);
        let turn = 5. * std::f64::consts::FRAC_1_SQRT_2;
        assert!(norm(sub(pieces[0].b, [10. + turn, 5. + turn])) < 1e-12);
        assert_eq!((pieces[0].a, pieces[1].b), ([10., 0.], [5., 5.]));
        for (k, piece) in pieces.iter().enumerate() {
            for t in [0., 0.25, 0.5, 0.75, 1.] {
                // Evenly in the tangent of the half angle, so by the arc's ends
                // and its middle only: those are at eighths of the whole.
                let p = piece.at(t);
                assert!((norm(sub(p, [10., 5.])) - 5.).abs() < 1e-12);
                if t == 0.5 {
                    let angle = -PI / 2. + 1.5 * PI * (2 * k + 1) as f64 / 4.;
                    let want = [10. + 5. * angle.cos(), 5. + 5. * angle.sin()];
                    assert!(norm(sub(p, want)) < 1e-12, "{k}: {p:?} {want:?}");
                }
            }
        }
    }

    #[test]
    fn a_path_worked_out_by_hand_passes_and_every_fault_in_it_is_found() {
        let (source, right) = hook();
        assert_eq!(beside(&source, &right, RIGHT), Ok(vec![true; 3]));

        type Fault = fn(&mut Vec<Stroke>);
        let faults: [(&str, Fault, &str); 7] = [
            (
                "the round of it cut short by its chord",
                |p| p[1] = Stroke::line(p[1].a, p[1].b),
                NEARER,
            ),
            (
                "a bump",
                |p| {
                    let bump = [[0.3, -2.], [0.31, -2.0004], [0.32, -2.], [10., -2.]];
                    let mut at = p[0].a;
                    let strokes: Vec<_> = bump
                        .map(|b| Stroke::line(std::mem::replace(&mut at, b), b))
                        .to_vec();
                    p.splice(..1, strokes);
                },
                FARTHER,
            ),
            (
                "off by twice the tolerance",
                |p| {
                    p[0].a[1] += 2e-5;
                    p[0].b[1] += 2e-5;
                },
                NEARER,
            ),
            ("the last leg left out", |p| p.truncate(2), MISSING),
            (
                "the first leg left out",
                |p| {
                    p.remove(0);
                },
                MISSING,
            ),
            (
                "the way back again",
                |p| {
                    let back = p[2].reversed();
                    p.push(back);
                },
                OTHER_SIDE,
            ),
            (
                "round the end of the run",
                |p| {
                    p.push(Stroke {
                        a: [3., 4.5],
                        b: [5., 2.5],
                        arc: Some(([5., 4.5], PI / 2.)),
                    });
                },
                OTHER_SIDE,
            ),
        ];
        for (name, fault, what) in faults {
            let mut wrong = right.clone();
            fault(&mut wrong);
            let found = beside(&source, &wrong, RIGHT).map_err(|m| m.what);
            assert_eq!(found, Err(what), "{name}");
        }
        // The same path as the other side's.
        let left = Asked {
            offset: 2.,
            ..RIGHT
        };
        let found = beside(&source, &right, left).map_err(|m| m.what);
        assert_eq!(found, Err(OTHER_SIDE));
    }

    #[test]
    fn a_spike_between_the_places_of_a_long_stroke_is_not_run_over() {
        // 100 long, with a spike 0.05 high toward the path at 53: every 16th
        // of the path is 2 from it.
        let source = [[53., 0.], [53.1, 0.05], [53.2, 0.], [100., 0.]];
        let mut at = [0., 0.];
        let source = source.map(|b| line(std::mem::replace(&mut at, b), b));
        let path = [line([0., 2.], [100., 2.])];
        let left = Asked {
            offset: 2.,
            ..RIGHT
        };
        let found = beside(&source, &path, left).map_err(|m| m.what);
        assert_eq!(found, Err(NEARER));
    }
}
