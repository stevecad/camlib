//! Exact one-sided offset of an open line/arc chain (sideways compensation of
//! an open contour).
//!
//! The offset is constructed by the same kernel as region offsets
//! (cavalier_contours 0.9.0, open-polyline parallel offset): each line moves
//! parallel, each arc keeps its centre with its radius changed by the offset,
//! convex joints are closed by an arc about the joint, concave joints are
//! trimmed at the intersection of the neighbours, and every span closer to
//! the chain than the offset is removed. The offset starts and ends on the
//! normals through the chain's end points: nothing wraps around the ends.
//!
//! The kernel result is not trusted. It is accepted only when it is one
//! continuous path from the start normal to the end normal, lies at the
//! offset distance from the chain on the asked side along all of it, leaves
//! out nothing that can be followed at that distance (both proved for whole
//! pieces, `offset::check::run`), and touches every segment of the chain.
//! What does not pass is made again: by the same kernel with a finer joining
//! distance, then from chords by the integer kernel, each measured the same.
//! Only where none passes is the chain refused: a segment the cutter cannot
//! reach is never dropped silently.
use super::{
    FINER, NotMade, flatten,
    offset::check::{Asked, run},
};
use crate::{Point, pocket::Stroke};
use cavalier_contours::polyline::{
    PlineOffsetOptions, PlineSource, PlineSourceMut, PlineVertex, Polyline,
};
use clipper2_rust::Point64;
use std::f64::consts::PI;

fn arc_radius(s: &Stroke) -> Option<(Point, f64, f64)> {
    s.arc
        .map(|(c, sweep)| (c, (s.a[0] - c[0]).hypot(s.a[1] - c[1]), sweep))
}

/// Point of the stroke at parameter `t` in 0..=1 (by arc angle for arcs).
fn point_at(s: &Stroke, t: f64) -> Point {
    match arc_radius(s) {
        None => [
            s.a[0] + t * (s.b[0] - s.a[0]),
            s.a[1] + t * (s.b[1] - s.a[1]),
        ],
        Some((c, r, sweep)) => {
            let angle = (s.a[1] - c[1]).atan2(s.a[0] - c[0]) + t * sweep;
            [c[0] + r * angle.cos(), c[1] + r * angle.sin()]
        }
    }
}

fn left_normal(t: Point) -> Point {
    [-t[1], t[0]]
}

/// Offset the open chain by `offset_mm`: positive to the left of the
/// direction of travel, negative to the right. `epsilon_mm` is the
/// construction resolution, `guard_mm` the acceptance band of the checks.
pub(crate) fn offset_open_chain(
    chain: &[Stroke],
    offset_mm: f64,
    epsilon_mm: f64,
    guard_mm: f64,
) -> Result<Vec<Stroke>, String> {
    let distance = offset_mm.abs();
    let side = side(offset_mm);
    if chain.is_empty() || !offset_mm.is_finite() || distance <= guard_mm || distance > 1e6 {
        return Err("a side offset needs a chain and a finite offset above the tolerance".into());
    }
    // An arc curving towards the offset side keeps its centre and loses the
    // offset from its radius; at or below zero there is no offset arc.
    for (i, s) in chain.iter().enumerate() {
        if let Some((_, radius, sweep)) = arc_radius(s)
            && radius - offset_mm * sweep.signum() <= guard_mm
        {
            return Err(format!(
                "segment {i}: the arc of radius {radius} mm curves towards the {side} side and is not larger than the offset {distance} mm (tool radius plus allowance), so the cutter cannot follow it; use a smaller tool or allowance, or a larger arc"
            ));
        }
    }
    let source = polyline(chain);
    let mut refusals = Vec::new();
    for way in 0..3 {
        let path = match way {
            0 => by_arcs(&source, chain[0].a, offset_mm, epsilon_mm),
            1 => by_arcs(&source, chain[0].a, offset_mm, epsilon_mm / FINER),
            _ => by_chords(&source, chain, offset_mm, guard_mm),
        };
        match path.and_then(|path| measured(chain, path, offset_mm, guard_mm)) {
            Ok(path) => return Ok(path),
            Err(refusal) => refusals.push(refusal),
        }
    }
    // What the chain is refused for, if one of them came so far as to say it.
    let said = refusals.iter().position(|r| !r.off).unwrap_or(0);
    Err(refusals.swap_remove(said).why)
}

type Made = Result<Vec<Stroke>, NotMade>;
const UNREACHABLE: &str = "use a smaller tool or allowance, or split the path there";

fn side(offset_mm: f64) -> &'static str {
    if offset_mm > 0. { "left" } else { "right" }
}
/// The point beside `at`, where the chain goes the way `tangent`.
fn beside(at: Point, tangent: Point, offset_mm: f64) -> Point {
    let n = left_normal(tangent);
    [at[0] + offset_mm * n[0], at[1] + offset_mm * n[1]]
}

/// The chain as the kernel takes it, about its start.
fn polyline(chain: &[Stroke]) -> Polyline<f64> {
    let origin = chain[0].a;
    let mut source = Polyline::new();
    for s in chain {
        match arc_radius(s) {
            None => {
                source.add(s.a[0] - origin[0], s.a[1] - origin[1], 0.);
            }
            Some((_, _, sweep)) => {
                // A bulge describes at most a half circle: split longer arcs.
                let pieces = if sweep.abs() > PI { 2 } else { 1 };
                let bulge = (sweep / pieces as f64 / 4.).tan();
                for k in 0..pieces {
                    let p = point_at(s, k as f64 / pieces as f64);
                    source.add(p[0] - origin[0], p[1] - origin[1], bulge);
                }
            }
        }
    }
    let end = chain[chain.len() - 1].b;
    source.add(end[0] - origin[0], end[1] - origin[1], 0.);
    source
}

/// The arc kernel's offset of `source`, laid out about `origin`.
fn by_arcs(source: &Polyline<f64>, origin: Point, offset_mm: f64, epsilon_mm: f64) -> Made {
    let options = PlineOffsetOptions {
        handle_self_intersects: true,
        pos_equal_eps: epsilon_mm,
        offset_dist_eps: 4. * epsilon_mm,
        ..Default::default()
    };
    let mut results: Vec<Polyline<f64>> = source.parallel_offset_opt(offset_mm, &options);
    if results.len() != 1 || results[0].is_closed() || results[0].vertex_count() < 2 {
        return Err(NotMade {
            why: format!(
                "the path offset {} mm to the {} is not one continuous path ({} pieces): the chain folds back on itself or passes closer to itself than the offset; {UNREACHABLE}",
                offset_mm.abs(),
                side(offset_mm),
                results.len()
            ),
            off: false,
        });
    }
    let result = results.pop().unwrap();
    let vertices: Vec<PlineVertex<f64>> =
        (0..result.vertex_count()).map(|i| result.at(i)).collect();
    let mut strokes = Vec::with_capacity(vertices.len() - 1);
    for pair in vertices.windows(2) {
        let (v, w) = (pair[0], pair[1]);
        let a = [v.x + origin[0], v.y + origin[1]];
        let b = [w.x + origin[0], w.y + origin[1]];
        let mut stroke = Stroke::line(a, b);
        if v.bulge != 0. {
            // Centre of a bulge arc: on the chord's bisector, as for regions
            // (`Stroke::from_boundary`).
            let factor = (1. - v.bulge * v.bulge) / (4. * v.bulge);
            stroke.arc = Some((
                [
                    (a[0] + b[0]) / 2. - factor * (b[1] - a[1]),
                    (a[1] + b[1]) / 2. + factor * (b[0] - a[0]),
                ],
                4. * v.bulge.atan(),
            ));
        }
        strokes.push(stroke);
    }
    Ok(strokes)
}

/// The integer kernel's offset of `source`, of chords: of the outline of all
/// that is within the offset of the chain and not past an end of it, the part
/// from beside the start to beside the end. Its arcs and its rounds become
/// chords within an eighth of `guard_mm`.
fn by_chords(source: &Polyline<f64>, chain: &[Stroke], offset_mm: f64, guard_mm: f64) -> Made {
    let not_made = |why: String| NotMade { why, off: true };
    let (origin, last) = (chain[0].a, chain[chain.len() - 1]);
    let (grid, chord) = ((guard_mm / 128.).max(1e-8), guard_mm / 8.);
    // Numeric safety: well inside the integers a binary64 holds exactly.
    if offset_mm.abs() / grid > 1e13 {
        return Err(not_made("offset too large for its tolerance".into()));
    }
    let mut points = flatten(source, chord).map_err(not_made)?;
    points.push([last.b[0] - origin[0], last.b[1] - origin[1]]);
    let mut path: Vec<_> = points
        .iter()
        .map(|p| Point64::new((p[0] / grid).round() as i64, (p[1] / grid).round() as i64))
        .collect();
    path.dedup();
    let outline = clipper2_rust::inflate_paths_64(
        &vec![path],
        offset_mm.abs() / grid,
        clipper2_rust::JoinType::Round,
        clipper2_rust::EndType::Butt,
        2.,
        chord / grid,
    );
    let ends = [
        beside(chain[0].a, chain[0].tangent(false), offset_mm),
        beside(last.b, last.tangent(true), offset_mm),
    ];
    let at = |p: &Point64| [p.x as f64 * grid + origin[0], p.y as f64 * grid + origin[1]];
    let apart = |p: Point, q: Point| (p[0] - q[0]).hypot(p[1] - q[1]);
    // The corner of the outline nearest to each: a short first piece is turned
    // a little by the grid, and its corner moved along the path with it.
    let [start, end] = ends.map(|want| {
        let corners = outline
            .iter()
            .enumerate()
            .flat_map(|(k, l)| l.iter().enumerate().map(move |(i, p)| (k, i, p)));
        corners
            .map(|(k, i, p)| (k, i, apart(at(p), want)))
            .min_by(|a, b| a.2.total_cmp(&b.2))
    });
    let (Some(start), Some(end)) = (start, end) else {
        return Err(not_made("nothing is beside the chain".into()));
    };
    if start.0 != end.0 {
        return Err(not_made("its ends are on two outlines".into()));
    }
    // The outline has the chain's side on its left: the chain's left is run
    // against its way.
    let along = &outline[start.0];
    let step = if offset_mm > 0. { along.len() - 1 } else { 1 };
    let mut points = vec![ends[0]];
    let mut i = (start.1 + step) % along.len();
    while i != end.1 && points.len() < along.len() {
        let p = at(&along[i]);
        // As near as the grid tells points apart it is an end itself.
        if ends.iter().all(|&end| apart(p, end) > 4. * grid) {
            points.push(p);
        }
        i = (i + step) % along.len();
    }
    points.push(ends[1]);
    let pairs = points.windows(2);
    Ok(pairs.map(|p| Stroke::line(p[0], p[1])).collect())
}

/// `path` as it was made, where it is the chain's offset.
fn measured(chain: &[Stroke], path: Vec<Stroke>, offset_mm: f64, guard_mm: f64) -> Made {
    let (distance, side) = (offset_mm.abs(), side(offset_mm));
    let refused = |why: String| NotMade { why, off: false };
    // The path runs from the start normal to the end normal.
    let (first, last) = (chain[0], chain[chain.len() - 1]);
    for (name, at, tangent, got) in [
        ("start", first.a, first.tangent(false), path[0].a),
        ("end", last.b, last.tangent(true), path[path.len() - 1].b),
    ] {
        let want = beside(at, tangent, offset_mm);
        if (got[0] - want[0]).hypot(got[1] - want[1]) > guard_mm {
            return Err(refused(format!(
                "the path offset {distance} mm to the {side} does not reach the {name} of the chain: another part of the chain is closer than the offset there; {UNREACHABLE}"
            )));
        }
    }
    let asked = Asked {
        offset: offset_mm,
        tolerance: guard_mm,
    };
    let reached = run::beside(chain, &path, asked).map_err(|miss| NotMade {
        why: format!(
            "the path offset {distance} mm to the {side} is not where it belongs, and was not used: {miss}"
        ),
        off: true,
    })?;
    if let Some(i) = reached.iter().position(|r| !r) {
        return Err(refused(format!(
            "segment {i} is not reached by the path offset {distance} mm to the {side}: the cutter does not fit there (a corner, notch or fold tighter than the offset); {UNREACHABLE}"
        )));
    }
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::super::offset::check::tests::{Random, sliced};
    use super::*;

    fn line(a: Point, b: Point) -> Stroke {
        Stroke::line(a, b)
    }

    #[test]
    fn convex_joint_is_rounded_and_concave_joint_trimmed() {
        // An L: east, then north. Left is the inside of the corner.
        let chain = [line([0., 0.], [10., 0.]), line([10., 0.], [10., 10.])];
        let inside = offset_open_chain(&chain, 2., 1e-7, 1e-5).unwrap();
        assert_eq!(inside.len(), 2);
        assert!(inside.iter().all(|s| s.arc.is_none()));
        let corner = inside[0].b;
        assert!((corner[0] - 8.).abs() < 1e-9 && (corner[1] - 2.).abs() < 1e-9);
        let outside = offset_open_chain(&chain, -2., 1e-7, 1e-5).unwrap();
        assert_eq!(outside.len(), 3);
        let (center, sweep) = outside[1].arc.expect("a join arc about the corner");
        assert!((center[0] - 10.).abs() < 1e-9 && center[1].abs() < 1e-9);
        assert!((sweep - PI / 2.).abs() < 1e-9, "{sweep}");
        assert_eq!(outside[0].a, [0., -2.]);
        let last = outside[2].b;
        assert!((last[0] - 12.).abs() < 1e-9 && (last[1] - 10.).abs() < 1e-9);
    }

    #[test]
    fn unreachable_geometry_is_refused() {
        // A concave arc no larger than the offset.
        let arc = Stroke {
            a: [0., 0.],
            b: [2., 2.],
            arc: Some(([0., 2.], PI / 2.)),
        };
        let chain = [line([-10., 0.], [0., 0.]), arc, line([2., 2.], [2., 12.])];
        let error = offset_open_chain(&chain, 3., 1e-7, 1e-5).unwrap_err();
        assert!(error.contains("segment 1: the arc of radius 2"), "{error}");
        assert!(offset_open_chain(&chain, 1., 1e-7, 1e-5).is_ok());
        assert!(offset_open_chain(&chain, -3., 1e-7, 1e-5).is_ok());
        // A notch narrower than the cutter: its floor cannot be reached.
        let notch = [
            line([0., 0.], [10., 0.]),
            line([10., 0.], [10., 5.]),
            line([10., 5.], [13., 5.]),
            line([13., 5.], [13., 0.]),
            line([13., 0.], [23., 0.]),
        ];
        let error = offset_open_chain(&notch, -2., 1e-7, 1e-5).unwrap_err();
        assert!(error.contains("not reached"), "{error}");
        assert!(offset_open_chain(&notch, 2., 1e-7, 1e-5).is_ok());
        // A chain folding back on itself.
        let fold = [line([0., 0.], [10., 0.]), line([10., 0.], [0., 1.])];
        assert!(offset_open_chain(&fold, 2., 1e-7, 1e-5).is_err());
    }
    /// The distance from `p` to the nearest place of the strokes.
    fn to(strokes: &[Stroke], p: Point) -> f64 {
        let ends = |s: &Stroke| {
            let [a, b] = [s.a, s.b].map(|q| (p[0] - q[0]).hypot(p[1] - q[1]));
            a.min(b)
        };
        let nearest = strokes.iter().map(|s| match arc_radius(s) {
            None => crate::geometry::point_segment_distance_sq(p, s.a, s.b).sqrt(),
            Some((c, r, sweep)) => {
                let angle = |q: Point| (q[1] - c[1]).atan2(q[0] - c[0]);
                let turned = ((angle(p) - angle(s.a)) * sweep.signum()).rem_euclid(2. * PI);
                if turned <= sweep.abs() {
                    ((p[0] - c[0]).hypot(p[1] - c[1]) - r).abs()
                } else {
                    ends(s)
                }
            }
        });
        nearest.fold(f64::INFINITY, f64::min)
    }
    /// The most a path is off: from its distance to the chain, and from the
    /// places at that distance from it which nothing of it is nearer to.
    fn off(chain: &[Stroke], path: &[Stroke], offset: f64) -> [f64; 2] {
        let places = |s: &Stroke| [0., 0.13, 0.31, 0.5, 0.77, 1.].map(|t| point_at(s, t));
        let mut most = [0f64; 2];
        for p in path.iter().flat_map(places) {
            most[0] = most[0].max((to(chain, p) - offset.abs()).abs());
        }
        for s in chain {
            for p in places(s) {
                let way = match s.arc {
                    None => s.tangent(false),
                    Some(_) => Stroke { a: p, ..*s }.tangent(false),
                };
                let x = beside(p, way, offset);
                if to(chain, x) >= offset.abs() - 1e-9 {
                    most[1] = most[1].max(to(path, x));
                }
            }
        }
        most
    }

    #[test]
    fn a_path_made_of_chords_is_the_offset_too() {
        // East, round to the left by three quarters of a turn, a sharp corner
        // to either side, and a wave of two arcs.
        let arc = |a: Point, c: Point, sweep: f64| {
            let s = Stroke {
                a,
                b: a,
                arc: Some((c, sweep)),
            };
            Stroke {
                b: point_at(&s, 1.),
                ..s
            }
        };
        let round = arc([10., 0.], [10., 9.], 1.5 * PI);
        let mut chain = vec![line([0., 0.], [10., 0.]), round];
        for by in [[-20., 0.], [0., 30.], [40., 10.]] {
            let at = chain[chain.len() - 1].b;
            chain.push(line(at, [at[0] + by[0], at[1] + by[1]]));
        }
        let at = chain[4].b;
        chain.push(arc(at, [at[0] + 6., at[1]], -PI / 2.));
        let at = chain[5].b;
        chain.push(arc(at, [at[0], at[1] + 7.], PI / 3.));
        for offset in [3., -3., 0.5, -0.5] {
            let guard = 1e-4;
            let made = by_chords(&polyline(&chain), &chain, offset, guard);
            let made = made.unwrap_or_else(|e| panic!("{offset}: {}", e.why));
            assert!(made.len() > 100 && made.iter().all(|s| s.arc.is_none()));
            let made = measured(&chain, made, offset, guard);
            let made = made.unwrap_or_else(|e| panic!("{offset}: {}", e.why));
            let arcs = offset_open_chain(&chain, offset, 1e-7, guard).unwrap();
            assert!(arcs.len() < 12, "{}", arcs.len());
            for path in [&made, &arcs] {
                let most = off(&chain, path, offset);
                assert!(most.into_iter().all(|m| m <= guard), "{offset}: {most:?}");
            }
        }
    }

    #[test]
    fn a_segment_missed_by_less_than_the_tolerance_is_reached() {
        // A corner with a bevel in it: at 2 from both sides the path is 2 from
        // a bevel of 4 - sqrt(8) too, and passes a smaller one farther off.
        for (short, reached) in [(0., true), (1e-5, true), (1.6e-5, false), (1e-3, false)] {
            let b = 4. - 8f64.sqrt() - short;
            let at = [10. + b, b];
            let chain = [
                line([0., 0.], [10., 0.]),
                line([10., 0.], at),
                line(at, [at[0], 10.]),
            ];
            let made = offset_open_chain(&chain, 2., 1e-7, 1e-5);
            assert_eq!(made.is_ok(), reached, "{short}: {made:?}");
            if let Err(why) = made {
                assert!(why.starts_with("segment 1 is not reached"), "{why}");
            }
        }
    }

    /// A line of facets as a sliced mesh or a file gives it, rounded to its
    /// decimals: waves, or a piece of a round outline.
    fn facets(r: &mut Random, case: usize) -> Vec<Stroke> {
        let points: Vec<Point> = if case.is_multiple_of(5) {
            let region = sliced(r, (case / 5) as i32);
            let all = &region.definition().components[0].outer.vertices;
            let n = all.len();
            let from = (r.next() * n as f64) as usize;
            let count = ((n as f64 * r.within(0.1, 0.95)) as usize).max(1);
            (0..=count)
                .map(|k| all[(from + k) % n])
                .map(|v| [v[0], v[1]])
                .collect()
        } else {
            let n = 10 + (r.next() * 1000.) as usize;
            let round = 10f64.powi(3 + (case / 5 % 4) as i32);
            let noise = [0., 1e-6, 1e-5, 1e-4][case / 5 % 4];
            let long = r.within(10., 150.);
            let waves: Vec<[f64; 3]> = (0..3)
                .map(|k| {
                    let k = f64::from(k + 1);
                    [
                        r.within(0., 6.) / k,
                        r.within(0.02, 0.4) * k,
                        r.within(0., 6.),
                    ]
                })
                .collect();
            let at = |x: f64| waves.iter().map(move |w| w[0] * (w[1] * x + w[2]).sin());
            (0..=n)
                .map(|i| long * i as f64 / n as f64)
                .map(|x| [x, at(x).sum()])
                .map(|p| p.map(|v| ((v + r.within(-1., 1.) * noise) * round).round() / round))
                .collect()
        };
        let mut strokes: Vec<_> = points.windows(2).map(|p| line(p[0], p[1])).collect();
        if r.next() < 0.5 {
            strokes.reverse();
            strokes = strokes.into_iter().map(Stroke::reversed).collect();
        }
        strokes
    }

    #[test]
    fn a_path_the_kernel_gets_wrong_is_made_again_and_right() {
        // Of 16152 paths beside such runs and drawn ones, 119 were wrong from
        // the kernel. 89 were refused though the cutter fits: the kernel gave
        // back the end of the path alone, up to 67 mm short, or pieces of it.
        // 30 had passed, with a step back on themselves that 17 places of each
        // stroke did not show.
        let (mut wrong, mut passed) = (0, 0);
        for case in [222, 952, 1030, 12045, 12715, 18510, 19735] {
            let seed = 0x9e37_79b9_7f4a_7c15u64.wrapping_mul(case as u64 + 1) | 1;
            let mut r = Random(seed);
            for _ in 0..8 {
                r.next();
            }
            let tolerance = [1e-5, 1e-5, 1e-4, 1e-3][case / 20 % 4];
            let (epsilon, guard) = (tolerance / 32., 16. * tolerance);
            let chain = facets(&mut r, case);
            let size = 10f64.powf(r.within(-1.5, 1.));
            let offset = if r.next() < 0.5 { size } else { -size };
            let first = by_arcs(&polyline(&chain), chain[0].a, offset, epsilon)
                .and_then(|path| measured(&chain, path, offset, guard));
            wrong += usize::from(first.is_err());
            let made = offset_open_chain(&chain, offset, epsilon, guard);
            let made = made.unwrap_or_else(|why| panic!("{case}: {why}"));
            let most = off(&chain, &made, offset);
            assert!(most.into_iter().all(|m| m <= guard), "{case}: {most:?}");
            passed += 1;
        }
        // Another host's sines round the runs otherwise in places.
        assert!(passed == 7 && wrong > 3, "{wrong} wrong at first");
    }
}
