//! Bevel cutting (#19): the kerf in three dimensions, corners, and the beam's
//! cut through tri-dexel stock. Every measure here is taken from the moves
//! themselves, by the definition of the beam (a cylinder about its axis),
//! sampled: nothing of the planner's own geometry is used.
use camlib::{
    dexel::{DexelModel, DexelStock, DexelStockSpec},
    kinematics::{Joints, Kinematics, PoseMove, RotaryJoint, Side},
    motion::*,
    planar::{Boundary, Component, PlanarRegion},
    stock::*,
    thermal::bevel::{BevelCutOperation, BevelCutPlan, CornerKind, CutFace, beam_sweep},
    tool::{Cutter, CutterShape, HolderSection, LeaningKerf, ToolAssembly},
};
use std::f64::consts::{PI, TAU};

const KERF: f64 = 1.5;
/// Half the default boundary_tolerance_mm of 0.01: what the beam keeps from
/// the finished face, square to it.
const KEPT: f64 = 0.005;
const COS30: f64 = 0.866_025_403_784_438_6;
const TAN30: f64 = 0.577_350_269_189_625_8;

fn torch() -> ToolAssembly {
    ToolAssembly {
        id: "torch".into(),
        cutter: Cutter {
            id: "nozzle".into(),
            name: String::new(),
            shape: CutterShape::BEAM,
            diameter_mm: KERF,
            cutting_length_mm: 1.,
            overall_length_mm: 40.,
            shank_diameter_mm: 4.,
            flutes: 1,
            center_cutting: true,
            material: String::new(),
            neck: None,
        },
        stickout_mm: 30.,
        gauge_length_mm: 60.,
        holders: vec![HolderSection {
            z_min_mm: 30.,
            z_max_mm: 60.,
            radius_min_mm: 8.,
            radius_max_mm: 8.,
        }],
    }
}
/// The torch with another kerf, and others where its beam leans.
fn head(kerf: f64, leaning: &[(f64, f64)]) -> ToolAssembly {
    let mut head = torch();
    head.cutter.diameter_mm = kerf;
    head.cutter.shape = CutterShape::Beam {
        leaning: leaning
            .iter()
            .map(|&(angle_deg, kerf_width_mm)| LeaningKerf {
                angle_deg,
                kerf_width_mm,
            })
            .collect(),
    };
    head
}
fn polygon(points: &[[f64; 2]]) -> Boundary {
    Boundary {
        vertices: points.iter().map(|p| [p[0], p[1], 0.]).collect(),
    }
}
fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Boundary {
    polygon(&[[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
}
fn circle(c: [f64; 2], r: f64) -> Boundary {
    Boundary {
        vertices: vec![[c[0] + r, c[1], 1.], [c[0] - r, c[1], 1.]],
    }
}
fn region(components: Vec<Component>) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: "parts".into(),
        boundary_error_mm: 0.,
        components,
        source: serde_json::Value::Null,
    }
}
fn part(outer: Boundary) -> PlanarRegion {
    region(vec![Component {
        outer,
        holes: vec![],
    }])
}
/// A sheet 10 mm thick, its bottom at Z0.
fn sheet(x: f64, y: f64) -> StockSpec {
    StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [0., 0., 0.],
        max_mm: [x, y, 10.],
        cell_size_mm: 2.,
        max_cells: 1 << 22,
    }
}
fn v30(drawn: &str) -> serde_json::Value {
    serde_json::json!([{
        "on": {"kind": "all"},
        "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": drawn, "feed_mm_min": 900.}
    }])
}
fn operation(parts: PlanarRegion, bevels: serde_json::Value, extra: serde_json::Value) -> BevelCutOperation {
    let mut value = serde_json::json!({
        "id": "bevel", "tool": "torch", "parts": parts, "bevels": bevels,
        "feed_mm_min": 1200., "cut_height_mm": 4., "pierce_height_mm": 6.,
        "travel_height_mm": 25., "plunge_mm_min": 500., "torch_clearance_mm": 1.,
        "pierce_delay_s": 0.5, "lead_in": {"length_mm": 4., "radius_mm": 3.},
        "lead_out": {"length_mm": 3., "radius_mm": 3.},
        "tolerance_mm": 1e-5, "work_offset": 1, "tool_number": 1, "length_register": 1
    });
    for (k, v) in extra.as_object().unwrap() {
        value[k] = v.clone();
    }
    serde_json::from_value(value).unwrap()
}

/// Every move and event of a cut, in order, and its plan. The stock only
/// counts the moves here.
fn run(
    op: BevelCutOperation,
    spec: &StockSpec,
    from: Vec3,
) -> Result<(Vec<Event>, BevelCutPlan), String> {
    run_with(&torch(), op, spec, from)
}
fn run_with(
    tool: &ToolAssembly,
    op: BevelCutOperation,
    spec: &StockSpec,
    from: Vec3,
) -> Result<(Vec<Event>, BevelCutPlan), String> {
    let never = || false;
    let prepared = tool.prepare().unwrap();
    let mut stock = Stock::new(spec.clone()).unwrap();
    let mut plan = BevelCutPlan::prepare(op, tool, spec, from, 1, &never)?;
    let mut events = plan.take_events();
    while let Some(motion) = plan.next_motion_with_stock(&stock, &never)? {
        let counted = Motion {
            kind: MoveKind::Rapid,
            feed_mm_min: None,
            curve: Curve::Line {
                start: [0., 0., 50.],
                end: [1., 0., 50.],
            },
            axis: AxisLaw::Fixed,
            ..motion.clone()
        };
        let delta = stock
            .preview_sweep(&prepared, &counted, 1., SweepOptions::default(), &never)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        events.push(Event::Motion { motion });
        events.extend(plan.take_events());
    }
    plan.finish_report(&never)?;
    Ok((events, plan))
}
fn moves(events: &[Event]) -> Vec<Motion> {
    events
        .iter()
        .filter_map(|e| match e {
            Event::Motion { motion } => Some(motion.clone()),
            _ => None,
        })
        .collect()
}
fn pose(m: &Motion) -> PoseMove {
    PoseMove::of(m, &WorkFrame::identity(), 1e-5, None).unwrap()
}
fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The point of the beam's surface at the angle `turn` round it that lies at
/// the height `z`: the circle of half a kerf about the axis, square to it,
/// then along the axis.
fn on_beam(tip: Vec3, axis: Vec3, turn: f64, z: f64) -> [f64; 2] {
    let helper = if axis[0].abs() < 0.6 {
        [1., 0., 0.]
    } else {
        [0., 1., 0.]
    };
    let k = dot(helper, axis);
    let e: Vec3 = std::array::from_fn(|i| helper[i] - k * axis[i]);
    let n = dot(e, e).sqrt();
    let e = e.map(|v| v / n);
    let f = [
        axis[1] * e[2] - axis[2] * e[1],
        axis[2] * e[0] - axis[0] * e[2],
        axis[0] * e[1] - axis[1] * e[0],
    ];
    let (s, c) = turn.sin_cos();
    let p: Vec3 = std::array::from_fn(|i| tip[i] + KERF / 2. * (c * e[i] + s * f[i]));
    let l = (p[2] - z) / axis[2];
    [p[0] - l * axis[0], p[1] - l * axis[1]]
}
/// Calls `f` for points all over the beam's surface within the sheet, over
/// all of a move.
fn over_beam(m: &Motion, steps: usize, turns: usize, heights: &[f64], mut f: impl FnMut([f64; 2], f64)) {
    let pose = pose(m);
    for i in 0..=steps {
        let p = pose.pose(i as f64 / steps as f64).unwrap();
        for k in 0..turns {
            for &z in heights {
                f(on_beam(p.tip, p.axis, TAU * k as f64 / turns as f64, z), z);
            }
        }
    }
}
const DEPTHS: [f64; 7] = [0., 1., 3., 5., 7., 9., 10.];

/// No fed move's beam is inside the part anywhere in the sheet: `inside`
/// says how deep a point is in the finished part at a height (negative
/// outside). Returns the least gap found.
fn never_inside(motions: &[Motion], inside: impl Fn([f64; 2], f64) -> f64) -> f64 {
    let mut deepest = f64::NEG_INFINITY;
    for m in motions.iter().filter(|m| !m.kind.is_rapid()) {
        over_beam(m, 24, 48, &DEPTHS, |p, z| {
            let d = inside(p, z);
            assert!(
                d <= 1e-9,
                "move {} ({:?}) is {d} mm inside the part at ({}, {}, {z})",
                m.id,
                m.kind,
                p[0],
                p[1]
            );
            deepest = deepest.max(d);
        });
    }
    -deepest
}
/// The moves join end to end, tip and axis, from and to an upright head.
fn joined(motions: &[Motion]) {
    let mut at: Option<(Vec3, Vec3)> = None;
    for m in motions {
        let p = pose(m);
        let (a, b) = (p.pose(0.).unwrap(), p.pose(1.).unwrap());
        if let Some((tip, axis)) = at {
            assert_eq!(a.tip, tip, "move {}", m.id);
            let off: f64 = (0..3).map(|k| (a.axis[k] - axis[k]).abs()).sum();
            assert!(off < 1e-9, "the beam jumps before move {} by {off}", m.id);
        } else {
            assert_eq!(a.axis, [0., 0., 1.]);
        }
        at = Some((b.tip, b.axis));
    }
    assert_eq!(at.unwrap().1, [0., 0., 1.]);
}

/// How deep a point is in a rectangle whose sides stand `o` outside
/// (30, 25)-(90, 65).
fn in_rect(p: [f64; 2], o: f64) -> f64 {
    (p[0] - 30. + o)
        .min(90. + o - p[0])
        .min(p[1] - 25. + o)
        .min(65. + o - p[1])
}

#[test]
fn a_v_bevel_on_a_rectangle_has_its_two_contours_s_tan_30_apart() {
    let op = operation(part(rect(30., 25., 90., 65.)), v30("top"), serde_json::json!({}));
    let (events, plan) = run(op, &sheet(120., 90.), [0., 0., 40.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    // Drawn at the top, 10 mm of plate: at the height z the part stands
    // (10 - z) tan 30 outside the drawing, 5.7735 mm at the bottom.
    never_inside(&motions, |p, z| in_rect(p, (10. - z) * TAN30));
    // Each side's cut, between its corners: how near the beam comes to the
    // part's side of the edge, and how far from it, at both faces.
    let sides: [(usize, f64, f64); 4] = [(1, 25., -1.), (0, 90., 1.), (1, 65., 1.), (0, 30., -1.)];
    for (across, line, out) in sides {
        let along = 1 - across;
        let mid = [60., 45.][along];
        for z in [0., 10.] {
            let mut seen = vec![];
            for m in motions.iter().filter(|m| m.kind == MoveKind::Cut) {
                let p = pose(m);
                let (a, b) = (p.pose(0.).unwrap(), p.pose(1.).unwrap());
                let run = b.tip[along] - a.tip[along];
                // A move along this side, past its middle.
                if run.abs() < 5.
                    || (b.tip[across] - a.tip[across]).abs() > 1e-6
                    || (a.tip[along] - mid) * (b.tip[along] - mid) > 0.
                    || (a.tip[across] - line).abs() > 12.
                {
                    continue;
                }
                // Tilted 30 degrees, straight across the edge, the nozzle
                // over the part.
                assert!((a.axis[2] - COS30).abs() < 1e-12);
                assert!(a.axis[along].abs() < 1e-12);
                assert!((a.axis[across] + 0.5 * out).abs() < 1e-12);
                let (mut near, mut far) = (f64::INFINITY, f64::NEG_INFINITY);
                over_beam(m, 4, 3600, &[z], |q, _| {
                    let d = (q[across] - line) * out;
                    near = near.min(d);
                    far = far.max(d);
                });
                seen.push((near, far));
            }
            assert!(!seen.is_empty(), "no cut along the side at {line}");
            // The finished edge at z = 0 is 10 tan 30 = 5.7735 mm outside
            // the one at z = 10; the beam keeps 0.005 mm square to it, which
            // is 0.005 / cos 30 across the edge; and the tilted cylinder is
            // 1.5 / cos 30 = 1.7321 mm wide there, at both faces.
            let edge = (10. - z) * TAN30 + KEPT / COS30;
            for (near, far) in seen {
                assert!((near - edge).abs() < 2e-6, "{near} is not {edge}");
                assert!((far - near - KERF / COS30).abs() < 4e-6, "{}", far - near);
            }
        }
    }
    let report = plan.report();
    assert_eq!((report.passes, report.pierces, report.kerf_crossings), (1, 1, 0));
    assert_eq!(report.faces.len(), 1);
    let face = &report.faces[0];
    assert_eq!((face.edges, face.pass, face.face), (4, 0, CutFace::Top));
    // The cutting data is for 10 / cos 30 = 11.547 mm of plate.
    assert!((face.beam_through_mm - 11.547_005).abs() < 1e-6);
    // The axis: half a kerf and the allowance, over cos 30, off the edge.
    assert!((face.path_offset_top_mm - 0.755 / COS30).abs() < 1e-12);
    assert!((face.path_offset_bottom_mm - 0.755 / COS30 - 10. * TAN30).abs() < 1e-12);
    // Four corners, each turned in a loop; the pass began on an edge.
    assert_eq!(report.corners.len(), 4);
    assert!(report.corners.iter().all(|c| c.kind == CornerKind::Loop));
    // A nozzle 4 mm across its face at 4 mm along the beam: its low side is
    // 4 cos 30 - 2 sin 30 = 2.4641 mm above the sheet.
    assert!((report.torch_gap_mm - 2.464_101).abs() < 1e-5);
}

#[test]
fn the_beam_is_never_inside_the_part_on_a_corner_loop() {
    // Outside corners of 90, 45, 125 and 100 degrees.
    let shape = [[30., 30.], [95., 30.], [60., 65.], [30., 60.]];
    for drawn in ["top", "bottom"] {
        let op = operation(part(polygon(&shape)), v30(drawn), serde_json::json!({}));
        let (events, plan) = run(op, &sheet(150., 130.), [0., 0., 40.]).unwrap();
        let motions = moves(&events);
        joined(&motions);
        // The part at a height, as the half planes of its four sides moved
        // out by (10 - z) tan 30 (drawn at the top) or in by z tan 30.
        let inside = |p: [f64; 2], z: f64| {
            let o = if drawn == "top" { (10. - z) * TAN30 } else { -z * TAN30 };
            (0..4)
                .map(|k| {
                    let (a, b) = (shape[k], shape[(k + 1) % 4]);
                    let d = [b[0] - a[0], b[1] - a[1]];
                    let n = d[0].hypot(d[1]);
                    // Counter-clockwise: the part is on the left.
                    (d[0] * (p[1] - a[1]) - d[1] * (p[0] - a[0])) / n + o
                })
                .fold(f64::INFINITY, f64::min)
        };
        never_inside(&motions, inside);
        assert_eq!(plan.report().corners.len(), 4);
        // The nozzle, 7.8 mm over the part from where the beam leaves the
        // sheet, has to cross from one side of a corner to the other: 11 to
        // 15 mm, and the loop is not much more.
        for c in &plan.report().corners {
            assert!(c.kind == CornerKind::Loop && c.length_mm < 60., "{c:?}");
        }
    }
}

/// How often the second firing's beam runs across the path of the first, at
/// the face of the sheet where it does so more often: both paths from the
/// moves, in short lines, every pair solved for where the two meet.
fn crossings(events: &[Event]) -> usize {
    let mut fired: Vec<Vec<Motion>> = vec![];
    let mut on = false;
    for e in events {
        match e {
            Event::Beam { power_percent } => {
                on = *power_percent > 0.;
                if on {
                    fired.push(vec![]);
                }
            }
            Event::Motion { motion } if on && motion.kind != MoveKind::Plunge => {
                fired.last_mut().unwrap().push(motion.clone());
            }
            _ => {}
        }
    }
    assert_eq!(fired.len(), 2);
    let path = |moves: &[Motion], z: f64| -> Vec<[f64; 2]> {
        let mut out: Vec<[f64; 2]> = moves
            .iter()
            .flat_map(|m| (0..40_i32).map(move |k| foot(m, f64::from(k) / 40., z)))
            .collect();
        out.push(foot(moves.last().unwrap(), 1., z));
        out
    };
    let cross = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
    let count = |z: f64| {
        let (first, second) = (path(&fired[0], z), path(&fired[1], z));
        let mut found = 0;
        for a in first.windows(2) {
            for b in second.windows(2) {
                let r = [a[1][0] - a[0][0], a[1][1] - a[0][1]];
                let s = [b[1][0] - b[0][0], b[1][1] - b[0][1]];
                let d = [b[0][0] - a[0][0], b[0][1] - a[0][1]];
                let det = cross(r, s);
                let (u, v) = (cross(d, s) / det, cross(d, r) / det);
                found += usize::from(
                    det.abs() > 1e-14 && (0. ..1.).contains(&u) && (0. ..1.).contains(&v),
                );
            }
        }
        found
    };
    count(0.).max(count(10.))
}

#[test]
fn a_y_bevel_keeps_its_land() {
    let bevels = serde_json::json!([{
        "on": {"kind": "outlines"},
        "bevel": {"shape": {"kind": "y_top", "angle_deg": 30., "land_mm": 3.}, "drawn": "land", "feed_mm_min": 900.}
    }]);
    let shape = || part(rect(30., 25., 90., 65.));
    // The order of the two passes is the caller's to say.
    let refused = run(
        operation(shape(), bevels.clone(), serde_json::json!({})),
        &sheet(120., 90.),
        [0., 0., 40.],
    )
    .err()
    .unwrap();
    assert!(refused.contains("pass_order") && refused.contains("land, top"), "{refused}");
    for order in [["land", "top"], ["top", "land"]] {
        let op = operation(shape(), bevels.clone(), serde_json::json!({"pass_order": order}));
        let (events, plan) = run(op, &sheet(120., 90.), [0., 0., 40.]).unwrap();
        let motions = moves(&events);
        joined(&motions);
        // The part: straight up to 3 mm, then in by tan 30 for each mm.
        never_inside(&motions, |p, z| in_rect(p, -(z - 3.).max(0.) * TAN30));
        assert_eq!((plan.report().passes, plan.report().pierces), (2, 2));
        // The land's beam runs 0.755 mm outside the drawing, the bevel's at
        // the top 7 tan 30 - 0.755 / cos 30 = 3.170 mm inside it, and both on
        // past a corner by 3 tan 30 + 0.0058 = 1.738 mm, the land's rolling
        // round it at 0.755 mm instead. So at the top the bevel's path leaves
        // over the land's beyond each corner and comes back over it: twice a
        // corner, whichever is cut first.
        let crossed = plan.report().kerf_crossings;
        assert_eq!(crossed, crossings(&events));
        assert!(crossed >= 8, "{crossed}");
        // Where the two cuts' faces cross, on the side at y = 25: the least
        // distance of each pass's beam from it at the bottom and at the top.
        let reach = |tilted: bool, z: f64| {
            let mut near = f64::INFINITY;
            for m in motions.iter().filter(|m| m.kind == MoveKind::Cut) {
                let a = pose(m).pose(0.5).unwrap();
                if (a.axis[2] < 0.99) != tilted || a.tip[1] > 45. || (a.tip[0] - 60.).abs() > 20. {
                    continue;
                }
                over_beam(m, 2, 3600, &[z], |q, _| near = near.min(25. - q[1]));
            }
            near
        };
        let land = reach(false, 0.);
        assert!((land - reach(false, 10.)).abs() < 1e-9);
        let (low, high) = (reach(true, 0.), reach(true, 10.));
        // The bevel's line runs from `low` to `high` over 10 mm.
        assert!(((low - high) / 10. - TAN30).abs() < 1e-6);
        let height = (low - land) / ((low - high) / 10.);
        // The allowance shifts the corner by (0.005 / cos 30 - 0.005) /
        // tan 30 = 0.00134 mm: the land is 3 mm to within that.
        let shift = (KEPT / COS30 - KEPT) / TAN30;
        assert!((height - 3. - shift).abs() < 1e-5, "land {height}");
    }
}

/// The first fed move of the second firing.
fn second_start(events: &[Event]) -> Motion {
    let mut fired = 0;
    for e in events {
        match e {
            Event::Beam { power_percent } if *power_percent > 0. => fired += 1,
            Event::Motion { motion } if fired == 2 => return motion.clone(),
            _ => {}
        }
    }
    panic!("fired {fired} times");
}
fn y_top(angle_deg: f64) -> serde_json::Value {
    serde_json::json!([{
        "on": {"kind": "outlines"},
        "bevel": {"shape": {"kind": "y_top", "angle_deg": angle_deg, "land_mm": 3.},
                  "drawn": "land", "feed_mm_min": 900.}
    }])
}
/// Leads of 1 mm: enough for the first pass of an edge, and over its kerf for
/// the second.
fn short_leads() -> serde_json::Value {
    serde_json::json!({
        "pass_order": ["land", "top"], "pierce_clearance_mm": 0.2,
        "lead_in": {"length_mm": 0., "radius_mm": 1.}, "lead_out": {"length_mm": 0., "radius_mm": 0.}
    })
}

#[test]
fn a_later_pass_is_pierced_beyond_the_kerf_of_the_first() {
    // A disc has no corner to come in by. Its land is cut 20.755 mm from the
    // middle. The bevel at 35 degrees, tan 0.700208, cos 0.819152, runs
    // 0.755 / cos = 0.92169 mm off a face that is 7 tan = 4.90145 mm inside the
    // drawing at the top: 3.97976 mm inside, and 10 tan further out at the
    // bottom.
    let op = operation(part(circle([60., 50.], 20.)), y_top(35.), short_leads());
    let (events, plan) = run(op, &sheet(120., 100.), [0., 0., 40.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    let from = |p: [f64; 2]| (p[0] - 60.).hypot(p[1] - 50.);
    never_inside(&motions, |p, z| 20. - (z - 3.).max(0.) * 0.700_207_538 - from(p));
    let report = plan.report();
    // In over the land's kerf once, and no lead-out: 1 crossing.
    assert_eq!((report.passes, report.pierces, report.kerf_crossings), (2, 2, 1));
    assert_eq!(crossings(&events), 1);
    // The lengths tried are 1.5, 2.1, 2.94, 4.116 and 5.762 mm. With the
    // radius of 1 the pierce stands at the top 4.116 + 1 - 3.980 - 0.755 =
    // 0.381 mm outside the land's axis with the fourth, too near, and 2.028 mm
    // with the fifth.
    let said: Vec<_> = report
        .diagnostics
        .iter()
        .filter(|d| d.contains("pass 2") && d.contains("beyond the kerfs already cut"))
        .collect();
    assert_eq!(said.len(), 1, "{:?}", report.diagnostics);
    assert!(said[0].contains("5.762 mm straight and 1.000 mm radius"), "{}", said[0]);
    // Whole plate: the two axes, of beams 1.5 mm wide, are that far apart at
    // every depth.
    let start = second_start(&events);
    for z in [0., 5., 10.] {
        let out = from(foot(&start, 0., z)) - 20.755;
        assert!(out >= 1.5, "{out} mm from the first kerf at {z}");
    }
}

#[test]
fn a_later_pass_may_come_in_past_a_corner() {
    // On a rectangle the given lead of 1 mm does without more. The bevel's face
    // carried on to the sheet's bottom stands 3 tan 30 = 1.7321 mm outside the
    // drawing, so the pass begins 1.7321 + 0.0058 = 1.7378 mm before the corner
    // in line with its edge, in the scrap, and is pierced 1 mm before that:
    // 2.7378 mm from the corner, where the land's axis, which rolls round it at
    // 0.755 mm, is 1.9828 mm away. The kerfs are 1.5 mm wide: whole plate.
    let op = operation(part(rect(30., 25., 90., 65.)), y_top(30.), short_leads());
    let (events, plan) = run(op, &sheet(120., 90.), [0., 0., 40.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    never_inside(&motions, |p, z| in_rect(p, -(z - 3.).max(0.) * TAN30));
    let report = plan.report();
    assert_eq!((report.passes, report.pierces), (2, 2));
    assert!(
        !report.diagnostics.iter().any(|d| d.contains("beyond the kerfs already cut")),
        "{:?}",
        report.diagnostics
    );
    let start = second_start(&events);
    let out = |z: f64| {
        let p = foot(&start, 0., z);
        let past = [(30. - p[0]).max(p[0] - 90.).max(0.), (25. - p[1]).max(p[1] - 65.).max(0.)];
        past[0].hypot(past[1]) - 0.755
    };
    assert!((out(10.) - 1.982_8).abs() < 1e-3, "{}", out(10.));
    for z in [0., 5., 10.] {
        assert!(out(z) >= 1.5, "{} mm from the first kerf at {z}", out(z));
    }
    // It still runs over the land's kerf: on the cut itself on the way in and
    // on the way out at that corner, and twice or more at each of the other
    // three.
    assert_eq!(report.kerf_crossings, crossings(&events));
    assert!(report.kerf_crossings >= 8, "{}", report.kerf_crossings);
}

#[test]
fn a_bevelled_round_hole_has_its_two_diameters() {
    // A 24 mm hole at the bottom, countersunk 30 degrees through 10 mm: 24 +
    // 2 * 10 tan 30 = 35.547 mm across at the top.
    let parts = region(vec![Component {
        outer: rect(20., 20., 100., 80.),
        holes: vec![circle([60., 50.], 12.)],
    }]);
    let bevels = serde_json::json!([{
        "on": {"kind": "holes"},
        "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": "bottom", "feed_mm_min": 900.}
    }]);
    let op = operation(parts, bevels, serde_json::json!({"overcut_mm": 1.}));
    let (events, plan) = run(op, &sheet(120., 100.), [0., 0., 40.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    // The hole first, then the straight outline.
    assert_eq!(plan.report().order, vec![(0, Some(0)), (0, None)]);
    let from = |p: [f64; 2]| (p[0] - 60.).hypot(p[1] - 50.);
    never_inside(&motions, |p, z| {
        let hole = from(p) - (12. + z * TAN30);
        hole.min(p[0] - 20.).min(100. - p[0]).min(p[1] - 20.).min(80. - p[1])
    });
    for z in [0., 10.] {
        // The furthest the beam reaches from the centre, in each of 36
        // directions: the hole's wall, less the allowance across the edge,
        // less at most a quarter of it for the nozzle's chords.
        let mut reach = [0_f64; 36];
        for m in motions.iter().filter(|m| m.kind == MoveKind::Cut) {
            over_beam(m, 12, 360, &[z], |p, _| {
                if from(p) < 25. {
                    let way = (p[1] - 50.).atan2(p[0] - 60.).rem_euclid(TAU);
                    let k = (way / TAU * 36.) as usize % 36;
                    reach[k] = reach[k].max(from(p));
                }
            });
        }
        let wall = 12. + z * TAN30;
        for r in reach {
            assert!(r <= wall - KEPT * 0.5, "{r} reaches past {wall}");
            assert!(r >= wall - KEPT / COS30 - KEPT * 0.25 - 2e-3, "{r} stops short of {wall}");
        }
    }
    // One closed cut, tilted 30 degrees all the way round, no corner.
    assert!(plan.report().corners.is_empty());
    let face = plan.report().faces.iter().find(|f| f.hole == Some(0)).unwrap();
    assert_eq!((face.edges, face.face), (1, CutFace::Top));
    // Toward the centre from the drawn edge: 0.755 / cos 30 at the bottom,
    // and 10 tan 30 less at the top.
    assert!((face.path_offset_bottom_mm - 0.755 / COS30).abs() < 1e-12);
    assert!((face.path_offset_top_mm - 0.755 / COS30 + 10. * TAN30).abs() < 1e-12);
}

#[test]
fn an_inside_corner_is_leant_into_and_an_arc_runs_on() {
    // An L with a rounded outside corner: its one inside corner at (50, 50).
    let mut outer = polygon(&[
        [30., 30.],
        [80., 30.],
        [90., 40.],
        [90., 50.],
        [50., 50.],
        [50., 90.],
        [30., 90.],
    ]);
    // A quarter turn about (80, 40), radius 10: bulge tan(90 / 4).
    outer.vertices[1][2] = (PI / 8.).tan();
    let op = operation(part(outer), v30("top"), serde_json::json!({}));
    let (events, plan) = run(op, &sheet(130., 130.), [0., 0., 40.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    never_inside(&motions, |p, z| {
        let o = (10. - z) * TAN30;
        let boxed = |x0: f64, y0: f64, x1: f64, y1: f64| {
            (p[0] - x0 + o).min(x1 + o - p[0]).min(p[1] - y0 + o).min(y1 + o - p[1])
        };
        // Both arms, each moved out: where they overlap is the L moved out.
        let mut wide = boxed(30., 30., 90., 50.);
        if p[0] > 80. && p[1] < 40. {
            wide = wide.min(10. + o - (p[0] - 80.).hypot(p[1] - 40.));
        }
        wide.max(boxed(30., 30., 50., 90.))
    });
    let leant: Vec<_> = plan
        .report()
        .corners
        .iter()
        .filter(|c| c.kind == CornerKind::Leant)
        .collect();
    assert_eq!(leant.len(), 1);
    // The two faces meet in a line that leans tan 30 both ways: its angle is
    // atan(sqrt(2) tan 30) = 39.2315 degrees.
    assert!((leant[0].angle_deg - 39.231_52).abs() < 1e-4, "{}", leant[0].angle_deg);
    let at = leant[0].at_mm;
    assert!((at[0] - 50.).hypot(at[1] - 50.) < 1e-9);
    // The four sharp outside corners are looped; the rounded one's two ends
    // are run through.
    assert_eq!(
        plan.report().corners.iter().filter(|c| c.kind == CornerKind::Loop).count(),
        4
    );
    // At the corner the beam comes to both faces along its whole length:
    // half a kerf and the allowance from each, at the top and the bottom.
    for z in [0., 10.] {
        let line = 50. + (10. - z) * TAN30;
        let (mut x, mut y) = (f64::INFINITY, f64::INFINITY);
        for m in motions.iter().filter(|m| m.kind == MoveKind::Cut) {
            over_beam(m, 12, 720, &[z], |p, _| {
                if p[0] > line && p[1] > line && p[0] < line + 4. && p[1] < line + 4. {
                    x = x.min(p[0] - line);
                    y = y.min(p[1] - line);
                }
            });
        }
        assert!(x < 2. * KEPT && y < 2. * KEPT, "{x} {y} at {z}");
    }
}

#[test]
fn a_curve_drawn_as_short_lines_is_rolled_round() {
    // 72 sides of 5 degrees, 20 mm from the middle, V drawn at the bottom:
    // the top is 5.77 mm smaller, so rolling round a corner clears it.
    let at = |k: usize| {
        let a = TAU * k as f64 / 72.;
        let r = 20. / (PI / 72.).cos();
        [60. + r * a.cos(), 60. + r * a.sin()]
    };
    let points: Vec<[f64; 2]> = (0..72).map(at).collect();
    let op = operation(part(polygon(&points)), v30("bottom"), serde_json::json!({}));
    let (events, plan) = run(op, &sheet(120., 120.), [0., 0., 40.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    let sides: Vec<(f64, f64)> = (0..72)
        .map(|k| (TAU * (k as f64 + 0.5) / 72.).sin_cos())
        .collect();
    never_inside(&motions, |p, z| {
        sides
            .iter()
            .map(|(sin, cos)| 20. - z * TAN30 - (p[0] - 60.) * cos - (p[1] - 60.) * sin)
            .fold(f64::INFINITY, f64::min)
    });
    let corners = &plan.report().corners;
    assert_eq!(corners.len(), 72);
    assert!(corners.iter().all(|c| c.kind == CornerKind::Rolled));
}

/// A bevelled plate with two plates standing 0.9 mm off both its top corners
/// at the sheet's bottom: 0.9 sqrt 2 = 1.27 mm of scrap across the corner,
/// less than the 1.5 mm kerf, so no beam can turn there; and too little
/// sheet to go round them.
fn hemmed_in(extra: serde_json::Value) -> Result<(Vec<Event>, BevelCutPlan), String> {
    let o = 10. * TAN30 + 0.9;
    let plate = |x0: f64, y0: f64, x1: f64, y1: f64| Component {
        outer: rect(x0, y0, x1, y1),
        holes: vec![],
    };
    let parts = region(vec![
        plate(40., 30., 80., 60.),
        plate(80. + o, 60. + o, 100., 80.),
        plate(20., 60. + o, 40. - o, 80.),
    ]);
    let bevels = serde_json::json!([{
        "on": {"kind": "loop", "part": 0},
        "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": "top", "feed_mm_min": 900.}
    }]);
    let mut spec = sheet(105., 85.);
    spec.min_mm[0] = 15.;
    run(operation(parts, bevels, extra), &spec, [60., 45., 40.])
}

#[test]
fn a_corner_with_no_room_is_refused_by_name_or_pierced_again() {
    let refused = hemmed_in(serde_json::json!({})).err().unwrap();
    assert!(refused.contains("part 0 outline"), "{refused}");
    assert!(
        refused.contains("(40.000, 60.000)") || refused.contains("(80.000, 60.000)"),
        "{refused}"
    );
    assert!(refused.contains("no room to turn") && refused.contains("repierce_corners"), "{refused}");
    // Allowed to pierce again, the bevelled plate is cut; what then has no
    // room is a neighbour, whose own corner has the plate's open kerf beside
    // it.
    let next = hemmed_in(serde_json::json!({"repierce_corners": true, "pierce_clearance_mm": 0.1}))
        .err()
        .unwrap();
    assert!(!next.contains("part 0 outline"), "{next}");
    assert!(next.contains("part 1 outline") || next.contains("part 2 outline"), "{next}");
}

#[test]
fn a_change_of_bevel_along_an_edge_steps_without_gouging_either() {
    // A stadium: its straight sides V, its round ends straight. The faces
    // step where they meet.
    let mut outer = polygon(&[[40., 30.], [80., 30.], [80., 60.], [40., 60.]]);
    outer.vertices[1][2] = 1.;
    outer.vertices[3][2] = 1.;
    let bevels = serde_json::json!([{
        "on": {"kind": "edges", "points_mm": [[60., 30.], [60., 60.]]},
        "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": "top", "feed_mm_min": 900.}
    }]);
    let op = operation(part(outer), bevels, serde_json::json!({}));
    let (events, plan) = run(op, &sheet(120., 90.), [0., 0., 40.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    never_inside(&motions, |p, z| {
        let o = (10. - z) * TAN30;
        let middle = (p[0] - 40.).min(80. - p[0]).min(p[1] - 30. + o).min(60. + o - p[1]);
        let end = |x: f64| 15. - (p[0] - x).hypot(p[1] - 45.);
        middle.max(end(40.)).max(end(80.))
    });
    assert_eq!(plan.report().corners.len(), 4);
    // Straight on the ends, 30 degrees on the sides.
    let faces = &plan.report().faces;
    assert_eq!(faces.len(), 2);
    assert!(faces.iter().any(|f| f.angle_deg == 0. && f.feed_mm_min == 1200.));
    assert!(faces.iter().any(|f| (f.angle_deg - 30.).abs() < 1e-9 && f.feed_mm_min == 900.));
}

#[test]
fn a_k_bevel_is_three_passes_and_a_hole_asks_what_its_slug_does() {
    let parts = || {
        region(vec![Component {
            outer: rect(20., 20., 110., 100.),
            holes: vec![circle([65., 60.], 20.)],
        }])
    };
    let k = serde_json::json!([{
        "on": {"kind": "holes"},
        "bevel": {"shape": {"kind": "k", "top_angle_deg": 30., "bottom_angle_deg": 45.,
                            "top_depth_mm": 4., "land_mm": 2.},
                  "drawn": "land", "feed_mm_min": 700.}
    }]);
    let order = serde_json::json!({"pass_order": ["top", "bottom", "land"]});
    let refused = run(operation(parts(), k.clone(), order.clone()), &sheet(130., 120.), [0., 0., 40.])
        .err()
        .unwrap();
    assert!(refused.contains("hole 0") && refused.contains("slug"), "{refused}");
    for (slug, starts) in [("stays", 0), ("falls", 2)] {
        let mut extra = order.clone();
        extra["slug"] = slug.into();
        let (events, plan) =
            run(operation(parts(), k.clone(), extra), &sheet(130., 120.), [0., 0., 40.]).unwrap();
        let motions = moves(&events);
        joined(&motions);
        // The hole's wall: 20 mm from the middle over the land (4 to 6 mm
        // up), wider above by tan 30 and below by tan 45 = 1 for each mm.
        never_inside(&motions, |p, z| {
            let wall = 20. + (z - 6.).max(0.) * TAN30 + (4. - z).max(0.);
            let hole = (p[0] - 65.).hypot(p[1] - 60.) - wall;
            hole.min(p[0] - 20.).min(110. - p[0]).min(p[1] - 20.).min(100. - p[1])
        });
        let report = plan.report();
        // Three passes of the hole and one of the outline.
        assert_eq!((report.passes, report.open_starts, report.pierces), (4, starts, 4 - starts));
        let open = events.iter().filter(|e| matches!(e, Event::BeamStart { .. })).count();
        assert_eq!(open, starts);
        // The steepest beam goes through 10 / cos 45 = 14.142 mm.
        assert!((report.max_beam_through_mm - 14.142_136).abs() < 1e-5);
    }
}

#[test]
fn a_tilted_nozzle_too_near_the_sheet_is_refused_with_the_height_it_needs() {
    // 1.5 mm along the beam at 30 degrees: 1.5 cos 30 - 2 sin 30 = 0.299 mm.
    let extra = serde_json::json!({"cut_height_mm": 1.5});
    let op = operation(part(rect(30., 25., 90., 65.)), v30("top"), extra);
    let refused = run(op, &sheet(120., 90.), [0., 0., 40.]).err().unwrap();
    assert!(refused.contains("0.299 mm") && refused.contains("cut_height_mm"), "{refused}");
    // (1 - 0.29904) / cos 30 = 0.809 mm more clears it.
    assert!(refused.contains("0.809 mm"), "{refused}");
}

#[test]
fn a_bevel_that_leaves_nothing_of_the_part_is_refused() {
    // 10 mm wide at the bottom, cut back 5.77 mm on both sides at the top.
    let op = operation(part(rect(30., 25., 90., 35.)), v30("bottom"), serde_json::json!({}));
    let refused = run(op, &sheet(120., 90.), [0., 0., 40.]).err().unwrap();
    // 5 / tan 30 = 8.660 mm up, the two sides meet.
    assert!(refused.contains("part 0 outline") && refused.contains("8.660 mm"), "{refused}");
}

#[test]
fn events_fire_the_beam_only_over_cuts_and_hold_height_control_off_a_tilt() {
    let extra = serde_json::json!({"height_control": "straight"});
    let bevels = serde_json::json!([{
        "on": {"kind": "edges", "points_mm": [[60., 25.]]},
        "bevel": {"shape": {"kind": "a", "angle_deg": 30.}, "drawn": "top", "feed_mm_min": 900.}
    }]);
    let op = operation(part(rect(30., 25., 90., 65.)), bevels, extra);
    let (events, _) = run(op, &sheet(120., 90.), [0., 0., 40.]).unwrap();
    let (mut beam, mut control, mut controlled) = (false, false, 0);
    for e in &events {
        match e {
            Event::Beam { power_percent } => {
                assert!(!control);
                beam = *power_percent > 0.;
            }
            Event::HeightControl { on } => control = *on,
            Event::Motion { motion } => {
                assert_eq!(beam, !motion.kind.is_rapid(), "move {}", motion.id);
                let p = pose(motion);
                if control {
                    controlled += 1;
                    assert!(p.pose(0.).unwrap().axis[2] == 1. && p.pose(1.).unwrap().axis[2] == 1.);
                    assert_eq!(motion.kind, MoveKind::Cut);
                }
            }
            _ => {}
        }
    }
    assert!(!beam && controlled >= 3);
}

#[test]
fn a_fork_head_reaches_every_planned_pose_and_runs_back_to_it() {
    // A rotator about the vertical and a tilt about Y, their axes meeting
    // 200 mm above the gauge point.
    let joint = |word: &str, axis: Vec3, travel: Option<[f64; 2]>| RotaryJoint {
        word: word.into(),
        side: Side::Head,
        axis,
        point_mm: [0., 0., 200.],
        travel_rad: travel,
        wraps: travel.is_none(),
        max_rate_rad_s: 1.,
        max_acceleration_rad_s2: None,
    };
    let head = Kinematics {
        joints: vec![
            joint("C", [0., 0., 1.], None),
            joint("B", [0., 1., 0.], Some([-1., 1.])),
        ],
        tool_axis: [0., 0., 1.],
        gauge_mm: [0.; 3],
        part_to_machine: WorkFrame::identity(),
        prefer: None,
    }
    .prepare()
    .unwrap();
    let op = operation(part(rect(30., 25., 90., 65.)), v30("top"), serde_json::json!({}));
    let (events, _) = run(op, &sheet(120., 90.), [0., 0., 40.]).unwrap();
    let mut rotary = [0.; 2];
    for m in moves(&events) {
        let planned = pose(&m).pose(1.).unwrap();
        let found = head.reach_axis(planned.axis, rotary).unwrap();
        rotary = found.first().expect("a pose out of the head's reach").rotary_rad;
        // The tilt is 0, 30 degrees or on the way between.
        assert!(rotary[1].abs() < 30.001_f64.to_radians());
        let linear_mm = head.linear(planned.tip, &rotary, 60.);
        let back = head.forward(
            &Joints {
                linear_mm,
                rotary_rad: rotary,
            },
            60.,
        );
        for k in 0..3 {
            assert!((back.tip[k] - planned.tip[k]).abs() < 1e-9);
            assert!((back.axis[k] - planned.axis[k]).abs() < 1e-8);
        }
    }
}

#[test]
fn the_simulated_edge_has_its_bevel_at_the_top_and_the_bottom() {
    // #19's acceptance on the stock itself: a rectangle small enough for a
    // fine grid, 30 x 24 mm in a 62 x 56 mm sheet, V at 30 degrees.
    const CELL: f64 = 0.5;
    let never = || false;
    let spec = DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm: [0., 0., 0.],
        max_mm: [62., 56., 10.],
        cell_size_mm: CELL,
        max_rays: 1 << 24,
        max_intervals: 1 << 26,
            blank: None,
    };
    let tool = torch();
    let prepared = tool.prepare().unwrap();
    let extra = serde_json::json!({
        "lead_in": {"length_mm": 1., "radius_mm": 2.}, "lead_out": {"length_mm": 0., "radius_mm": 0.},
        "pierce_clearance_mm": 0.5
    });
    let op = operation(part(rect(16., 16., 46., 40.)), v30("top"), extra);
    let mut stock = DexelStock::new(spec.clone()).unwrap();
    let view = spec.view_spec().unwrap();
    let mut plan = BevelCutPlan::prepare(op, &tool, &view, [0., 0., 40.], 1, &never).unwrap();
    while let Some(m) = plan.next_motion_with_stock(stock.view(), &never).unwrap() {
        let delta = beam_sweep(
            &stock,
            &prepared,
            &m,
            &pose(&m),
            1.,
            SweepOptions::default(),
            &never,
        )
        .unwrap();
        stock.apply_delta(&delta).unwrap();
    }
    // Rays along X through the middle of the part, one for each half
    // millimetre of height: the part's own stretch, between the two kerfs.
    let cells = stock.grid().cells;
    let mut checked = 0;
    for (index, ray) in stock.rays(0).iter().enumerate() {
        let [y, z] = stock.ray_center(0, index);
        if (y - 28.).abs() > CELL {
            continue;
        }
        checked += 1;
        let middle = |spans: &[[f64; 2]]| {
            spans
                .iter()
                .copied()
                .find(|s| s[0] < 31. && s[1] > 31.)
                .unwrap_or_else(|| panic!("no plate at the middle, z {z}"))
        };
        let (sure, may) = (middle(ray.certain.as_slice()), middle(ray.possible.as_slice()));
        let o = (10. - z) * TAN30 + KEPT / COS30;
        for (edge, sign) in [(16. - o, -1.), (46. + o, 1.)] {
            let k = usize::from(sign > 0.);
            // Material for certain within the true edge, material perhaps
            // outside it, and neither further off than the bevel moves over
            // the ray's own height (tan 30 of a cell) and the sweep's
            // tolerances.
            assert!((sure[k] - edge) * sign <= 1e-6, "z {z}: {} past {edge}", sure[k]);
            assert!((may[k] - edge) * sign >= -1e-6, "z {z}: {} within {edge}", may[k]);
            assert!((sure[k] - edge).abs() < 0.5, "z {z}: {} far from {edge}", sure[k]);
            assert!((may[k] - edge).abs() < 0.5, "z {z}: {} far from {edge}", may[k]);
        }
    }
    assert_eq!(checked, 2 * cells[2]);
}

#[test]
fn a_turn_that_comes_back_to_the_vertical_ends_on_it() {
    // From every lean and side, and only there: a tilt of a millionth of a
    // degree is still one.
    for k in 0..72 {
        for tilt in [1e-3, 0.2, PI / 6., PI / 4., 1.2_f64] {
            let (s, c) = (TAU * f64::from(k) / 72.).sin_cos();
            let from = [tilt.sin() * c, tilt.sin() * s, tilt.cos()];
            let axis = camlib::kinematics::turn_between(from, [0., 0., 1.]).unwrap();
            let up = pose(&Motion {
                id: 1,
                operation: "o".into(),
                tool: "t".into(),
                kind: MoveKind::Cut,
                curve: Curve::Line {
                    start: [0., 0., 5.],
                    end: [3., 0., 5.],
                },
                feed_mm_min: Some(100.),
                axis,
            });
            assert_eq!(up.pose(1.).unwrap().axis, [0., 0., 1.], "{k} {tilt}");
            let near = up.pose(1. - 1e-8 / tilt).unwrap().axis;
            assert!((near[0].hypot(near[1]) - 1e-8).abs() < 1e-12, "{near:?}");
        }
    }
}

#[test]
fn a_pose_told_of_another_point_of_the_axis_is_the_same_motion() {
    let turn = Motion {
        id: 1,
        operation: "o".into(),
        tool: "t".into(),
        kind: MoveKind::Cut,
        curve: Curve::Line {
            start: [1., 2., 14.],
            end: [9., 2., 13.],
        },
        feed_mm_min: Some(100.),
        axis: AxisLaw::Turn {
            start: [0., 0., 1.],
            about: [0., 1., 0.],
            angle_rad: PI / 5.,
        },
    };
    let nozzle = pose(&turn);
    let foot = nozzle.from_tip(-20.);
    let point = |s: f64| {
        let p = nozzle.pose(s).unwrap();
        let moved = foot.pose(s).unwrap();
        assert_eq!(p.axis, moved.axis);
        for k in 0..3 {
            assert!((p.tip[k] - 20. * p.axis[k] - moved.tip[k]).abs() < 1e-12);
        }
        moved.tip
    };
    // The bound of a stretch holds for the point, which runs a curve: it
    // strays from its chord by the bound at most, and by most of it.
    let piece = foot.piece(0.2, 0.7).unwrap();
    let mut most = 0_f64;
    for i in 0..=100_i32 {
        let f = f64::from(i) / 100.;
        let p = point(0.2 + 0.5 * f);
        let off: f64 = (0..3)
            .map(|k| p[k] - piece.start.tip[k] - f * (piece.end.tip[k] - piece.start.tip[k]))
            .map(|d| d * d)
            .sum();
        most = most.max(off.sqrt());
    }
    assert!(most <= piece.tip_error_mm && most > 0.9 * piece.tip_error_mm, "{most}");
}

#[test]
fn a_straight_beam_cuts_the_same_sheet_on_both_kinds_of_stock() {
    // One vertical cut, on a height field and on tri-dexel stock of the same
    // cells: the columns that are certainly cut through agree with the
    // definition, a point within half a kerf of the cut's line.
    let never = || false;
    let spec = DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm: [0., 0., 0.],
        max_mm: [20., 10., 4.],
        cell_size_mm: 0.25,
        max_rays: 1 << 22,
        max_intervals: 1 << 24,
            blank: None,
    };
    let tool = torch().prepare().unwrap();
    let cut = Motion {
        id: 1,
        operation: "cut".into(),
        tool: "torch".into(),
        kind: MoveKind::Cut,
        curve: Curve::Line {
            start: [4., 5., 8.],
            end: [16., 5., 8.],
        },
        feed_mm_min: Some(1000.),
        axis: AxisLaw::Fixed,
    };
    let mut stock = DexelStock::new(spec.clone()).unwrap();
    let mut flat = Stock::new(spec.view_spec().unwrap()).unwrap();
    let options = SweepOptions::default();
    stock
        .apply_delta(&stock.preview_sweep(&tool, &cut, 1., options, &never).unwrap())
        .unwrap();
    flat.apply_delta(&flat.preview_sweep(&tool, &cut, 1., options, &never).unwrap())
        .unwrap();
    let mut through = 0;
    for (k, ray) in stock.rays(2).iter().enumerate() {
        let [x, y] = stock.ray_center(2, k);
        let d = (x - x.clamp(4., 16.)).hypot(y - 5.);
        let half = 0.125 * 2_f64.sqrt();
        if d + half < KERF / 2. - 1e-3 {
            through += 1;
            assert!(ray.possible.is_empty(), "({x}, {y})");
            assert_eq!(flat.cells()[k].upper_mm, 0.);
        } else if d - half > KERF / 2. + 1e-3 {
            assert_eq!(ray.certain.as_slice(), [[0., 4.]]);
        }
    }
    assert!(through > 200);
    // A mark leaves the sheet whole, and is refused over the open kerf.
    let mark = |y: f64| Motion {
        id: 2,
        kind: MoveKind::Mark,
        curve: Curve::Line {
            start: [4., y, 8.],
            end: [16., y, 8.],
        },
        ..cut.clone()
    };
    let delta = stock.preview_sweep(&tool, &mark(2.), 1., options, &never).unwrap();
    assert!(delta.changes().is_empty());
    let refused = stock.preview_sweep(&tool, &mark(5.), 1., options, &never).unwrap_err();
    assert!(refused.contains("cut through"), "{refused}");
}

#[test]
fn a_run_takes_a_bevel_on_tri_dexel_stock_only() {
    let op = operation(part(rect(30., 25., 90., 65.)), v30("top"), serde_json::json!({}));
    let mut operation = serde_json::to_value(&op).unwrap();
    operation["kind"] = "bevel_cut".into();
    let manifest = |stock: serde_json::Value, operations: Vec<serde_json::Value>| {
        serde_json::from_value::<camlib::stream::StreamManifest>(serde_json::json!({
            "version": 1, "run": {"id": "run", "revision": "1"}, "stock": stock,
            "sweep": SweepOptions::default(), "tools": [torch()], "operations": operations,
            "initial_position_mm": [0., 0., 40.]
        }))
        .unwrap()
        .validate()
    };
    let field = serde_json::to_value(sheet(120., 90.)).unwrap();
    let dexel = serde_json::json!({
        "version": 1, "units": "mm", "model": "tri_dexel", "min_mm": [0., 0., 0.],
        "max_mm": [120., 90., 10.], "cell_size_mm": 2., "max_rays": 1 << 20, "max_intervals": 1 << 22
    });
    let refused = manifest(field, vec![operation.clone()]).unwrap_err();
    assert!(refused.contains("height field cannot hold"), "{refused}");
    manifest(dexel.clone(), vec![operation]).unwrap();
    // A beam with nothing to bevel still belongs on a height field.
    let refused = manifest(dexel, vec![]).unwrap_err();
    assert!(refused.contains("height-field stock"), "{refused}");
}

/// Where the beam's axis is at the height `z`, `s` along a move.
fn foot(m: &Motion, s: f64, z: f64) -> [f64; 2] {
    let p = pose(m).pose(s).unwrap();
    let l = (p.tip[2] - z) / p.axis[2];
    [p.tip[0] - l * p.axis[0], p.tip[1] - l * p.axis[1]]
}
/// Whether any fed move's beam comes inside a rectangle at any height.
fn enters(motions: &[Motion], low: [f64; 2], high: [f64; 2]) -> bool {
    let mut found = false;
    for m in motions.iter().filter(|m| !m.kind.is_rapid()) {
        over_beam(m, 24, 48, &DEPTHS, |p, _| {
            found |= (0..2).all(|k| p[k] > low[k] && p[k] < high[k]);
        });
    }
    found
}
/// The length of the loop at a corner as drawn.
fn loop_at(plan: &BevelCutPlan, at: [f64; 2]) -> f64 {
    let found: Vec<_> = plan
        .report()
        .corners
        .iter()
        .filter(|c| (c.at_mm[0] - at[0]).hypot(c.at_mm[1] - at[1]) < 1e-6)
        .collect();
    assert_eq!(found.len(), 1, "{at:?}");
    assert_eq!(found[0].kind, CornerKind::Loop);
    found[0].length_mm
}

#[test]
fn a_corner_loop_finds_its_way_past_an_avoid_area() {
    let cut = |extra: serde_json::Value| {
        let op = operation(part(rect(30., 25., 90., 65.)), v30("top"), extra);
        run(op, &sheet(125., 95.), [0., 0., 40.]).unwrap()
    };
    let (events, plan) = cut(serde_json::json!({}));
    let motions = moves(&events);
    // The part's corner at the bottom is 10 tan 30 = 5.7735 mm out both ways.
    let corner = [90. + 10. * TAN30, 65. + 10. * TAN30];
    let far = |p: [f64; 2]| (p[0] - corner[0]).hypot(p[1] - corner[1]);
    // The stretch the head turns on there, and where its beam leaves the
    // sheet halfway. A clamp 1 mm square, its near corner 1.3 - 0.7071 =
    // 0.593 mm further out on the diagonal: nearer than half the 1.5 mm kerf.
    let middle = motions
        .iter()
        .filter(|m| {
            m.kind == MoveKind::Cut
                && matches!(m.axis, AxisLaw::Turn { angle_rad, .. } if angle_rad != 0.)
        })
        .map(|m| foot(m, 0.5, 0.))
        .min_by(|a, b| far(*a).total_cmp(&far(*b)))
        .unwrap();
    let center = middle.map(|v| v + 1.3 * 0.5_f64.sqrt());
    let (low, high) = (center.map(|v| v - 0.5), center.map(|v| v + 0.5));
    assert!(enters(&motions, low, high), "the clamp is in no loop's way");
    let clamp = part(rect(low[0], low[1], high[0], high[1]));
    // 2 mm above the sheet's top at 10: every cut is below it, no rapid is.
    let extra = serde_json::json!({"limits": {"avoid": [{"region": clamp, "top_z_mm": 12.}]}});
    let (events, beside) = cut(extra);
    let motions = moves(&events);
    joined(&motions);
    never_inside(&motions, |p, z| in_rect(p, (10. - z) * TAN30));
    assert!(!enters(&motions, low, high));
    assert_eq!(beside.report().corners.len(), 4);
    // The way past it is longer; the other three corners do not change.
    let (short, long) = (loop_at(&plan, [90., 65.]), loop_at(&beside, [90., 65.]));
    assert!(long > short + 1e-3, "{long} is not longer than {short}");
    for at in [[30., 25.], [90., 25.], [30., 65.]] {
        assert_eq!(loop_at(&plan, at), loop_at(&beside, at));
    }
}

#[test]
fn a_corner_loop_finds_its_way_past_another_part() {
    // A plate 10 mm square whose corner is (98.3 - 95.774) sqrt 2 = 3.57 mm
    // from the bevelled one's at the sheet's bottom: the beam, 1.73 mm wide
    // there, goes between them or round.
    let plate = |x0: f64, y0: f64, x1: f64, y1: f64| Component {
        outer: rect(x0, y0, x1, y1),
        holes: vec![],
    };
    let parts = region(vec![plate(30., 25., 90., 65.), plate(98.3, 73.3, 108.3, 83.3)]);
    let bevels = serde_json::json!([{
        "on": {"kind": "loop", "part": 0},
        "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": "top", "feed_mm_min": 900.}
    }]);
    let (events, plan) = run(
        operation(parts, bevels, serde_json::json!({})),
        &sheet(180., 160.),
        [0., 0., 40.],
    )
    .unwrap();
    let motions = moves(&events);
    joined(&motions);
    never_inside(&motions, |p, z| {
        let other = (p[0] - 98.3).min(108.3 - p[0]).min(p[1] - 73.3).min(83.3 - p[1]);
        in_rect(p, (10. - z) * TAN30).max(other)
    });
    assert!(loop_at(&plan, [90., 65.]) > 0.);
}

#[test]
fn a_corner_loop_is_no_longer_than_it_has_to_be() {
    // With nothing in its way the head turns on the way straight from the end
    // of one edge to the start of the next, or nearly: a loop is at least that
    // long. The nozzle ends the one edge over the bottom corner's end, 5.7735
    // + 0.005 / cos 30 = 5.7793 mm past the drawn corner along it, and across
    // it (0.755 / cos 30) - 4 sin 30 = -1.1282 mm: the two places are
    // (5.7793 + 1.1282) sqrt 2 = 9.7687 mm apart.
    let op = operation(part(rect(30., 25., 90., 65.)), v30("top"), serde_json::json!({}));
    let (_, plan) = run(op, &sheet(125., 95.), [0., 0., 40.]).unwrap();
    for c in &plan.report().corners {
        assert!(c.length_mm > 9.768 && c.length_mm < 2. * 9.769, "{c:?}");
    }
}

#[test]
fn a_whole_cut_stops_at_its_corners_and_turns_the_head_with_the_beam_off() {
    let shape = || part(rect(30., 25., 90., 65.));
    let refused = run(
        operation(shape(), v30("top"), serde_json::json!({"corner_loops": false})),
        &sheet(125., 95.),
        [0., 0., 40.],
    )
    .err()
    .unwrap();
    assert!(refused.contains("repierce_corners"), "{refused}");
    let extra = serde_json::json!({"corner_loops": false, "repierce_corners": true});
    let op = operation(shape(), v30("top"), extra);
    let (events, plan) = run(op, &sheet(125., 95.), [0., 0., 35.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    never_inside(&motions, |p, z| in_rect(p, (10. - z) * TAN30));
    // One firing for each side, each with its pierce delay.
    assert_eq!((plan.report().pierces, plan.report().passes), (4, 1));
    let corners = &plan.report().corners;
    assert_eq!(corners.len(), 4);
    assert!(corners.iter().all(|c| c.kind == CornerKind::Repierced));
    let (mut on, mut fired, mut turned) = (false, 0, 0);
    let mut dwelt = true;
    for e in &events {
        match e {
            Event::Beam { power_percent } => {
                assert_ne!(on, *power_percent > 0., "fired twice, or stopped twice");
                on = *power_percent > 0.;
                fired += usize::from(on);
                dwelt = !on;
            }
            Event::Dwell { .. } => dwelt = on,
            Event::Motion { motion } => {
                assert_eq!(on, !motion.kind.is_rapid());
                assert!(dwelt, "move {} before the pierce is through", motion.id);
                let p = pose(motion);
                if !p.fixed_axis() {
                    // Only with the beam off, 25 mm over the sheet's top.
                    assert!(!on && motion.kind.is_rapid());
                    assert_eq!((motion.curve.start()[2], motion.curve.end()[2]), (35., 35.));
                    turned += 1;
                }
            }
            _ => {}
        }
    }
    // To the first cut, between them, and upright again after the last.
    assert!(!on && fired == 4 && turned == 5, "{fired} fired, {turned} turns");
    // Every side is cut from beyond the one end of its face at the bottom to
    // beyond the other: the beam's axis there runs past both corners.
    let o = 10. * TAN30;
    for (across, line, out) in [(1, 25., -1.), (0, 90., 1.), (1, 65., 1.), (0, 30., -1.)] {
        let along = 1 - across;
        let ends = [[30. - o, 90. + o], [25. - o, 65. + o]][along];
        let cut = motions.iter().any(|m| {
            let (a, b) = (foot(m, 0., 0.), foot(m, 1., 0.));
            let on_side = |p: [f64; 2]| ((p[across] - line) * out - o - 0.755 / COS30).abs() < 1e-6;
            m.kind == MoveKind::Cut
                && on_side(a)
                && on_side(b)
                && a[along].min(b[along]) <= ends[0]
                && a[along].max(b[along]) >= ends[1]
        });
        assert!(cut, "no cut the whole length of the side at {line}");
    }
}

/// A 60 x 40 mm plate with room round it for leads and loops of a head that
/// follows its path.
fn followed(bevels: serde_json::Value, extra: serde_json::Value) -> Result<(Vec<Event>, BevelCutPlan), String> {
    let mut all = serde_json::json!({
        "head": "follows", "lead_in": {"length_mm": 4., "radius_mm": 8.},
        "lead_out": {"length_mm": 3., "radius_mm": 8.}
    });
    for (k, v) in extra.as_object().unwrap() {
        all[k] = v.clone();
    }
    run(
        operation(part(rect(50., 45., 110., 85.)), bevels, all),
        &sheet(170., 140.),
        [0., 0., 35.],
    )
}
/// How deep a point is in that plate, its sides standing `o` out: left,
/// right, bottom and top.
fn in_plate(p: [f64; 2], o: [f64; 4]) -> f64 {
    (p[0] - 50. + o[0])
        .min(110. + o[1] - p[0])
        .min(p[1] - 45. + o[2])
        .min(85. + o[3] - p[1])
}
/// Every fed move leans square to its path, and turns only with it or tilts
/// only along it.
fn follows(motions: &[Motion]) {
    for m in motions.iter().filter(|m| !m.kind.is_rapid() && m.kind != MoveKind::Plunge) {
        let p = pose(m);
        let [a, b, c] = [0., 0.5, 1.].map(|s| p.pose(s).unwrap());
        if [&a, &b, &c].iter().all(|p| p.axis[2] == 1.) {
            continue;
        }
        // The cut's own way: where the beam meets the sheet's top.
        let (from, to) = (foot(m, 0., 10.), foot(m, 1., 10.));
        let way = [to[0] - from[0], to[1] - from[1]];
        let run = way[0].hypot(way[1]);
        assert!(run > 0.);
        let along = |v: Vec3| (v[0] * way[0] + v[1] * way[1]) / run;
        assert!(along(b.axis).abs() < 1e-9, "move {} leans along its path", m.id);
        let tilts = (a.axis[2] - c.axis[2]).abs() > 1e-9;
        if tilts {
            assert!(along(a.axis).abs() < 1e-9 && along(c.axis).abs() < 1e-9);
        } else {
            assert!((b.axis[2] - a.axis[2]).abs() < 1e-12, "move {}", m.id);
        }
    }
}

#[test]
fn a_head_that_follows_its_path_keeps_one_tilt_square_to_it() {
    let (events, plan) = followed(v30("top"), serde_json::json!({})).unwrap();
    let motions = moves(&events);
    joined(&motions);
    never_inside(&motions, |p, z| in_plate(p, [(10. - z) * TAN30; 4]));
    follows(&motions);
    // Every fed move is tilted 30 degrees, corners and leads included.
    for m in motions.iter().filter(|m| !m.kind.is_rapid()) {
        assert!((pose(m).pose(0.3).unwrap().axis[2] - COS30).abs() < 1e-12);
    }
    let report = plan.report();
    assert_eq!(report.corners.len(), 4);
    assert!(report.corners.iter().all(|c| c.kind == CornerKind::Loop));
    assert!(report.corners.iter().all(|c| (c.angle_deg - 30.).abs() < 1e-9));
    // At a corner of 90 degrees the path turns the other 270.
    let turn: f64 = motions
        .iter()
        .filter(|m| m.kind == MoveKind::Cut)
        .map(|m| match m.axis {
            AxisLaw::Turn { angle_rad, about, .. } => angle_rad * about[2],
            _ => 0.,
        })
        .sum();
    assert!((turn.abs() - 4. * 1.5 * PI).abs() < 1e-9, "{turn}");
}

#[test]
fn a_following_head_changes_its_tilt_along_a_straight_stretch() {
    // Two sides V at 30 degrees, one A at 20, one straight.
    let bevels = serde_json::json!([
        {"on": {"kind": "edges", "points_mm": [[80., 45.], [50., 65.]]},
         "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": "top", "feed_mm_min": 900.}},
        {"on": {"kind": "edges", "points_mm": [[80., 85.]]},
         "bevel": {"shape": {"kind": "a", "angle_deg": 20.}, "drawn": "top", "feed_mm_min": 900.}}
    ]);
    let (events, plan) = followed(bevels, serde_json::json!({})).unwrap();
    let motions = moves(&events);
    joined(&motions);
    // The V sides stand out below, the A side goes in: tan 20 = 0.363970.
    never_inside(&motions, |p, z| {
        let d = 10. - z;
        in_plate(p, [d * TAN30, 0., d * TAN30, -d * 0.363_970_234])
    });
    follows(&motions);
    // Never over one place of the plate: the way at the sheet's top is at
    // least as long as the change swings the beam's foot across below, for the
    // V and the A side 10 (tan 30 + tan 20) = 9.413 mm. Each stretch: the moves
    // that follow one another, and the swing of them all.
    let mut stretches: Vec<(usize, f64)> = vec![];
    let mut on = false;
    for m in motions.iter().filter(|m| !m.kind.is_rapid()) {
        let lean = |s: f64| {
            let (top, bottom) = (foot(m, s, 10.), foot(m, s, 0.));
            [bottom[0] - top[0], bottom[1] - top[1]]
        };
        let (a, b) = (lean(0.), lean(1.));
        if (a[0].hypot(a[1]) - b[0].hypot(b[1])).abs() < 1e-9 {
            on = false;
            continue;
        }
        let swing = (b[0] - a[0]).hypot(b[1] - a[1]);
        let (from, to) = (foot(m, 0., 10.), foot(m, 1., 10.));
        let run = (to[0] - from[0]).hypot(to[1] - from[1]);
        assert!(run >= swing - 1e-6, "move {}: {run} for {swing}", m.id);
        // The nozzle stays 4 mm up the beam from the sheet's top, within half
        // of boundary_tolerance_mm: a control that holds the head at one
        // height, its tilt about the beam's foot, has it at 4 mm all the way.
        // In one straight move from upright to 30 degrees it would sink by
        // 4 (1 - cos 15) = 0.136 mm.
        for k in 0..=8 {
            let s = f64::from(k) / 8.;
            let (tip, top) = (pose(m).pose(s).unwrap().tip, foot(m, s, 10.));
            let up = (tip[0] - top[0]).hypot(tip[1] - top[1]).hypot(tip[2] - 10.);
            assert!((up - 4.).abs() <= 0.005, "move {}: {up} mm up the beam", m.id);
        }
        if !on {
            stretches.push((0, 0.));
        }
        on = true;
        let stretch = stretches.last_mut().unwrap();
        stretch.0 += 1;
        stretch.1 += swing;
    }
    let most = stretches.iter().map(|s| s.1).fold(0., f64::max);
    assert!((most - 10. * (TAN30 + 0.363_970_234)).abs() < 1e-6, "{most}");
    assert_eq!(plan.report().corners.len(), 4);
    // Three corners change it: V to A, A to straight, straight to V, each on
    // one stretch. 4 mm up, a chord is 0.005 mm inside its circle at a turn of
    // sqrt(8 x 0.005 / 4) = 0.1: 0.9413, 0.3640 and 0.5774 of the tangent take
    // 10, 4 and 6 moves.
    let mut counts: Vec<usize> = stretches.iter().map(|s| s.0).collect();
    counts.sort_unstable();
    assert_eq!(counts, [4, 6, 10]);
}

#[test]
fn what_a_following_head_cannot_do_is_said() {
    let square = serde_json::json!({"lead_in": {"length_mm": 4., "radius_mm": 0., "angle_deg": 90.}});
    let refused = followed(v30("top"), square).err().unwrap();
    assert!(refused.contains("give the lead a radius"), "{refused}");
    // An L: its inside corner at (50, 50).
    let shape = [[30., 30.], [90., 30.], [90., 50.], [50., 50.], [50., 90.], [30., 90.]];
    let op = operation(
        part(polygon(&shape)),
        v30("top"),
        serde_json::json!({"head": "follows", "lead_in": {"length_mm": 4., "radius_mm": 8.}}),
    );
    let refused = run(op, &sheet(150., 150.), [0., 0., 40.]).err().unwrap();
    assert!(
        refused.contains("(50.000, 50.000)") && refused.contains("round the corner"),
        "{refused}"
    );
}

#[test]
fn a_bevel_program_read_back_runs_on_a_jobs_shared_stock() {
    // The moves a program was read as have no operation with them: a run that
    // is given its moves takes a beam on tri-dexel stock only as the read back
    // program of a job, which places its setup on the shared stock.
    let manifest = |indexed: bool| {
        let mut value = serde_json::json!({
            "version": 1, "run": {"id": "run", "revision": "1"},
            "stock": {
                "version": 1, "units": "mm", "model": "tri_dexel", "min_mm": [0., 0., 0.],
                "max_mm": [120., 90., 10.], "cell_size_mm": 2., "max_rays": 1 << 20, "max_intervals": 1 << 22
            },
            "sweep": SweepOptions::default(), "tools": [torch()], "operations": [],
            "initial_position_mm": [0., 0., 40.]
        });
        if indexed {
            value["indexed"] = serde_json::json!({
                "frame": WorkFrame::identity(), "view": sheet(120., 90.)
            });
        }
        serde_json::from_value::<camlib::stream::StreamManifest>(value)
            .unwrap()
            .validate()
    };
    manifest(true).unwrap();
    let refused = manifest(false).unwrap_err();
    assert!(refused.contains("height-field stock"), "{refused}");
}

/// A stadium 15 mm about the line from (50, 50) to (90, 50), and how far
/// outside it a point is.
fn stadium() -> Boundary {
    let mut outer = polygon(&[[50., 35.], [90., 35.], [90., 65.], [50., 65.]]);
    outer.vertices[1][2] = 1.;
    outer.vertices[3][2] = 1.;
    outer
}
fn beyond_stadium(p: [f64; 2]) -> f64 {
    (p[0] - p[0].clamp(50., 90.)).hypot(p[1] - 50.) - 15.
}
fn lean(m: &Motion, s: f64) -> f64 {
    pose(m).pose(s).unwrap().axis[2].min(1.).acos().to_degrees()
}

#[test]
fn each_pass_of_a_laser_has_its_own_kerf_feed_and_power() {
    // A K on lines and arcs: the land 0.4 mm wide, the top bevel at 30 degrees
    // 0.6 and the bottom one at 45 degrees 0.8.
    let laser = head(0.4, &[(30., 0.6), (45., 0.8)]);
    let bevels = serde_json::json!([{
        "on": {"kind": "all"},
        "bevel": {"shape": {"kind": "k", "top_angle_deg": 30., "bottom_angle_deg": 45.,
                            "top_depth_mm": 4., "land_mm": 2.},
                  "drawn": "land", "feed_mm_min": 700., "power_percent": 90.,
                  "bottom_feed_mm_min": 500., "bottom_power_percent": 100.}
    }]);
    let extra = serde_json::json!({"pass_order": ["top", "bottom", "land"], "power_percent": 60.});
    let op = operation(part(stadium()), bevels, extra);
    let (events, plan) = run_with(&laser, op, &sheet(140., 100.), [0., 0., 40.]).unwrap();
    joined(&moves(&events));
    let (mut power, mut seen) = (0., [0; 3]);
    for e in &events {
        match e {
            Event::Beam { power_percent } => power = *power_percent,
            Event::BeamPower { .. } => panic!("each pass is a firing of its own"),
            Event::Motion { motion } if motion.kind == MoveKind::Cut => {
                let angle = lean(motion, 0.5);
                let (pass, kerf, wanted) = match angle {
                    a if a < 1. => (0, 0.4, 60.),
                    a if a < 40. => (1, 0.6, 90.),
                    _ => (2, 0.8, 100.),
                };
                assert_eq!(power, wanted, "move {}", motion.id);
                seen[pass] += 1;
                for s in [0., 0.5, 1.] {
                    for z in [0., 5., 10.] {
                        // The face carried on through the sheet: the land, the
                        // bevel over it from 6 mm up, the one under it from 4.
                        let face = [0., (6. - z) * TAN30, z - 4.][pass];
                        let off = beyond_stadium(foot(motion, s, z)) - face;
                        let square = off * angle.to_radians().cos();
                        assert!(
                            (square - kerf / 2. - KEPT).abs() < 0.004,
                            "move {} at {angle} degrees, {z} mm up: {square}",
                            motion.id
                        );
                    }
                }
            }
            _ => {}
        }
    }
    assert!(seen.iter().all(|n| *n > 0), "{seen:?}");
    let report = plan.report();
    assert_eq!((report.passes, report.pierces, report.kerf_mm), (3, 3, 0.4));
    for (face, kerf, feed, power) in [
        (CutFace::Top, 0.6, 700., 90.),
        (CutFace::Bottom, 0.8, 500., 100.),
        (CutFace::Land, 0.4, 1200., 60.),
    ] {
        let row = report.faces.iter().find(|f| f.face == face).unwrap();
        assert_eq!((row.kerf_mm, row.feed_mm_min, row.power_percent), (kerf, feed, power));
        assert!((row.kerf_across_mm - kerf * row.beam_through_mm / 10.).abs() < 1e-12);
    }
}

#[test]
fn one_firing_takes_each_edge_at_its_own_kerf_and_power() {
    // V along y = 25 and y = 65, the other two sides straight. The bevel is
    // the slower, so its power is the corner loops' too.
    let laser = head(0.4, &[(30., 0.6)]);
    let bevels = serde_json::json!([{
        "on": {"kind": "edges", "points_mm": [[60., 25.], [60., 65.]]},
        "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": "top", "feed_mm_min": 900.,
                  "power_percent": 90.}
    }]);
    let extra = serde_json::json!({"power_percent": 60.});
    let op = operation(part(rect(30., 25., 90., 65.)), bevels, extra);
    let (events, _) = run_with(&laser, op, &sheet(120., 90.), [0., 0., 40.]).unwrap();
    joined(&moves(&events));
    let (mut power, mut changes, mut sides) = (0., vec![], [0; 2]);
    for (k, e) in events.iter().enumerate() {
        match e {
            Event::Beam { power_percent } => power = *power_percent,
            Event::BeamPower { power_percent } => {
                power = *power_percent;
                changes.push(power);
                // It is the next move's.
                assert!(matches!(&events[k + 1],
                    Event::Motion { motion } if motion.feed_mm_min.is_some()));
            }
            Event::Motion { motion } if motion.kind == MoveKind::Cut => {
                let (a, b) = (foot(motion, 0., 10.), foot(motion, 1., 10.));
                let run = [(b[0] - a[0]).abs(), (b[1] - a[1]).abs()];
                let tilted = lean(motion, 0.5) > 1.;
                assert!(!tilted || power == 90., "move {}", motion.id);
                // The sides themselves, at their middles, by where the beam's
                // axis runs off them at the top.
                let across = usize::from(run[0] > run[1]);
                let along = 1 - across;
                let past = [60., 45.][along];
                if run[along] < 5.
                    || run[across] > 1e-9
                    || (a[along] - past) * (b[along] - past) > 0.
                {
                    continue;
                }
                let middle = [60., 45.][across];
                let off = (a[across] - middle).abs() - [30., 20.][across];
                let (kerf, cos, wanted) = [(0.4, 1., 60.), (0.6, COS30, 90.)][across];
                assert!((off - (kerf / 2. + KEPT) / cos).abs() < 1e-6, "move {}: {off}", motion.id);
                assert_eq!((tilted, power), (across == 1, wanted), "move {}", motion.id);
                sides[across] += 1;
            }
            _ => {}
        }
    }
    assert_eq!(changes, [60., 90., 60., 90.]);
    assert!(sides.iter().all(|n| *n >= 2), "{sides:?}");
}

#[test]
fn a_loop_of_straight_cuts_has_its_features_power_and_feed() {
    let parts = region(vec![Component {
        outer: rect(20., 20., 100., 80.),
        holes: vec![circle([60., 50.], 12.)],
    }]);
    let bevels = serde_json::json!([{
        "on": {"kind": "outlines"},
        "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": "top", "feed_mm_min": 900.}
    }]);
    let extra = serde_json::json!({
        "power_percent": 80.,
        "features": [{"loops": [{"part": 0, "hole": 0}], "power_percent": 45., "feed_mm_min": 600.}],
        "head_limits": {"power_percent": [10., 100.], "feed_mm_min": [200., 6000.]}
    });
    let laser = head(0.4, &[(30., 0.6)]);
    let try_with = |change: serde_json::Value| {
        let mut extra = extra.clone();
        for (k, v) in change.as_object().unwrap() {
            extra[k] = v.clone();
        }
        let op = operation(parts.clone(), bevels.clone(), extra);
        run_with(&laser, op, &sheet(120., 100.), [0., 0., 40.])
    };
    let (events, plan) = try_with(serde_json::json!({})).unwrap();
    let fired: Vec<f64> = events
        .iter()
        .filter_map(|e| match e {
            Event::Beam { power_percent } if *power_percent > 0. => Some(*power_percent),
            _ => None,
        })
        .collect();
    // The hole first. The bevel states no power: it has the outline's.
    assert_eq!(fired, [45., 80.]);
    let feeds: Vec<_> = plan.report().faces.iter().map(|f| (f.hole, f.feed_mm_min)).collect();
    assert_eq!(feeds, [(None, 900.), (Some(0), 600.)]);
    // Every value is held to what the head is run at.
    for (change, says) in [
        (serde_json::json!({"power_percent": 5.}), "the cut: power 5 %"),
        (
            serde_json::json!({"head_limits": {"power_percent": [10., 100.], "feed_mm_min": [1000., 6000.]},
                               "features": []}),
            "bevels[0]: feed 900 mm/min",
        ),
        (serde_json::json!({"head_limits": null}), "power_range_percent"),
    ] {
        let refused = try_with(change).err().unwrap();
        assert!(refused.contains(says), "{refused}");
    }
}

#[test]
fn a_leaning_kerf_that_is_the_upright_one_changes_nothing() {
    let cut = |tool: &ToolAssembly| {
        let op = operation(part(rect(30., 25., 90., 65.)), v30("top"), serde_json::json!({}));
        run_with(tool, op, &sheet(120., 90.), [0., 0., 40.]).unwrap().0
    };
    assert!(cut(&torch()) == cut(&head(KERF, &[(30., KERF)])));
}

#[test]
fn a_kerf_is_declared_for_the_angle_it_is_used_at() {
    let try_with = |tool: ToolAssembly, bevel: serde_json::Value| {
        let bevels = serde_json::json!([{"on": {"kind": "all"}, "bevel": bevel}]);
        let op = operation(part(rect(30., 25., 90., 65.)), bevels, serde_json::json!({}));
        run_with(&tool, op, &sheet(120., 90.), [0., 0., 40.]).err().unwrap()
    };
    let v = |angle: f64| {
        serde_json::json!({"shape": {"kind": "v", "angle_deg": angle}, "drawn": "top", "feed_mm_min": 900.})
    };
    let refused = try_with(head(0.4, &[(30., 0.6), (45., 0.8)]), v(35.));
    assert!(refused.contains("leans 35.000 degrees") && refused.contains("30, 45"), "{refused}");
    let mut second = v(30.);
    second["bottom_power_percent"] = 50.0.into();
    let refused = try_with(head(0.4, &[(30., 0.6)]), second);
    assert!(refused.contains("X or K bevel"), "{refused}");
    // Rising, a degree or more apart, and wider than nothing.
    for wrong in [vec![(0.5, 0.6)], vec![(45., 0.8), (30., 0.6)], vec![(30., 0.6), (30.5, 0.6)], vec![(30., 0.)]] {
        assert!(head(0.4, &wrong).prepare().is_err(), "{wrong:?}");
    }
    let laser = head(0.4, &[(30., 0.6), (45., 0.5)]);
    // Upright, half way to 30 degrees, at it as a machine reads it back, from
    // there half way on, and from the one to the other over the widest.
    for (lean, kerf) in [
        ([0., 0.], 0.4),
        ([0., 15.], 0.5),
        ([29.995, 30.], 0.6),
        ([29.9, 30.1], 0.6),
        ([37.5, 45.], 0.55),
        ([45., 45.], 0.5),
        ([0., 45.], 0.6),
        ([45.004, 45.02], 0.5),
    ] {
        let found = laser.cutter.kerf_mm(lean);
        assert!((found - kerf).abs() < 1e-12, "{lean:?}: {found}");
    }
}

#[test]
fn a_beam_saved_without_leaning_kerfs_is_the_same_beam() {
    let saved = r#"{"kind":"beam"}"#;
    let shape: CutterShape = serde_json::from_str(saved).unwrap();
    assert_eq!(shape, CutterShape::BEAM);
    assert_eq!(serde_json::to_string(&shape).unwrap(), saved);
    let leaning = head(0.4, &[(30., 0.6)]).cutter.shape;
    let saved = serde_json::to_string(&leaning).unwrap();
    assert!(saved.contains("leaning"), "{saved}");
    assert_eq!(serde_json::from_str::<CutterShape>(&saved).unwrap(), leaning);
}

/// An L whose one inside corner is at (50, 50).
fn ell() -> Boundary {
    polygon(&[[30., 30.], [90., 30.], [90., 50.], [50., 50.], [50., 90.], [30., 90.]])
}

#[test]
fn an_inside_corner_between_a_bevel_and_a_straight_edge_keeps_both_kerfs_off_both_faces() {
    // The V along y = 50 ends against the straight edge along x = 50. Leaning
    // on the way into the corner the beam's kerf grows from 0.4 to 0.6 mm.
    let laser = head(0.4, &[(30., 0.6)]);
    let bevels = serde_json::json!([{
        "on": {"kind": "edges", "points_mm": [[70., 50.]]},
        "bevel": {"shape": {"kind": "v", "angle_deg": 30.}, "drawn": "top", "feed_mm_min": 900.}
    }]);
    let op = operation(part(ell()), bevels, serde_json::json!({}));
    let (events, plan) = run_with(&laser, op, &sheet(130., 130.), [0., 0., 40.]).unwrap();
    let motions = moves(&events);
    joined(&motions);
    let leant = plan.report().corners.iter().filter(|c| c.kind == CornerKind::Leant).count();
    assert_eq!(leant, 1);
    let (mut bevel, mut straight) = (f64::INFINITY, f64::INFINITY);
    for m in motions.iter().filter(|m| !m.kind.is_rapid()) {
        for k in 0..=8 {
            let s = f64::from(k) / 8.;
            let axis = pose(m).pose(s).unwrap().axis;
            let half = 0.2 + 0.1 * (lean(m, s) / 30.).min(1.);
            for z in DEPTHS {
                let [x, y] = foot(m, s, z);
                let face = 50. + (10. - z) * TAN30;
                if !(x > 49. && x < 85. && y > face - 1. && y < 85.) {
                    continue;
                }
                // From the axis to each face square to it, less what of half
                // a kerf lies that way.
                let across = axis[1] * COS30 + axis[2] * 0.5;
                let off = (y - face) * COS30 - half * (1. - across * across).sqrt();
                let wall = x - 50. - half * (1. - axis[0] * axis[0]).sqrt();
                assert!(off > 0. && wall > 0., "move {} at {s}, {z} mm up: {off} {wall}", m.id);
                (bevel, straight) = (bevel.min(off), straight.min(wall));
            }
        }
    }
    assert!(bevel < 2. * KEPT && straight < 2. * KEPT, "{bevel} {straight}");
}

#[test]
fn a_corner_leant_into_past_the_steepest_declared_kerf_is_refused_with_its_angle() {
    let try_with = |leaning: &[(f64, f64)]| {
        let op = operation(part(ell()), v30("top"), serde_json::json!({}));
        run_with(&head(0.4, leaning), op, &sheet(130., 130.), [0., 0., 40.])
    };
    // Two V faces of 30 degrees meet in a line at atan(sqrt(2) tan 30).
    let refused = try_with(&[(30., 0.6)]).err().unwrap();
    assert!(
        refused.contains("leans 39.232 degrees") && refused.contains("up to which"),
        "{refused}"
    );
    let (_, plan) = try_with(&[(30., 0.6), (40., 0.7)]).unwrap();
    assert!(plan.report().corners.iter().any(|c| c.kind == CornerKind::Leant));
}

#[test]
fn the_sheet_loses_the_kerf_the_beam_has_where_it_leans() {
    // One move of a head with two kerfs takes from the sheet what a head with
    // the one kerf of that lean takes, by either way into the stock.
    let never = || false;
    let spec = DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm: [0., 0., 0.],
        max_mm: [20., 10., 4.],
        cell_size_mm: 0.25,
        max_rays: 1 << 22,
        max_intervals: 1 << 24,
        blank: None,
    };
    let after = |tool: ToolAssembly, axis: Vec3, posed: bool| {
        let tool = tool.prepare().unwrap();
        let cut = Motion {
            id: 1,
            operation: "cut".into(),
            tool: "torch".into(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [12., 2., 8.],
                end: [12., 8., 8.],
            },
            feed_mm_min: Some(1000.),
            axis: camlib::kinematics::turn_between(axis, axis).unwrap(),
        };
        let mut stock = DexelStock::new(spec.clone()).unwrap();
        let options = SweepOptions::default();
        let delta = if posed {
            stock.preview_sweep_pose(&tool, &cut, &pose(&cut), 1., options, &never)
        } else {
            beam_sweep(&stock, &tool, &cut, &pose(&cut), 1., options, &never)
        };
        let delta = delta.unwrap();
        stock.apply_delta(&delta).unwrap();
        stock
    };
    let same = |a: &DexelStock, b: &DexelStock| (0..3).all(|axis| a.rays(axis) == b.rays(axis));
    let laser = || head(0.4, &[(30., 0.9)]);
    for posed in [false, true] {
        let leaning = after(laser(), [0.5, 0., COS30], posed);
        assert!(same(&leaning, &after(head(0.9, &[]), [0.5, 0., COS30], posed)));
        assert!(!same(&leaning, &after(head(0.4, &[]), [0.5, 0., COS30], posed)));
        let upright = after(laser(), [0., 0., 1.], posed);
        assert!(same(&upright, &after(head(0.4, &[]), [0., 0., 1.], posed)));
    }
}
