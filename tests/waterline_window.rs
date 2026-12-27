//! Contained flat and bull-nose waterline surface windowing (#784).
//!
//! Extends #669 from ball end mills to flat and bull-nose end mills: under
//! `Limits(contain=...)`, `flat_target` is built on `window::cut` grown by
//! `2 * inflated + contour_error_mm + safety_margin_mm + surface_error_mm + 0.002 + 128 * tolerance_mm`,
//! loops are clipped to `region_limits`, and `unreached_material` reports only
//! gaps overlapping the containment bounds.
use camlib::{
    finishing::ContainBy,
    limits::Limits,
    motion::{Curve, MoveKind},
    planar::{Boundary, Component, PlanarRegion},
    pocket::Operation,
    stock::Stock,
    stream::StreamManifest,
    surface::SurfaceMesh,
    waterline::WaterlinePlan,
};
use std::sync::atomic::AtomicBool;

type P3 = [f64; 3];

fn never() -> AtomicBool {
    AtomicBool::new(false)
}

fn quad(a: P3, b: P3, c: P3, d: P3) -> Vec<[P3; 3]> {
    vec![[a, b, c], [a, c, d]]
}

fn rect_quad(x0: f64, x1: f64, y0: f64, y1: f64, z: f64) -> Vec<[P3; 3]> {
    quad([x0, y0, z], [x1, y0, z], [x1, y1, z], [x0, y1, z])
}

fn box_prism(x0: f64, x1: f64, y0: f64, y1: f64, z0: f64, z1: f64) -> Vec<[P3; 3]> {
    let mut t = rect_quad(x0, x1, y0, y1, z1);
    let corners = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
    for i in 0..4 {
        let (a, b) = (corners[i], corners[(i + 1) % 4]);
        t.extend(quad(
            [a[0], a[1], z0],
            [b[0], b[1], z0],
            [b[0], b[1], z1],
            [a[0], a[1], z1],
        ));
    }
    t
}

/// Circular frustum boss (centre `c`, bottom radius `r0` at `z0`, top radius `r1` at `z1`).
fn frustum(c: [f64; 2], r0: f64, r1: f64, z0: f64, z1: f64, sides: usize) -> Vec<[P3; 3]> {
    let pt = |k: usize, r: f64, z: f64| -> P3 {
        let a = std::f64::consts::TAU * k as f64 / sides as f64;
        [c[0] + r * a.cos(), c[1] + r * a.sin(), z]
    };
    let mut t = Vec::new();
    let top_c = [c[0], c[1], z1];
    for k in 0..sides {
        let next = (k + 1) % sides;
        t.extend(quad(
            pt(k, r0, z0),
            pt(next, r0, z0),
            pt(next, r1, z1),
            pt(k, r1, z1),
        ));
        t.push([top_c, pt(k, r1, z1), pt(next, r1, z1)]);
    }
    t
}

/// Planar rectangular region `[x0, y0, x1, y1]`.
fn rect_region(name: &str, x0: f64, y0: f64, x1: f64, y1: f64) -> PlanarRegion {
    PlanarRegion {
        version: 1,
        units: "mm".into(),
        name: name.into(),
        boundary_error_mm: 0.,
        source: serde_json::Value::Null,
        components: vec![Component {
            outer: Boundary {
                vertices: vec![[x0, y0, 0.], [x1, y0, 0.], [x1, y1, 0.], [x0, y1, 0.]],
            },
            holes: vec![],
        }],
    }
}

fn manifest(
    shape: serde_json::Value,
    diameter_mm: f64,
    stock_max: [f64; 3],
    surface: SurfaceMesh,
    top_z: f64,
    bottom_z: f64,
    stepdown: f64,
) -> StreamManifest {
    let mut m: serde_json::Value =
        serde_json::from_str(include_str!("../fixtures/operations/waterline.json")).unwrap();
    m["tools"][0]["cutter"]["shape"] = shape;
    m["tools"][0]["cutter"]["diameter_mm"] = serde_json::json!(diameter_mm);
    m["stock"]["min_mm"] = serde_json::json!([0., 0., 0.]);
    m["stock"]["max_mm"] = serde_json::json!(stock_max);
    m["stock"]["cell_size_mm"] = serde_json::json!(0.5);
    m["initial_position_mm"] = serde_json::json!([0., 0., stock_max[2] + 5.]);
    m["operations"][0]["surface"] = serde_json::to_value(surface).unwrap();
    m["operations"][0]["floor_z_mm"] = serde_json::json!(0.);
    m["operations"][0]["top_z_mm"] = serde_json::json!(top_z);
    m["operations"][0]["bottom_z_mm"] = serde_json::json!(bottom_z);
    m["operations"][0]["stepdown_mm"] = serde_json::json!(stepdown);
    m["operations"][0]["clearance_z_mm"] = serde_json::json!(stock_max[2] + 5.);
    m["operations"][0]["contour_error_mm"] = serde_json::json!(0.01);
    m["operations"][0]["safety_margin_mm"] = serde_json::json!(0.005);
    m["operations"][0]["stock_to_leave_mm"] = serde_json::json!(0.);
    let m: StreamManifest = serde_json::from_value(m).unwrap();
    m.validate().unwrap();
    m
}

fn run_plan(
    m: &StreamManifest,
    op: camlib::waterline::WaterlineOperation,
) -> (Vec<camlib::motion::Motion>, camlib::waterline::WaterlinePlan) {
    let cancel = never();
    let spec = m.stock.height().unwrap();
    let mut plan =
        WaterlinePlan::prepare(op, &m.tools[0], spec, m.initial_position_mm, 1, &cancel).unwrap();
    let tool = m.tools[0].prepare().unwrap();
    let mut stock = Stock::new(spec.clone()).unwrap();
    let mut motions = Vec::new();
    while let Some(motion) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
        let delta = stock
            .preview_sweep(&tool, &motion, 1., m.sweep, &cancel)
            .unwrap();
        stock.apply_delta(&delta).unwrap();
        motions.push(motion);
    }
    plan.finish_report(&cancel).unwrap();
    (motions, plan)
}

/// Sample points along every cut motion (including arc interiors).
fn cut_samples(motions: &[camlib::motion::Motion]) -> Vec<P3> {
    let mut pts = Vec::new();
    for m in motions {
        if m.kind != MoveKind::Cut {
            continue;
        }
        let prep = m.curve.prepare(1e-5).unwrap();
        let n = ((prep.length_mm() / 0.25).ceil() as usize).max(2);
        for k in 0..=n {
            pts.push(prep.position(k as f64 / n as f64).unwrap());
        }
    }
    pts
}

/// Minimum cutter-profile clearance of a flat (`corner == 0`) or bull-nose
/// cutter centred at `tip` against every sampled point on `mesh`.
/// Negative means gouge.
fn cutter_clearance_to_mesh(tip: P3, radius: f64, corner: f64, mesh: &SurfaceMesh) -> f64 {
    let mut worst = f64::INFINITY;
    const N: usize = 6;
    for tri in mesh.triangles.iter() {
        let max_z = tri[0][2].max(tri[1][2]).max(tri[2][2]);
        if max_z < tip[2] - 0.1 {
            continue;
        }
        for i in 0..=N {
            for j in 0..=N - i {
                let (u, v) = (i as f64 / N as f64, j as f64 / N as f64);
                let p = [
                    tri[0][0] + u * (tri[1][0] - tri[0][0]) + v * (tri[2][0] - tri[0][0]),
                    tri[0][1] + u * (tri[1][1] - tri[0][1]) + v * (tri[2][1] - tri[0][1]),
                    tri[0][2] + u * (tri[1][2] - tri[0][2]) + v * (tri[2][2] - tri[0][2]),
                ];
                let dz = p[2] - tip[2];
                if dz < 0. {
                    continue;
                }
                let rho = (p[0] - tip[0]).hypot(p[1] - tip[1]);
                let clear = if corner <= 0. || dz >= corner {
                    rho - radius
                } else {
                    let ring_r = radius - corner;
                    if rho <= ring_r {
                        -dz
                    } else {
                        (rho - ring_r).hypot(corner - dz) - corner
                    }
                };
                worst = worst.min(clear);
            }
        }
    }
    worst
}

/// Contained flat and bull-nose waterlines on a multi-feature plate window
/// `flat_target`, populate `contour_window`, match an unwindowed single-feature
/// reference within tolerance, and stay gouge-free against the full surface.
#[test]
fn flat_and_bull_contained_waterline_windows_surface_and_matches_reference() {
    let base_slab = rect_quad(0., 120., 0., 80., 2.);
    let local_boss = frustum([25., 40.], 8., 6., 2., 10., 48);
    // Distant feature with many facets far outside the containment window.
    let distant_boss = frustum([92., 40.], 14., 10., 2., 10., 96);

    let full_mesh = SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: [base_slab.clone(), local_boss.clone(), distant_boss]
            .concat()
            .into(),
        surface_error_mm: 0.005,
        source: serde_json::json!({"model": "two-boss plate"}),
    };
    let ref_mesh = SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: [base_slab, local_boss].concat().into(),
        surface_error_mm: 0.005,
        source: serde_json::json!({"model": "local-boss reference"}),
    };
    let contain = rect_region("local_boss", 5., 20., 45., 60.);

    for (label, shape, corner) in [
        ("flat", serde_json::json!({"kind": "flat"}), 0.0),
        (
            "bull",
            serde_json::json!({"kind": "bull", "corner_radius_mm": 0.8}),
            0.8,
        ),
    ] {
        let radius = 2.0;
        let m_full = manifest(
            shape.clone(),
            2. * radius,
            [120., 80., 12.],
            full_mesh.clone(),
            9.,
            3.,
            2.,
        );
        let Operation::Waterline(mut op_win) = m_full.operations[0].clone() else {
            panic!("fixture");
        };
        op_win.limits = Some(Limits {
            contain: Some(contain.clone()),
            avoid: vec![],
        });
        let (win_moves, win_plan) = run_plan(&m_full, op_win);
        let report = win_plan.report();
        let window = report
            .contour_window
            .as_ref()
            .unwrap_or_else(|| panic!("{label}: expected contour_window"));
        assert_eq!(window.surface_facets, full_mesh.triangles.len());
        assert!(
            window.facets < window.surface_facets / 2,
            "{label}: expected over half the facets dropped, got {} of {}",
            window.facets,
            window.surface_facets
        );
        assert!(
            report.unreached_material.is_empty(),
            "{label}: unexpected unreached_material: {:?}",
            report.unreached_material
        );

        // Unwindowed reference on the local boss alone.
        let m_ref = manifest(shape, 2. * radius, [120., 80., 12.], ref_mesh.clone(), 9., 3., 2.);
        let Operation::Waterline(op_ref) = m_ref.operations[0].clone() else {
            panic!("fixture");
        };
        let (ref_moves, _) = run_plan(&m_ref, op_ref);

        let win_pts = cut_samples(&win_moves);
        let ref_pts = cut_samples(&ref_moves);
        assert!(!win_pts.is_empty(), "{label}: no cut moves");
        assert!(!ref_pts.is_empty(), "{label}: no reference moves");

        // Every cut sample stays inside the containment (whole cutter), matches
        // the unwindowed reference within contour_error_mm, and does not gouge
        // the full uncut surface.
        for &p in &win_pts {
            assert!(
                p[0] >= 5. + radius - 1e-3
                    && p[0] <= 45. - radius + 1e-3
                    && p[1] >= 20. + radius - 1e-3
                    && p[1] <= 60. - radius + 1e-3,
                "{label}: cut point {p:?} outside whole-cutter containment"
            );
            let nearest_ref = ref_pts
                .iter()
                .filter(|q| (q[2] - p[2]).abs() < 1e-6)
                .map(|q| (q[0] - p[0]).hypot(q[1] - p[1]))
                .fold(f64::INFINITY, f64::min);
            assert!(
                nearest_ref <= 0.025,
                "{label}: cut point {p:?} is {nearest_ref} mm from unwindowed reference"
            );
            let clear = cutter_clearance_to_mesh(p, radius, corner, &full_mesh);
            assert!(
                clear >= -0.005,
                "{label}: cut point {p:?} gouges full uncut surface by {clear} mm"
            );
        }
    }
}

/// A tall obstacle sitting just outside the containment box `W` (within cutter
/// reach) stays inside the cut window `Q` and deflects flat and bull-nose moves
/// so the cutter never gouges the full uncut surface.
#[test]
fn obstacle_just_outside_containment_still_deflects_flat_and_bull_moves() {
    let mut tris = rect_quad(0., 120., 0., 80., 2.);
    // Local rectangular boss inside W = [10, 10, 40, 40].
    tris.extend(box_prism(18., 32., 18., 32., 2., 10.));
    // Tall obstacle wall just 1.0 mm outside W's right edge (x = 41..46),
    // well inside the cutter's 3.0 mm reach when contain_by = Center allows
    // tool centres up to x = 40.
    tris.extend(box_prism(41., 46., 10., 40., 2., 10.));
    // Distant feature far outside Q so windowing drops facets.
    tris.extend(frustum([95., 45.], 12., 9., 2., 10., 64));

    let full_mesh = SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: tris.into(),
        surface_error_mm: 0.005,
        source: serde_json::json!({"model": "obstacle outside containment"}),
    };
    let contain = rect_region("tight", 10., 10., 40., 40.);

    for (label, shape, corner) in [
        ("flat", serde_json::json!({"kind": "flat"}), 0.0),
        (
            "bull",
            serde_json::json!({"kind": "bull", "corner_radius_mm": 0.5}),
            0.5,
        ),
    ] {
        let radius = 3.0;
        let m = manifest(
            shape,
            2. * radius,
            [120., 80., 12.],
            full_mesh.clone(),
            8.,
            4.,
            2.,
        );
        let Operation::Waterline(mut op) = m.operations[0].clone() else {
            panic!("fixture");
        };
        op.limits = Some(Limits {
            contain: Some(contain.clone()),
            avoid: vec![],
        });
        op.contain_by = Some(ContainBy::Center);
        let (moves, plan) = run_plan(&m, op);
        assert!(
            plan.report().contour_window.is_some(),
            "{label}: expected contour_window"
        );
        let pts = cut_samples(&moves);
        assert!(!pts.is_empty(), "{label}: no cut moves");
        for &p in &pts {
            assert!(
                p[0] <= 41. - radius + 1e-3,
                "{label}: cut point {p:?} encroached on obstacle at x=41 (radius {radius})"
            );
            let clear = cutter_clearance_to_mesh(p, radius, corner, &full_mesh);
            assert!(
                clear >= -0.005,
                "{label}: cut point {p:?} gouges obstacle/surface by {clear} mm"
            );
        }
    }
}

/// Partially-contained flat and bull-nose loops (including arcs and `ramp=true`)
/// are clipped to allowed runs under both whole-cutter and `contain_by=center`.
#[test]
fn flat_and_bull_partial_containment_honours_whole_cutter_and_center() {
    let mut tris = rect_quad(0., 100., 0., 60., 2.);
    tris.extend(frustum([25., 30.], 8., 7., 2., 10., 48));
    tris.extend(frustum([80., 30.], 10., 8., 2., 10., 64));
    let full_mesh = SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: tris.into(),
        surface_error_mm: 0.,
        source: serde_json::json!({"model": "partial containment boss"}),
    };
    // Cuts right through the circular boss at x = 26.
    let half = rect_region("left_half", 2., 10., 26., 50.);

    for (label, shape, corner) in [
        ("flat", serde_json::json!({"kind": "flat"}), 0.0),
        (
            "bull",
            serde_json::json!({"kind": "bull", "corner_radius_mm": 0.5}),
            0.5,
        ),
    ] {
        let radius = 2.0;
        let run_case = |by: Option<ContainBy>, ramp: bool| -> (f64, bool, bool) {
            let m = manifest(
                shape.clone(),
                2. * radius,
                [100., 60., 12.],
                full_mesh.clone(),
                8.,
                4.,
                2.,
            );
            let Operation::Waterline(mut op) = m.operations[0].clone() else {
                panic!("fixture");
            };
            op.limits = Some(Limits {
                contain: Some(half.clone()),
                avoid: vec![],
            });
            op.contain_by = by;
            op.ramp = ramp;
            let (moves, plan) = run_plan(&m, op);
            let pts = cut_samples(&moves);
            assert!(!pts.is_empty(), "{label} {by:?} ramp={ramp}: no cut moves");
            let mut max_x = f64::NEG_INFINITY;
            for &p in &pts {
                max_x = max_x.max(p[0]);
                let clear = cutter_clearance_to_mesh(p, radius, corner, &full_mesh);
                assert!(
                    clear >= -0.005,
                    "{label} {by:?}: point {p:?} gouges surface by {clear} mm"
                );
            }
            let has_arc = moves
                .iter()
                .any(|m| m.kind == MoveKind::Cut && matches!(m.curve, Curve::Arc { .. } | Curve::Helix { .. }));
            (max_x, plan.report().contour_window.is_some(), has_arc)
        };

        let (whole_max_x, whole_win, _) = run_case(None, false);
        assert!(whole_win, "{label}: whole-cutter case should window");
        assert!(
            whole_max_x <= 26. - radius + 1e-6,
            "{label}: whole-cutter cut reached x={whole_max_x} (> {})",
            26. - radius
        );

        let (center_max_x, center_win, _) = run_case(Some(ContainBy::Center), false);
        assert!(center_win, "{label}: center case should window");
        assert!(
            center_max_x <= 26. + 1e-6 && center_max_x > 26. - radius + 0.5,
            "{label}: center cut max_x={center_max_x} expected in ({}, 26]",
            26. - radius + 0.5
        );

        // Ramp on partially-contained open runs also succeeds without refusal.
        let (ramp_max_x, ramp_win, _) = run_case(None, true);
        assert!(ramp_win && ramp_max_x <= 26. - radius + 1e-6);
    }
}

/// Under a containment, `unreached_material` reports real narrow gaps inside
/// `W` identically to unwindowed planning, omits distant gaps outside `W`, and
/// never reports artificial gaps where the cut window slices another feature.
#[test]
fn unreached_material_reports_only_gaps_in_containment_and_no_window_edge_artifacts() {
    // 120 x 60 plate:
    // - Inside W = [5, 5, 40, 45]: a block with a 3 mm narrow slot (X 18.5..21.5),
    //   narrower than the 4 mm cutter.
    // - Straddling the cut-window boundary ∂Q (around X 44..48): a wide boss
    //   sliced by ∂Q (must not create spurious unreached_material).
    // - Far outside W (X 80..110): another 3 mm narrow slot (must not be reported).
    let single_slot_tris = [
        rect_quad(0., 120., 0., 60., 2.),
        box_prism(10., 18.5, 12., 38., 2., 10.),
        box_prism(21.5, 30., 12., 38., 2., 10.),
    ]
    .concat();
    let multi_tris = [
        single_slot_tris.clone(),
        // Feature straddling Q's right edge (~x = 44.1):
        frustum([47., 25.], 6., 5., 2., 10., 32),
        // Distant narrow 3 mm slot far outside W:
        box_prism(80., 88.5, 12., 38., 2., 10.),
        box_prism(91.5, 100., 12., 38., 2., 10.),
    ]
    .concat();

    let single_mesh = SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: single_slot_tris.into(),
        surface_error_mm: 0.,
        source: serde_json::json!({"model": "single slot"}),
    };
    let multi_mesh = SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: multi_tris.into(),
        surface_error_mm: 0.,
        source: serde_json::json!({"model": "multi slot + window-edge feature"}),
    };
    let contain = rect_region("slot_window", 5., 5., 35., 45.);

    for (label, shape) in [
        ("flat", serde_json::json!({"kind": "flat"})),
        (
            "bull",
            serde_json::json!({"kind": "bull", "corner_radius_mm": 0.5}),
        ),
    ] {
        // Baseline unwindowed single-slot run.
        let m_base = manifest(
            shape.clone(),
            4.0,
            [120., 60., 12.],
            single_mesh.clone(),
            9.5,
            7.,
            1.,
        );
        let Operation::Waterline(op_base) = m_base.operations[0].clone() else {
            panic!("fixture");
        };
        let (_, base_plan) = run_plan(&m_base, op_base);
        let base_gaps = &base_plan.report().unreached_material;
        assert_eq!(base_gaps.len(), 1, "{label}: baseline gap: {base_gaps:?}");

        // Windowed run on the multi-feature plate.
        let m_win = manifest(shape, 4.0, [120., 60., 12.], multi_mesh.clone(), 9.5, 7., 1.);
        let Operation::Waterline(mut op_win) = m_win.operations[0].clone() else {
            panic!("fixture");
        };
        op_win.limits = Some(Limits {
            contain: Some(contain.clone()),
            avoid: vec![],
        });
        let (_, win_plan) = run_plan(&m_win, op_win);
        let report = win_plan.report();
        assert!(
            report.contour_window.is_some(),
            "{label}: expected contour_window"
        );
        let win_gaps = &report.unreached_material;
        assert_eq!(
            win_gaps.len(),
            1,
            "{label}: expected only the slot inside W, got {win_gaps:?}"
        );
        assert_eq!(win_gaps[0].levels_z_mm, base_gaps[0].levels_z_mm);
        assert!(
            (win_gaps[0].min_mm[0] - base_gaps[0].min_mm[0]).abs() < 0.05
                && (win_gaps[0].max_mm[0] - base_gaps[0].max_mm[0]).abs() < 0.05
                && (win_gaps[0].width_mm[0] - base_gaps[0].width_mm[0]).abs() < 0.05
                && (win_gaps[0].width_mm[1] - base_gaps[0].width_mm[1]).abs() < 0.05,
            "{label}: windowed gap {:?} diverged from baseline {:?}",
            win_gaps[0],
            base_gaps[0]
        );
    }
}

/// With `ramp=true` no level after the first starts with a plunge into material, on closed loops and on runs cut out of
/// them by the containment, and what is left is what the flat levels leave.
#[test]
fn a_run_cut_out_by_the_containment_ramps_down_and_never_plunges() {
    let mut tris = rect_quad(0., 100., 0., 60., 1.);
    tris.extend(box_prism(12., 36., 20., 40., 1., 9.));
    tris.extend(frustum([25., 48.], 3., 3., 1., 9., 24));
    let mesh = SurfaceMesh {
        version: 1,
        units: "mm".into(),
        triangles: tris.into(),
        surface_error_mm: 0.,
        source: serde_json::json!({"model": "straight walls"}),
    };
    let cancel = never();
    for shape in [
        serde_json::json!({"kind": "flat"}),
        serde_json::json!({"kind": "bull", "corner_radius_mm": 0.5}),
    ] {
        for (label, region) in [
            ("closed", rect_region("all", 2., 2., 60., 58.)),
            ("cut out", rect_region("part", 2., 10., 27., 50.)),
            ("two short runs", rect_region("strip", 2., 27., 60., 33.)),
        ] {
            let mut left = vec![];
            for ramp in [false, true] {
                let m = manifest(shape.clone(), 4., [100., 60., 9.], mesh.clone(), 8.5, 2.5, 2.);
                let Operation::Waterline(mut op) = m.operations[0].clone() else {
                    panic!("fixture");
                };
                op.limits = Some(Limits { contain: Some(region.clone()), avoid: vec![] });
                op.ramp = ramp;
                let spec = m.stock.height().unwrap();
                let mut plan =
                    WaterlinePlan::prepare(op, &m.tools[0], spec, m.initial_position_mm, 1, &cancel).unwrap();
                let tool = m.tools[0].prepare().unwrap();
                let mut stock = Stock::new(spec.clone()).unwrap();
                let (mut cuts, mut steepest) = (0, 0f64);
                while let Some(motion) = plan.next_motion_with_stock(&stock, &cancel).unwrap() {
                    let delta = stock.preview_sweep(&tool, &motion, 1., m.sweep, &cancel).unwrap();
                    let (a, b) = (motion.curve.start(), motion.curve.end());
                    let level = (a[0] - b[0]).hypot(a[1] - b[1]);
                    if b[2] < a[2] && level == 0. && b[2] < 8.4 && ramp {
                        let deep = delta.changes().iter().map(|c| c.before.upper_mm - c.after.upper_mm).fold(0., f64::max);
                        assert!(deep < 0.02, "{label}: plunges {deep} mm into material at Z{}", b[2]);
                    } else if b[2] < a[2] && level > 0. {
                        let along = motion.curve.prepare(1e-5).unwrap().length_mm();
                        steepest = steepest.max(((a[2] - b[2]) / along).asin().to_degrees());
                    }
                    cuts += usize::from(motion.kind == MoveKind::Cut);
                    stock.apply_delta(&delta).unwrap();
                }
                assert!(cuts > 0, "{label}");
                if ramp {
                    // A closed loop goes down over its whole length; a run at the ramp's own 3 degrees.
                    let most = if label == "closed" { 4. } else { 3.01 };
                    assert!(steepest > 0. && steepest <= most, "{label}: {steepest} degrees");
                }
                left.push(stock);
            }
            for (a, b) in left[0].cells().iter().zip(left[1].cells()) {
                assert!((a.upper_mm - b.upper_mm).abs() < 0.02, "{label}: {} and {} left", a.upper_mm, b.upper_mm);
            }
        }
    }
}
