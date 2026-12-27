use camlib::{dexel::*, facing::FacingPlan, motion::*, pocket::Operation, stock::*, stream::StreamManifest, tool::{*, rotational::*}};

/// A run nobody stops: one type for every call, so that the engine is compiled
/// for it once (`main.rs`).
const NEVER: fn() -> bool = || false;

fn frustum(z: [f64; 2], inner: [f64; 2], outer: [f64; 2]) -> ProfileRegion {
    ProfileRegion::AnnularFrustum { z_mm: z, inner_radius_mm: inner, outer_radius_mm: outer }
}
fn tool(round: bool) -> ToolAssembly {
    let cutting = if round {
        ProfileRegion::CircularRing { center_rz_mm: [4., 1.], radius_mm: 1., z_mm: [0., 2.] }
    } else { frustum([0., 2.], [2.; 2], [4., 6.]) };
    ToolAssembly {
        id: "mill".into(),
        cutter: Cutter {
            id: "inserted".into(), name: "synthetic indexable cutter".into(),
            shape: CutterShape::Indexable { milling: Box::new(IndexableMilling {
                family: if round { MillingFamily::HighFeed } else { MillingFamily::Face },
                geometry: IndexableGeometry {
                    inserts: vec![MountedInsertGroup { id: "inserts".into(), count: 3, cutting: RotationalProfile { regions: vec![cutting] } }],
                    noncutting: RotationalProfile { regions: vec![frustum([2.5, 10.], [0.; 2], [5.; 2])] },
                },
                max_depth_of_cut_mm: 1., max_ramp_angle_deg: 3.,
                helical_hole_diameter_mm: Some([14., 18.]),
            }) },
            diameter_mm: if round { 10. } else { 12. }, cutting_length_mm: 2., overall_length_mm: 30.,
            shank_diameter_mm: 6., flutes: 3, center_cutting: false, material: "declared".into(), neck: None,
        },
        stickout_mm: 15., gauge_length_mm: 40.,
        holders: vec![HolderSection { z_min_mm: 15., z_max_mm: 40., radius_min_mm: 6., radius_max_mm: 6. }],
    }
}
fn spec() -> StockSpec {
    StockSpec { version: 1, units: "mm".into(), min_mm: [-10., -8., 0.], max_mm: [10., 8., 6.], cell_size_mm: 0.25, max_cells: 100_000 }
}
fn motion(a: Vec3, b: Vec3) -> Motion {
    Motion { id: 1, operation: "cut".into(), tool: "mill".into(), kind: MoveKind::Cut, curve: Curve::Line { start: a, end: b }, feed_mm_min: Some(500.), axis: Default::default() }
}
fn sweep(stock: &mut Stock, tool: &ToolAssembly, motion: &Motion) {
    let delta = stock.preview_sweep(&tool.prepare().unwrap(), motion, 1., SweepOptions::default(), &NEVER).unwrap();
    stock.apply_delta(&delta).unwrap();
}
fn at(stock: &Stock, x: f64, y: f64) -> HeightBounds {
    let [dx, dy] = stock.cell_widths_mm();
    let i = ((x - stock.spec().min_mm[0]) / dx) as usize;
    let j = ((y - stock.spec().min_mm[1]) / dy) as usize;
    stock.cells()[j * stock.dimensions()[0] + i]
}

#[test]
fn short_insert_ring_cut_preserves_the_center_in_both_stock_models() {
    for round in [false, true] {
        let t = tool(round);
        let m = motion([0., 0., 5.5], [0.01, 0., 5.5]);
        let mut h = Stock::new(spec()).unwrap();
        sweep(&mut h, &t, &m);
        assert_eq!(at(&h, 0., 0.).lower_mm, 6.);
        assert_eq!(at(&h, 0., 0.).upper_mm, 6.);
        let s = spec();
        let mut d = DexelStock::new(DexelStockSpec { version: 1, units: "mm".into(), model: DexelModel::TriDexel,
            min_mm: s.min_mm, max_mm: s.max_mm, cell_size_mm: s.cell_size_mm, max_rays: 100_000, max_intervals: 1_000_000,
            blank: None, }).unwrap();
        let delta = d.preview_sweep(&t.prepare().unwrap(), &m, 1., SweepOptions::default(), &NEVER).unwrap();
        d.apply_delta(&delta).unwrap();
        assert_eq!(at(d.view(), 0., 0.).lower_mm, 6.);
        assert_eq!(at(d.view(), 0., 0.).upper_mm, 6.);
        assert!(h.volume().removed_lower_mm3 > 0.);
        assert!(d.volume().removed_lower_mm3 > 0.);
    }
}

#[test]
fn long_rows_enclose_the_analytic_shoulder_and_curved_floor() {
    for round in [false, true] {
        let mut stock = Stock::new(spec()).unwrap();
        sweep(&mut stock, &tool(round), &motion([-20., 0., 5.25], [20., 0., 5.25]));
        for (i, cell) in stock.cells().iter().enumerate() {
            let [x, y] = stock.cell_center(i).unwrap();
            if x.abs() > 8. { continue; }
            let height = |v: f64| {
                let rise = if round {
                    let d = (v.abs() - 4.).max(0.);
                    if d >= 1. { return 6.; }
                    1. - (1. - d * d).sqrt()
                } else { (v.abs() - 4.).max(0.) };
                (5.25 + rise).min(6.)
            };
            let low = height((y.abs() - 0.125).max(0.));
            let high = height(y.abs() + 0.125);
            assert!(cell.lower_mm <= low + 1e-10, "{round} {x} {y}: {cell:?} low {low}");
            assert!(cell.upper_mm >= high - 1e-10, "{round} {x} {y}: {cell:?} high {high}");
            if y.abs() < 3.5 { assert!(cell.upper_mm < 5.251, "{cell:?}"); }
        }
        let target = camlib::material::Target {
            version: 1, units: "mm".into(), id: "floor".into(), revision: "1".into(),
            machining_region: rectangle([-8., -5., 8., 5.]), floor_z_mm: 5.25, floor_error_mm: 0.,
        }.prepare(camlib::material::Options { scope_to_region: true, ..Default::default() }).unwrap();
        let report = target.check_stock(&stock, &NEVER).unwrap();
        assert!(report.complete);
        assert!(report.residual.definite_cells > 0, "actual shoulder/curved-floor residual must be reported");
        assert_eq!(report.gouge.definite_cells, 0);
    }
}

fn rectangle(xy: [f64;4]) -> camlib::planar::PlanarRegion {
    use camlib::planar::*;
    PlanarRegion { version: 1, units: "mm".into(), name: "rectangle".into(), boundary_error_mm: 0., source: serde_json::Value::Null,
        components: vec![Component { outer: Boundary { vertices: vec![[xy[0],xy[1],0.],[xy[2],xy[1],0.],[xy[2],xy[3],0.],[xy[0],xy[3],0.]] }, holes: vec![] }] }
}

#[test]
fn fixture_checks_include_the_body_but_do_not_fill_the_insert_center() {
    use camlib::verification::*;
    let t = tool(false).prepare().unwrap();
    for (z, expected) in [([1., 1.5], Status::Clear), ([3., 4.], Status::Violation)] {
        let scene = Scene { version: 1, units: "mm".into(), id: "fixture".into(), revision: "1".into(), work_to_machine: WorkFrame::identity(), machine: None,
            bodies: vec![Prism { id: "fixture".into(), role: BodyRole::Fixture, representation: Representation::SolidPrism,
                footprint: rectangle([-0.5,-0.5,0.5,0.5]), z_min_mm:z[0], z_max_mm:z[1], z_error_mm:0. }] }
            .prepare(Options::default()).unwrap();
        let report = scene.verify_motion(&t, &motion([0.,0.,0.],[0.1,0.,0.]), &NEVER).unwrap();
        assert_eq!(report.status, expected, "{report:?}");
    }
}

#[test]
fn all_three_dexel_grids_enclose_the_analytic_swept_ring() {
    let t = tool(false);
    let s = spec();
    let mut d = DexelStock::new(DexelStockSpec { version: 1, units: "mm".into(), model: DexelModel::TriDexel,
        min_mm: s.min_mm, max_mm: s.max_mm, cell_size_mm: 0.5, max_rays: 100_000, max_intervals: 1_000_000,
            blank: None, }).unwrap();
    let m = motion([-2., 0., 5.25], [2., 0., 5.25]);
    let delta = d.preview_sweep(&t.prepare().unwrap(), &m, 1., SweepOptions::default(), &NEVER).unwrap();
    d.apply_delta(&delta).unwrap();
    let grid = d.grid();
    let mut cleared = [0;3];
    for axis in 0..3 {
        let [u,v] = DexelGrid::cross(axis);
        for (i,ray) in d.rays(axis).iter().enumerate() {
            let c = d.ray_center(axis,i);
            for offset in [-0.49,0.,0.49] {
                for j in 1..80 {
                    let mut p = [0.;3];
                    p[u] = c[0]+offset*grid.step_mm[u];
                    p[v] = c[1]-offset*grid.step_mm[v];
                    p[axis] = s.min_mm[axis]+(s.max_mm[axis]-s.min_mm[axis])*(j as f64/80.);
                    // Exact line-sweep condition: radial distance ranges
                    // continuously from nearest segment point to farther end.
                    let h = p[2]-5.25;
                    let near2 = (p[0]-p[0].clamp(-2.,2.)).powi(2)+p[1]*p[1];
                    let far2 = (p[0]+2.).powi(2).max((p[0]-2.).powi(2))+p[1]*p[1];
                    let cut = (0. ..=2.).contains(&h) && near2 <= (4.+h).powi(2) && far2 >= 4.;
                    let contains = |spans: &Spans| spans.as_slice().iter().any(|s| s[0]<=p[axis] && p[axis]<=s[1]);
                    if contains(&ray.certain) { assert!(!cut, "certain material was cut: axis {axis}, {p:?}"); }
                    if !contains(&ray.possible) { cleared[axis]+=1; assert!(cut, "uncut material erased: axis {axis}, {p:?}"); }
                }
            }
        }
    }
    assert!(cleared.iter().all(|n| *n>100), "{cleared:?}");
}

#[test]
fn facing_multiple_insert_depth_layers_removes_the_whole_top() {
    let fixture: StreamManifest = serde_json::from_str(include_str!("../fixtures/operations/facing.json")).unwrap();
    let Operation::Facing(mut op) = fixture.operations[0].clone() else { panic!() };
    op.tool = "mill".into(); op.floor_z_mm = 3.; op.stepdown_mm = 0.5; op.stepover_mm = 4.; op.clearance_z_mm = 12.;
    op.edge_overlap_mm = Some(1.);
    let t = tool(false);
    let mut stock = Stock::new(spec()).unwrap();
    let mut plan = FacingPlan::prepare(op.clone(), &t, stock.spec(), [0., 0., 12.], 1, &NEVER).unwrap();
    while let Some(m) = plan.next_motion_with_stock(&stock, &NEVER).unwrap() { sweep(&mut stock, &t, &m); }
    for cell in stock.cells() {
        assert!(cell.lower_mm <= 3. && cell.upper_mm <= 3.001, "{cell:?}");
    }
    op.stepdown_mm = 1.5;
    let error = FacingPlan::prepare(op, &t, stock.spec(), [0., 0., 12.], 1, &NEVER).err().unwrap();
    assert!(error.contains("max_depth_of_cut_mm"), "{error}");
}

#[test]
fn supplied_moves_cannot_bypass_depth_plunge_or_body_limits() {
    let stock = Stock::new(spec()).unwrap();
    let t = tool(false);
    for (m, reason) in [
        (motion([-20., 0., 4.8], [20., 0., 4.8]), "max_depth_of_cut_mm"),
        (motion([0., 0., 6.1], [0., 0., 5.5]), "cannot plunge"),
        (motion([-8., 0., 6.1], [8., 0., 5.]), "max_ramp_angle_deg"),
    ] {
        let error = stock.preview_sweep(&t.prepare().unwrap(), &m, 1., SweepOptions::default(), &NEVER).err().unwrap();
        assert!(error.contains(reason), "{reason}: {error}");
    }
    let mut low_body = t;
    if let CutterShape::Indexable { milling } = &mut low_body.cutter.shape {
        milling.geometry.noncutting.regions = vec![frustum([0.25, 10.], [0.; 2], [5.; 2])];
    }
    let error = stock.preview_sweep(&low_body.prepare().unwrap(), &motion([-20., 0., 5.5], [20., 0., 5.5]), 1., SweepOptions::default(), &NEVER).err().unwrap();
    assert!(error.contains("noncutting body"), "{error}");
    assert_eq!(stock.generation(), 0);
}

#[test]
fn helical_entry_checks_machined_hole_diameter_and_actual_stock() {
    let stock = Stock::new(spec()).unwrap();
    let t = tool(false).prepare().unwrap();
    // Radius 1 would pass if the minimum were checked with the maximum
    // 12 mm cutter diameter. Its floor-cutting diameter is only 8 mm.
    for (radius, allowed) in [(3., true), (0.5, false), (1., false), (4., false)] {
        let m = Motion {
            curve: Curve::Helix {
                start: [radius,0.,6.01], end: [radius,0.,5.5], center: [0.,0.,6.01],
                plane: Plane::Xy, sweep_rad: std::f64::consts::TAU,
            },
            ..motion([0.;3],[0.;3])
        };
        let result = stock.preview_sweep(&t,&m,1.,SweepOptions::default(),&NEVER);
        if allowed {
            assert!(result.is_ok(), "{}", result.err().unwrap_or_default());
        } else {
            let error = result.err().unwrap();
            assert!(error.contains("helical_hole_diameter_mm"), "{error}");
        }
    }
}

#[test]
fn annular_sweeps_do_not_establish_global_heightfield_departure_proofs() {
    let mut stock = Stock::new(spec()).unwrap();
    let t = tool(false);
    sweep(&mut stock, &t, &motion([0.,0.,5.5],[0.01,0.,5.5]));
    let mut flat = t;
    flat.cutter.shape = CutterShape::Flat;
    flat.cutter.cutting_length_mm = 10.;
    let m = motion([-20.,0.,5.],[20.,0.,5.]);
    sweep(&mut stock,&flat,&m);
    assert!(!stock.departs_clear("mill",m.curve.end()));
}

#[test]
fn annular_quarter_arc_at_a_previously_cut_cell_boundary() {
    // Isolate the one cell affected on the fifth level of indexable-roughing.
    let stock = Stock::from_snapshot(StockSnapshot {
        spec: StockSpec {
            min_mm: [-0.25, -3.75, 0.],
            max_mm: [0., -3.5, 6.],
            ..spec()
        },
        generation: 0,
        cells: vec![HeightBounds { lower_mm: 3.5149039258643247, upper_mm: 3.6608631225419495 }],
    }).unwrap();
    let start = [-0.00032, -8.001282548341209, 3.5];
    let end = [-5.0012825483412096, -3.0003200000000003, 3.5];
    let m = Motion {
        curve: Curve::Arc { start, end, center: [-0.0003200000000012082, -3.0003200000000003, 3.5],
            plane: Plane::Xy, sweep_rad: -1.5707963267948968 },
        ..motion(start, end)
    };
    let delta = stock.preview_sweep(&tool(true).prepare().unwrap(), &m, 1., SweepOptions::default(), &NEVER).unwrap();
    assert!(delta.changes().is_empty(), "{:?}", delta.changes());
}

/// #611: a roughing stepdown equal to the indexable cutter's published maximum depth of cut is accepted. Each layer's
/// top carries its stock proof's 16-tolerance guard, and that guard is not depth of cut; every move is still swept
/// through the per-move engagement check against the stock (`stock::indexable`). Independently of that check, the cut
/// levels are the stepdown's: no layer is more than the maximum depth of cut below the one above (or the stock top).
/// A stepdown 0.01 mm over the maximum is still refused.
#[test]
fn roughing_at_the_maximum_depth_of_cut_plans_and_one_over_it_is_refused() {
    use camlib::operation::OperationPlan;
    let cancel = std::sync::atomic::AtomicBool::new(false);
    let base: StreamManifest =
        serde_json::from_str(include_str!("../fixtures/operations/roughing-indexable-max-depth.json")).unwrap();
    for (stepdown, plans) in [(1.0, true), (1.01, false)] {
        let mut m = base.clone();
        let camlib::pocket::Operation::Roughing(op) = &mut m.operations[0] else { panic!("a roughing fixture") };
        op.stepdown_mm = stepdown;
        let prepared = m.tools[0].prepare().unwrap();
        let mut stock = Stock::new(m.stock.height().unwrap().clone()).unwrap();
        let mut levels: Vec<f64> = Vec::new();
        let outcome = (|| -> Result<(), String> {
            let mut plan = OperationPlan::prepare_with_stock(
                m.operations[0].clone(),
                &m.tools[0],
                &stock,
                m.initial_position_mm,
                1,
                &cancel,
            )?;
            while let Some(motion) = plan.next_motion_with_stock(&stock, &cancel)? {
                let (a, b) = (motion.curve.start(), motion.curve.end());
                if motion.kind == MoveKind::Cut && a[2] == b[2] && !levels.iter().any(|z| (z - a[2]).abs() < 1e-3) {
                    levels.push(a[2]);
                }
                let delta = stock.preview_sweep(&prepared, &motion, 1., m.sweep, &cancel)?;
                stock.apply_delta(&delta)?;
            }
            Ok(())
        })();
        if plans {
            outcome.unwrap();
            levels.sort_by(|a, b| b.total_cmp(a));
            assert_eq!(levels.len(), 3, "{levels:?}");
            for (above, level) in std::iter::once(6.).chain(levels.iter().copied()).zip(&levels) {
                assert!(above - level <= 1. + 1e-3, "{above} -> {level}: {levels:?}");
            }
            assert!((levels[2] - 3.).abs() < 1e-3, "{levels:?}");
        } else {
            let error = outcome.unwrap_err();
            assert!(error.contains("max_depth_of_cut_mm") || error.contains("cutting length"), "{error}");
        }
    }
}

fn dexel_spec(min_mm: Vec3, max_mm: Vec3, cell_size_mm: f64) -> DexelStockSpec {
    DexelStockSpec {
        version: 1,
        units: "mm".into(),
        model: DexelModel::TriDexel,
        min_mm,
        max_mm,
        cell_size_mm,
        max_rays: 200_000,
        max_intervals: 2_000_000,
        blank: None,
    }
}

fn sweep_dexel(stock: &mut DexelStock, tool: &PreparedAssembly, motion: &Motion) -> Result<(), String> {
    let delta = stock.preview_sweep(tool, motion, 1., SweepOptions::default(), &NEVER)?;
    stock.apply_delta(&delta)
}

#[test]
fn linear_ramp_reversal_and_exit_rules_in_height_and_dexel_stock() {
    let big = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., 0.],
        max_mm: [25., 20., 6.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    };
    for round in [false, true] {
        let t = tool(round);
        let prepared = t.prepare().unwrap();
        let r_center = if round { 4. } else { 2. };
        let d_center = 2. * r_center;
        // Slope = 0.4 / 16 = 0.025 (1.432 deg <= 3 deg); Sandvik lift h = d_center * 0.025.
        let ramp = motion([-8., 0., 6.02], [8., 0., 5.62]);
        let lift_h = d_center * (0.4 / 16.);

        // 1. Immediate unlifted 180-deg reversal (level and descending) refused in both stock models.
        for bad_next in [
            motion([8., 0., 5.62], [-8., 0., 5.62]),
            motion([8., 0., 5.62], [-8., 0., 5.4]),
            motion([8., 0., 5.62], [8., 10., 5.62]), // sharp 90-deg turn without clearing
            Motion {
                // Tight arc with R < r_center.
                curve: Curve::Arc {
                    start: [8., 0., 5.62],
                    end: [9., 1., 5.62],
                    center: [8., 1., 5.62],
                    plane: Plane::Xy,
                    sweep_rad: std::f64::consts::FRAC_PI_2,
                },
                ..motion([8., 0., 5.62], [9., 1., 5.62])
            },
        ] {
            let mut h = Stock::new(big.clone()).unwrap();
            sweep(&mut h, &t, &ramp);
            let err = h
                .preview_sweep(&prepared, &bad_next, 1., SweepOptions::default(), &NEVER)
                .unwrap_err();
            assert!(err.contains("exit/reversal"), "height round={round}: {err}");

            let mut d = DexelStock::new(dexel_spec(big.min_mm, big.max_mm, 0.5)).unwrap();
            sweep_dexel(&mut d, &prepared, &ramp).unwrap();
            let err = d
                .preview_sweep(&prepared, &bad_next, 1., SweepOptions::default(), &NEVER)
                .unwrap_err();
            assert!(err.contains("exit/reversal"), "dexel round={round}: {err}");
        }

        // 2. Partial lift (< h) or short run-out (< d_center) then reversal refused.
        {
            let mut h = Stock::new(big.clone()).unwrap();
            sweep(&mut h, &t, &ramp);
            sweep(&mut h, &t, &motion([8., 0., 5.62], [8., 0., 5.62 + 0.4 * lift_h]));
            let err = h
                .preview_sweep(
                    &prepared,
                    &motion([8., 0., 5.62 + 0.4 * lift_h], [-8., 0., 5.62 + 0.4 * lift_h]),
                    1.,
                    SweepOptions::default(),
                    &NEVER,
                )
                .unwrap_err();
            assert!(err.contains("exit/reversal"), "partial lift round={round}: {err}");
        }
        {
            let mut h = Stock::new(big.clone()).unwrap();
            sweep(&mut h, &t, &ramp);
            let short = 0.5 * d_center;
            sweep(&mut h, &t, &motion([8., 0., 5.62], [8. + short, 0., 5.62]));
            let err = h
                .preview_sweep(
                    &prepared,
                    &motion([8. + short, 0., 5.62], [-8., 0., 5.62]),
                    1.,
                    SweepOptions::default(),
                    &NEVER,
                )
                .unwrap_err();
            assert!(err.contains("exit/reversal"), "short run-out round={round}: {err}");
        }

        // 3. Full level collinear run-out >= d_center then 180-deg reversal admitted in both models.
        {
            let runout = motion([8., 0., 5.62], [8. + d_center + 0.05, 0., 5.62]);
            let rev = motion([8. + d_center + 0.05, 0., 5.62], [-8., 0., 5.62]);
            let mut h = Stock::new(big.clone()).unwrap();
            sweep(&mut h, &t, &ramp);
            sweep(&mut h, &t, &runout);
            sweep(&mut h, &t, &rev);
            let mut d = DexelStock::new(dexel_spec(big.min_mm, big.max_mm, 0.5)).unwrap();
            sweep_dexel(&mut d, &prepared, &ramp).unwrap();
            sweep_dexel(&mut d, &prepared, &runout).unwrap();
            sweep_dexel(&mut d, &prepared, &rev).unwrap();
        }

        // 4. Full Sandvik lift >= h then 180-deg reversal admitted in both models.
        {
            let z_up = 5.62 + lift_h + 0.02;
            let lift = Motion {
                kind: MoveKind::Retract,
                ..motion([8., 0., 5.62], [8., 0., z_up])
            };
            let rev = motion([8., 0., z_up], [-8., 0., z_up]);
            let mut h = Stock::new(big.clone()).unwrap();
            sweep(&mut h, &t, &ramp);
            sweep(&mut h, &t, &lift);
            sweep(&mut h, &t, &rev);
            let mut d = DexelStock::new(dexel_spec(big.min_mm, big.max_mm, 0.5)).unwrap();
            sweep_dexel(&mut d, &prepared, &ramp).unwrap();
            sweep_dexel(&mut d, &prepared, &lift).unwrap();
            sweep_dexel(&mut d, &prepared, &rev).unwrap();
        }

        // 5. Smooth tangent level arc (R >= r_center, |sweep| <= pi, chord >= d_center) clears ridge.
        {
            let arc_r = d_center; // 90-deg chord = R * sqrt(2) > d_center
            let arc = Motion {
                curve: Curve::Arc {
                    start: [8., 0., 5.62],
                    end: [8. + arc_r, arc_r, 5.62],
                    center: [8., arc_r, 5.62],
                    plane: Plane::Xy,
                    sweep_rad: std::f64::consts::FRAC_PI_2,
                },
                ..motion([8., 0., 5.62], [8. + arc_r, arc_r, 5.62])
            };
            let next = motion([8. + arc_r, arc_r, 5.62], [8. + arc_r, -5., 5.62]);
            let mut h = Stock::new(big.clone()).unwrap();
            sweep(&mut h, &t, &ramp);
            sweep(&mut h, &t, &arc);
            sweep(&mut h, &t, &next);
        }
    }

    // 6. Zero max_ramp_angle_deg, low noncutting body, and excessive depth on linear ramp refused.
    let mut zero_ramp = tool(false);
    if let CutterShape::Indexable { milling } = &mut zero_ramp.cutter.shape {
        milling.max_ramp_angle_deg = 0.;
    }
    let h = Stock::new(big.clone()).unwrap();
    let err = h
        .preview_sweep(
            &zero_ramp.prepare().unwrap(),
            &motion([-8., 0., 6.02], [8., 0., 5.9]),
            1.,
            SweepOptions::default(),
            &NEVER,
        )
        .unwrap_err();
    assert!(err.contains("max_ramp_angle_deg"), "{err}");

    let mut low_body = tool(false);
    if let CutterShape::Indexable { milling } = &mut low_body.cutter.shape {
        milling.geometry.noncutting.regions = vec![frustum([0.2, 10.], [0.; 2], [5.; 2])];
    }
    let err = h
        .preview_sweep(
            &low_body.prepare().unwrap(),
            &motion([-8., 0., 6.02], [8., 0., 5.62]),
            1.,
            SweepOptions::default(),
            &NEVER,
        )
        .unwrap_err();
    assert!(err.contains("noncutting body"), "{err}");

    // Deep linear ramp within 3 deg (1.5 mm over 40 mm = 2.15 deg) still refused for max_depth_of_cut_mm.
    let err = h
        .preview_sweep(
            &tool(false).prepare().unwrap(),
            &motion([-20., 0., 6.02], [20., 0., 4.52]),
            1.,
            SweepOptions::default(),
            &NEVER,
        )
        .unwrap_err();
    assert!(err.contains("max_depth_of_cut_mm"), "{err}");
}

#[test]
fn sloped_linear_ramp_sweep_encloses_floor_and_preserves_end_center_ridge() {
    let mut stock = Stock::new(StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-12., -8., 0.],
        max_mm: [12., 8., 6.],
        cell_size_mm: 0.25,
        max_cells: 100_000,
    })
    .unwrap();
    let t = tool(false);
    // 0.5 mm drop over 16 mm (slope = 0.03125, angle = 1.79 deg <= 3 deg).
    sweep(&mut stock, &t, &motion([-8., 0., 6.0], [8., 0., 5.5]));
    // Interior swept cell at (0, 0) was passed by trailing edge (r in [2, 4]) after x=0:
    // upper_mm must be lowered well below 6.0 while enclosing the analytic cut height.
    let mid = at(&stock, 0., 0.);
    assert!(mid.upper_mm < 5.75, "expected sloped certain removal at center: {mid:?}");
    assert!(mid.lower_mm <= mid.upper_mm);
    // At the ramp endpoint (8, 0), the noncutting center hole (r < 2) was last touched by
    // the leading inner edge around x = 6 (z = 5.5625): upper_mm must retain the uncut ridge.
    let end_center = at(&stock, 8., 0.);
    assert!(end_center.upper_mm > 5.55, "end center ridge must not be erased: {end_center:?}");
}

#[test]
fn pocket_and_contour_ramp_entry_plan_and_sweep_in_both_stock_models() {
    use camlib::{
        contour::{ContourOperation, ContourPlan},
        pocket::{PocketEntry, PocketOperation, PocketPlan, RampEntry},
    };
    let big = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., 0.],
        max_mm: [25., 20., 6.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    };
    let pocket_region = rectangle([-22., -18., 22., 18.]);
    let contour_region = rectangle([-8., -6., 8., 6.]);

    for round in [false, true] {
        let mut t = tool(round);
        if round
            && let CutterShape::Indexable { milling } = &mut t.cutter.shape
        {
            milling.max_depth_of_cut_mm = 2.;
        }
        let prepared = t.prepare().unwrap();

        // 1. Pocket with multi-layer RampEntry (height-field + tri-dexel).
        let pop = PocketOperation {
            id: "pocket".into(),
            tool: "mill".into(),
            region: pocket_region.clone(),
            top_z_mm: 6.,
            floor_z_mm: 5.,
            stepdown_mm: 0.5,
            stepover_mm: 3.,
            clearance_z_mm: 12.,
            retract_z_mm: None,
            feed_z_mm: None,
            radial_allowance_mm: 0.,
            bottom_allowance_mm: 0.,
            feed_mm_min: 500.,
            plunge_mm_min: 100.,
            link_feed_mm_min: None,
            spindle_rpm: 1000.,
            tool_number: 1,
            length_register: 1,
            work_offset: 1,
            coolant: camlib::motion::Coolant::Flood,
            entry: Some(PocketEntry::Ramp(RampEntry {
                angle_rad: 2_f64.to_radians(),
                min_length_mm: Some(5.),
                feed_mm_min: Some(120.),
            })),
            rest_tolerance_mm: None,
            max_stay_down_mm: None,
            tolerance_mm: 1e-5,
            rows_by_area: false,
            boundary_clockwise: None,
            wall_passes: None,
            limits: None,
        };
        let mut h = Stock::new(big.clone()).unwrap();
        let mut d = DexelStock::new(dexel_spec(big.min_mm, big.max_mm, 0.5)).unwrap();
        let mut plan = PocketPlan::prepare(pop.clone(), &t, &big, [0., 0., 12.], 1, &NEVER).unwrap();
        let mut ramp_moves = 0usize;
        while let Some(m) = plan.next_motion_with_stock(&h, &NEVER).unwrap() {
            let (a, b) = (m.curve.start(), m.curve.end());
            if matches!(m.curve, Curve::Line { .. }) && b[2] < a[2] {
                let horiz = (b[0] - a[0]).hypot(b[1] - a[1]);
                if horiz > 0. {
                    ramp_moves += 1;
                    let deg = (a[2] - b[2]).atan2(horiz).to_degrees();
                    assert!(deg <= 2. + 1e-6, "ramp angle {deg} > 2 deg");
                }
            }
            sweep(&mut h, &t, &m);
            sweep_dexel(&mut d, &prepared, &m).unwrap();
        }
        assert!(ramp_moves > 0, "expected linear ramp moves in pocket");
        assert!(plan.report().ramp_entries > 0);
        assert!(plan.report().max_ramp_angle_deg.unwrap() <= 2. + 1e-6);
        assert!(h.volume().removed_lower_mm3 > 0.);
        assert!(d.volume().removed_lower_mm3 > 0.);

        let mat = camlib::material::Target {
            version: 1,
            units: "mm".into(),
            id: "pocket-floor".into(),
            revision: "1".into(),
            machining_region: pocket_region.clone(),
            floor_z_mm: 5.,
            floor_error_mm: 0.,
        }
        .prepare(camlib::material::Options {
            scope_to_region: true,
            ..Default::default()
        })
        .unwrap()
        .check_stock(&h, &NEVER)
        .unwrap();
        assert!(mat.complete);
        assert_eq!(mat.gouge.definite_cells, 0);
        assert!(mat.residual.definite_cells > 0);

        // 2. Contour with multi-lap RampEntry (height-field + tri-dexel).
        let cop = ContourOperation {
            id: "contour".into(),
            tool: "mill".into(),
            region: contour_region.clone(),
            boundaries: camlib::contour::Boundaries::Outer,
            floor_z_mm: 5.,
            stepdown_mm: 0.5,
            clearance_z_mm: 12.,
            retract_z_mm: None,
            feed_z_mm: None,
            radial_allowance_mm: 0.,
            bottom_allowance_mm: 0.,
            reverse: false,
            lead_in_mm: 2.,
            lead_out_mm: 2.,
            lead_in_arc: None,
            lead_out_arc: None,
            compensation: camlib::contour::Compensation::Computer,
            clearance_wear_mm: None,
            tabs: None,
            limits: None,
            entry: Some(PocketEntry::Ramp(RampEntry {
                angle_rad: 2_f64.to_radians(),
                min_length_mm: None,
                feed_mm_min: Some(120.),
            })),
            protect: None,
            wall_passes: None,
            feed_mm_min: 500.,
            plunge_mm_min: 100.,
            spindle_rpm: 1000.,
            tool_number: 1,
            length_register: 1,
            work_offset: 1,
            coolant: camlib::motion::Coolant::Flood,
            boundary_tolerance_mm: 0.01,
            tolerance_mm: 1e-5,
        };
        let mut hc = Stock::new(big.clone()).unwrap();
        let mut dc = DexelStock::new(dexel_spec(big.min_mm, big.max_mm, 0.5)).unwrap();
        let mut cplan = ContourPlan::prepare(cop.clone(), &t, &big, [0., 0., 12.], 1, &NEVER).unwrap();
        let mut cramp_moves = 0usize;
        while let Some(m) = cplan.next_motion_with_stock(&hc, &NEVER).unwrap() {
            let (a, b) = (m.curve.start(), m.curve.end());
            if matches!(m.curve, Curve::Line { .. }) && b[2] < a[2] {
                let horiz = (b[0] - a[0]).hypot(b[1] - a[1]);
                if horiz > 0. {
                    cramp_moves += 1;
                    let deg = (a[2] - b[2]).atan2(horiz).to_degrees();
                    assert!(deg <= 2. + 1e-6, "contour ramp angle {deg} > 2 deg");
                }
            }
            sweep(&mut hc, &t, &m);
            sweep_dexel(&mut dc, &prepared, &m).unwrap();
        }
        assert!(cramp_moves > 0, "expected linear ramp moves in contour");
        assert!(hc.volume().removed_lower_mm3 > 0.);
        assert!(dc.volume().removed_lower_mm3 > 0.);
    }

    // 3. Planner refusals: pocket stroke too short for noncutting center clearance.
    let tiny_pocket = PocketOperation {
        id: "tiny".into(),
        tool: "mill".into(),
        region: rectangle([-7.5, -7.5, 7.5, 7.5]),
        top_z_mm: 6.,
        floor_z_mm: 5.5,
        stepdown_mm: 0.5,
        stepover_mm: 3.,
        clearance_z_mm: 12.,
        retract_z_mm: None,
        feed_z_mm: None,
        radial_allowance_mm: 0.,
        bottom_allowance_mm: 0.,
        feed_mm_min: 500.,
        plunge_mm_min: 100.,
        link_feed_mm_min: None,
        spindle_rpm: 1000.,
        tool_number: 1,
        length_register: 1,
        work_offset: 1,
        coolant: camlib::motion::Coolant::Flood,
        entry: Some(PocketEntry::Ramp(RampEntry {
            angle_rad: 2_f64.to_radians(),
            min_length_mm: Some(1.),
            feed_mm_min: None,
        })),
        rest_tolerance_mm: None,
        max_stay_down_mm: None,
        tolerance_mm: 1e-5,
        rows_by_area: false,
        boundary_clockwise: None,
        wall_passes: None,
        limits: None,
    };
    let err = PocketPlan::prepare(tiny_pocket, &tool(false), &big, [0., 0., 12.], 1, &NEVER)
        .err()
        .unwrap();
    assert!(err.contains("noncutting center clearance"), "{err}");
}

#[test]
fn arc_runout_requires_chord_not_arc_length() {
    let big = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., 0.],
        max_mm: [25., 20., 6.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    };
    let t = tool(false); // r_center = 2.0, d_center = 4.0
    let prepared = t.prepare().unwrap();
    let r_center = 2.0_f64;
    let d_center = 4.0_f64;
    let ramp = motion([-8., 0., 6.02], [8., 0., 5.62]);

    // R = 1.0 * r_center and R = 1.5 * r_center with arc length == d_center
    // have chord 2 * R * sin(d_center / (2 * R)) < d_center and MUST refuse reversal.
    for factor in [1.0_f64, 1.5] {
        let r = factor * r_center;
        let sweep_rad = d_center / r; // arc length == d_center
        let end = [8. + r * sweep_rad.sin(), r * (1. - sweep_rad.cos()), 5.62];
        let arc = Motion {
            id: 2,
            curve: Curve::Arc {
                start: [8., 0., 5.62],
                end,
                center: [8., r, 5.62],
                plane: Plane::Xy,
                sweep_rad,
            },
            ..motion([8., 0., 5.62], end)
        };
        // Immediate reversal after an arc whose chord < d_center must be refused.
        let rev = Motion {
            id: 3,
            ..motion(end, [end[0] - 5., end[1], 5.62])
        };
        let mut h = Stock::new(big.clone()).unwrap();
        sweep(&mut h, &t, &ramp);
        sweep(&mut h, &t, &arc);
        let err = h
            .preview_sweep(&prepared, &rev, 1., SweepOptions::default(), &NEVER)
            .unwrap_err();
        assert!(err.contains("exit/reversal"), "factor={factor}: {err}");
    }

    // At R = r_center, a full half-turn (sweep = pi) reaches chord == 2 * r_center == d_center
    // and admits a subsequent direction change.
    let end = [8., 2. * r_center, 5.62];
    let half_turn = Motion {
        id: 2,
        curve: Curve::Arc {
            start: [8., 0., 5.62],
            end,
            center: [8., r_center, 5.62],
            plane: Plane::Xy,
            sweep_rad: std::f64::consts::PI,
        },
        ..motion([8., 0., 5.62], end)
    };
    let turn = Motion {
        id: 3,
        ..motion(end, [end[0], end[1] + 4., 5.62])
    };
    let mut h = Stock::new(big).unwrap();
    sweep(&mut h, &t, &ramp);
    sweep(&mut h, &t, &half_turn);
    sweep(&mut h, &t, &turn);
}

#[test]
fn shallow_body_recess_splits_ramp_leg_and_insufficient_recess_refuses() {
    use camlib::{
        contour::{ContourOperation, ContourPlan},
        pocket::{PocketEntry, PocketOperation, PocketPlan, RampEntry},
    };
    let big = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., 0.],
        max_mm: [25., 20., 6.],
        cell_size_mm: 0.25,
        max_cells: 200_000,
    };

    // Shallow-recess face mill: c = 0.65 mm (clears a 0.60 mm horizontal cut since
    // 5.40 + 0.65 = 6.05 > 6.00, while leg_drop 0.61 + ridge 0.14 = 0.75 > 0.65).
    // Narrow center hub r_body = 2.0 mm (< floor cutting radius 4.0 mm).
    // Splitting the ramp leg into collinear sub-motions keeps every before-move body check clear.
    let mut shallow = tool(false);
    if let CutterShape::Indexable { milling } = &mut shallow.cutter.shape {
        milling.geometry.noncutting.regions = vec![frustum([0.65, 10.], [0.; 2], [2.0; 2])];
    }
    let pop = PocketOperation {
        id: "shallow-pocket".into(),
        tool: "mill".into(),
        region: rectangle([-22., -18., 22., 18.]),
        top_z_mm: 6.,
        floor_z_mm: 5.4,
        stepdown_mm: 0.6,
        stepover_mm: 3.,
        clearance_z_mm: 12.,
        retract_z_mm: None,
        feed_z_mm: None,
        radial_allowance_mm: 0.,
        bottom_allowance_mm: 0.,
        feed_mm_min: 500.,
        plunge_mm_min: 100.,
        link_feed_mm_min: None,
        spindle_rpm: 1000.,
        tool_number: 1,
        length_register: 1,
        work_offset: 1,
        coolant: camlib::motion::Coolant::Flood,
        entry: Some(PocketEntry::Ramp(RampEntry {
            angle_rad: 2_f64.to_radians(),
            min_length_mm: Some(5.),
            feed_mm_min: Some(120.),
        })),
        rest_tolerance_mm: None,
        max_stay_down_mm: None,
        tolerance_mm: 1e-5,
        rows_by_area: false,
        boundary_clockwise: None,
        wall_passes: None,
        limits: None,
    };
    let mut h = Stock::new(big.clone()).unwrap();
    let mut plan = PocketPlan::prepare(pop.clone(), &shallow, &big, [0., 0., 12.], 1, &NEVER).unwrap();
    let mut ramp_submoves = 0usize;
    while let Some(m) = plan.next_motion_with_stock(&h, &NEVER).unwrap() {
        let (a, b) = (m.curve.start(), m.curve.end());
        if matches!(m.curve, Curve::Line { .. }) && b[2] < a[2] && (b[0] - a[0]).hypot(b[1] - a[1]) > 0. {
            ramp_submoves += 1;
        }
        sweep(&mut h, &shallow, &m);
    }
    assert!(ramp_submoves >= 2, "expected shallow-recess ramp leg to be split into sub-motions");

    // Contour with shallow recess (recess 0.65 mm, drop 0.61 mm -> leg_drop + ridge > recess)
    // also splits its straight ramp segments and sweeps cleanly.
    let cop = ContourOperation {
        id: "shallow-contour".into(),
        tool: "mill".into(),
        region: rectangle([-8., -6., 8., 6.]),
        boundaries: camlib::contour::Boundaries::Outer,
        floor_z_mm: 5.4,
        stepdown_mm: 0.6,
        clearance_z_mm: 12.,
        retract_z_mm: None,
        feed_z_mm: None,
        radial_allowance_mm: 0.,
        bottom_allowance_mm: 0.,
        reverse: false,
        lead_in_mm: 2.,
        lead_out_mm: 2.,
        lead_in_arc: None,
        lead_out_arc: None,
        compensation: camlib::contour::Compensation::Computer,
        clearance_wear_mm: None,
        tabs: None,
        limits: None,
        entry: Some(PocketEntry::Ramp(RampEntry {
            angle_rad: 2_f64.to_radians(),
            min_length_mm: None,
            feed_mm_min: Some(120.),
        })),
        protect: None,
        wall_passes: None,
        feed_mm_min: 500.,
        plunge_mm_min: 100.,
        spindle_rpm: 1000.,
        tool_number: 1,
        length_register: 1,
        work_offset: 1,
        coolant: camlib::motion::Coolant::Flood,
        boundary_tolerance_mm: 0.01,
        tolerance_mm: 1e-5,
    };
    let mut hc = Stock::new(big.clone()).unwrap();
    let mut cplan = ContourPlan::prepare(cop.clone(), &shallow, &big, [0., 0., 12.], 1, &NEVER).unwrap();
    while let Some(m) = cplan.next_motion_with_stock(&hc, &NEVER).unwrap() {
        sweep(&mut hc, &shallow, &m);
    }
    assert!(hc.volume().removed_lower_mm3 > 0.);

    // Insufficient recess: c = 0.08 mm <= ridge = 4 * tan(2 deg) = 0.140 mm (pocket)
    // and <= ridge = 4 * (0.51 / 20) = 0.102 mm (single-lap contour) -> refused explicitly.
    let mut too_shallow = tool(false);
    if let CutterShape::Indexable { milling } = &mut too_shallow.cutter.shape {
        milling.geometry.noncutting.regions = vec![frustum([0.08, 10.], [0.; 2], [2.0; 2])];
    }
    let err = PocketPlan::prepare(pop, &too_shallow, &big, [0., 0., 12.], 1, &NEVER)
        .err()
        .unwrap();
    assert!(err.contains("body recess"), "{err}");

    let err = ContourPlan::prepare(
        ContourOperation {
            region: rectangle([-3., -2., 3., 2.]),
            floor_z_mm: 5.5,
            stepdown_mm: 0.6,
            ..cop
        },
        &too_shallow,
        &big,
        [0., 0., 12.],
        1,
        &NEVER,
    )
    .err()
    .unwrap();
    assert!(err.contains("body recess"), "{err}");
}

#[test]
fn checkpoint_save_and_restore_preserves_pending_indexable_ramp_exit() {
    use camlib::stream::{DEFAULT_FRAME_LIMIT, RunStockSpec, StreamProducer};
    let t = tool(false);
    let height_spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., 0.],
        max_mm: [25., 20., 6.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    };
    let base: StreamManifest =
        serde_json::from_str(include_str!("../fixtures/operations/facing.json")).unwrap();
    for use_dexel in [false, true] {
        let mut manifest = base.clone();
        manifest.stock = if use_dexel {
            RunStockSpec::Dexel(dexel_spec(height_spec.min_mm, height_spec.max_mm, 0.5))
        } else {
            RunStockSpec::Height(height_spec.clone())
        };
        manifest.initial_stock = None;
        manifest.tools = vec![t.clone()];
        manifest.operations = vec![];
        manifest.initial_position_mm = [-8., 0., 12.];
        manifest.tool_change = None;
        manifest.end_position = None;
        manifest.sweep = SweepOptions::default();
        manifest.verification = None;
        manifest.indexed = None;
        let mut prod = StreamProducer::new(manifest.clone()).unwrap();
        let approach = Motion {
            id: 1,
            operation: "ramp".into(),
            tool: "mill".into(),
            kind: MoveKind::Plunge,
            curve: Curve::Line {
                start: [-8., 0., 12.],
                end: [-8., 0., 6.02],
            },
            feed_mm_min: Some(100.),
            axis: Default::default(),
        };
        let ramp = Motion {
            id: 2,
            operation: "ramp".into(),
            tool: "mill".into(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [-8., 0., 6.02],
                end: [8., 0., 5.62],
            },
            feed_mm_min: Some(500.),
            axis: Default::default(),
        };
        prod.push_motion(approach, DEFAULT_FRAME_LIMIT, &NEVER).unwrap();
        prod.push_motion(ramp, DEFAULT_FRAME_LIMIT, &NEVER).unwrap();
        let saved = prod.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();

        let bad_rev = Motion {
            id: 3,
            operation: "ramp".into(),
            tool: "mill".into(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [8., 0., 5.62],
                end: [-8., 0., 5.62],
            },
            feed_mm_min: Some(500.),
            axis: Default::default(),
        };
        // Restore via from_checkpoint: immediate reversal must still be refused.
        let mut restored = StreamProducer::from_checkpoint(manifest.clone(), &saved, DEFAULT_FRAME_LIMIT).unwrap();
        let err = restored
            .push_motion(bad_rev.clone(), DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap_err();
        assert!(err.contains("exit/reversal"), "from_checkpoint dexel={use_dexel}: {err}");

        // Restore via from_checkpoint_reader (exercises streaming reader path): also refuses.
        let mut cursor = std::io::Cursor::new(&saved);
        let mut restored_reader =
            StreamProducer::from_checkpoint_reader(manifest.clone(), &mut cursor, DEFAULT_FRAME_LIMIT).unwrap();
        let err = restored_reader
            .push_motion(bad_rev, DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap_err();
        assert!(err.contains("exit/reversal"), "from_checkpoint_reader dexel={use_dexel}: {err}");

        // Lifting by Sandvik h after restore clears the pending exit and admits the reversal.
        let mut restored_ok = StreamProducer::from_checkpoint(manifest, &saved, DEFAULT_FRAME_LIMIT).unwrap();
        let lift = Motion {
            id: 3,
            operation: "ramp".into(),
            tool: "mill".into(),
            kind: MoveKind::Retract,
            curve: Curve::Line {
                start: [8., 0., 5.62],
                end: [8., 0., 5.75],
            },
            feed_mm_min: Some(500.),
            axis: Default::default(),
        };
        let rev_after_lift = Motion {
            id: 4,
            operation: "ramp".into(),
            tool: "mill".into(),
            kind: MoveKind::Cut,
            curve: Curve::Line {
                start: [8., 0., 5.75],
                end: [-8., 0., 5.75],
            },
            feed_mm_min: Some(500.),
            axis: Default::default(),
        };
        restored_ok.push_motion(lift, DEFAULT_FRAME_LIMIT, &NEVER).unwrap();
        restored_ok
            .push_motion(rev_after_lift, DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap();
    }
}

#[test]
fn steep_then_shallow_collinear_ramp_preserves_higher_clear_z() {
    let t = tool(false);
    let tp = t.prepare().unwrap();
    let mk_line = |id: u64, kind: MoveKind, start: [f64; 3], end: [f64; 3]| Motion {
        id,
        operation: "ramp".into(),
        tool: "mill".into(),
        kind,
        curve: Curve::Line { start, end },
        feed_mm_min: Some(500.),
        axis: Default::default(),
    };
    let spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-20., -15., 0.],
        max_mm: [20., 15., 6.],
        cell_size_mm: 0.5,
        max_cells: 50_000,
    };
    let dspec = dexel_spec(spec.min_mm, spec.max_mm, 0.5);
    let steep = mk_line(1, MoveKind::Cut, [-10., 0., 6.02], [0., 0., 5.60]);
    // Short collinear shallower ramp (0.5 mm < d_center = 4.0 mm): its own
    // ridge clears at ~5.614 mm, well below the steep ramp's ~5.768 mm ridge.
    let shallow = mk_line(2, MoveKind::Cut, [0., 0., 5.60], [0.5, 0., 5.598]);
    let small_lift = mk_line(3, MoveKind::Retract, [0.5, 0., 5.598], [0.5, 0., 5.65]);
    let bad_rev = mk_line(4, MoveKind::Cut, [0.5, 0., 5.65], [-8., 0., 5.65]);
    let full_lift = mk_line(3, MoveKind::Retract, [0.5, 0., 5.598], [0.5, 0., 5.78]);
    let good_rev = mk_line(4, MoveKind::Cut, [0.5, 0., 5.78], [-8., 0., 5.78]);

    // Height-field stock: small lift must NOT clear the earlier steep ridge.
    let mut h = Stock::new(spec.clone()).unwrap();
    sweep(&mut h, &t, &steep);
    sweep(&mut h, &t, &shallow);
    let mut h_bad = h.clone();
    sweep(&mut h_bad, &t, &small_lift);
    let err = h_bad
        .preview_sweep(&tp, &bad_rev, 1., SweepOptions::default(), &NEVER)
        .unwrap_err();
    assert!(err.contains("exit/reversal"), "height small lift: {err}");
    sweep(&mut h, &t, &full_lift);
    sweep(&mut h, &t, &good_rev);

    // Tri-dexel stock: identical enforcement.
    let mut d = DexelStock::new(dspec).unwrap();
    for m in [&steep, &shallow] {
        let delta = d
            .preview_sweep(&tp, m, 1., SweepOptions::default(), &NEVER)
            .unwrap();
        d.apply_delta(&delta).unwrap();
    }
    let mut d_bad = d.clone();
    let lift_d = d_bad
        .preview_sweep(&tp, &small_lift, 1., SweepOptions::default(), &NEVER)
        .unwrap();
    d_bad.apply_delta(&lift_d).unwrap();
    let err = d_bad
        .preview_sweep(&tp, &bad_rev, 1., SweepOptions::default(), &NEVER)
        .unwrap_err();
    assert!(err.contains("exit/reversal"), "dexel small lift: {err}");
    for m in [&full_lift, &good_rev] {
        let delta = d
            .preview_sweep(&tp, m, 1., SweepOptions::default(), &NEVER)
            .unwrap();
        d.apply_delta(&delta).unwrap();
    }
}

#[test]
fn indexed_off_z_dexel_checkpoint_preserves_pending_indexable_ramp_exit() {
    use camlib::{
        indexed::IndexedSetup,
        motion::WorkFrame,
        stream::{DEFAULT_FRAME_LIMIT, RunStockSpec, StreamProducer},
    };
    let t = tool(false);
    let view_spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., 0.],
        max_mm: [25., 20., 6.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    };
    // Flipped (-Z) indexed setup: tool axis points along part -Z so
    // `DexelStock` routes indexable admission through `setup.heights`
    // (`admit_indexable`) rather than `self.view`.
    let frame = WorkFrame {
        origin_mm: [0., 0., 6.],
        x: [1., 0., 0.],
        y: [0., -1., 0.],
        z: [0., 0., -1.],
    };
    let mut manifest: StreamManifest =
        serde_json::from_str(include_str!("../fixtures/operations/facing.json")).unwrap();
    manifest.stock = RunStockSpec::Dexel(dexel_spec(view_spec.min_mm, view_spec.max_mm, 0.5));
    manifest.initial_stock = None;
    manifest.tools = vec![t];
    manifest.operations = vec![];
    manifest.initial_position_mm = [-8., 0., 12.];
    manifest.tool_change = None;
    manifest.end_position = None;
    manifest.sweep = SweepOptions::default();
    manifest.verification = None;
    manifest.indexed = Some(IndexedSetup {
        mounted_tool: None,
        frame,
        view: view_spec,
        stock_before: None,
        machine: None,
        next: None,
        start_axis: None,
        mill_turn: None,
    });

    let mut prod = StreamProducer::new(manifest.clone()).unwrap();
    let approach = Motion {
        id: 1,
        operation: "ramp".into(),
        tool: "mill".into(),
        kind: MoveKind::Plunge,
        curve: Curve::Line {
            start: [-8., 0., 12.],
            end: [-8., 0., 6.02],
        },
        feed_mm_min: Some(100.),
        axis: Default::default(),
    };
    let ramp = Motion {
        id: 2,
        operation: "ramp".into(),
        tool: "mill".into(),
        kind: MoveKind::Cut,
        curve: Curve::Line {
            start: [-8., 0., 6.02],
            end: [8., 0., 5.62],
        },
        feed_mm_min: Some(500.),
        axis: Default::default(),
    };
    prod.push_motion(approach, DEFAULT_FRAME_LIMIT, &NEVER)
        .unwrap();
    prod.push_motion(ramp, DEFAULT_FRAME_LIMIT, &NEVER).unwrap();
    let saved = prod.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();

    let bad_rev = Motion {
        id: 3,
        operation: "ramp".into(),
        tool: "mill".into(),
        kind: MoveKind::Cut,
        curve: Curve::Line {
            start: [8., 0., 5.62],
            end: [-8., 0., 5.62],
        },
        feed_mm_min: Some(500.),
        axis: Default::default(),
    };
    let mut restored =
        StreamProducer::from_checkpoint(manifest.clone(), &saved, DEFAULT_FRAME_LIMIT).unwrap();
    let err = restored
        .push_motion(bad_rev.clone(), DEFAULT_FRAME_LIMIT, &NEVER)
        .unwrap_err();
    assert!(err.contains("exit/reversal"), "off-+Z from_checkpoint: {err}");

    let mut cursor = std::io::Cursor::new(&saved);
    let mut restored_reader = StreamProducer::from_checkpoint_reader(
        manifest.clone(),
        &mut cursor,
        DEFAULT_FRAME_LIMIT,
    )
    .unwrap();
    let err = restored_reader
        .push_motion(bad_rev, DEFAULT_FRAME_LIMIT, &NEVER)
        .unwrap_err();
    assert!(
        err.contains("exit/reversal"),
        "off-+Z from_checkpoint_reader: {err}"
    );

    let mut restored_ok =
        StreamProducer::from_checkpoint(manifest, &saved, DEFAULT_FRAME_LIMIT).unwrap();
    let lift = Motion {
        id: 3,
        operation: "ramp".into(),
        tool: "mill".into(),
        kind: MoveKind::Retract,
        curve: Curve::Line {
            start: [8., 0., 5.62],
            end: [8., 0., 5.75],
        },
        feed_mm_min: Some(500.),
        axis: Default::default(),
    };
    let rev_after_lift = Motion {
        id: 4,
        operation: "ramp".into(),
        tool: "mill".into(),
        kind: MoveKind::Cut,
        curve: Curve::Line {
            start: [8., 0., 5.75],
            end: [-8., 0., 5.75],
        },
        feed_mm_min: Some(500.),
        axis: Default::default(),
    };
    restored_ok
        .push_motion(lift, DEFAULT_FRAME_LIMIT, &NEVER)
        .unwrap();
    restored_ok
        .push_motion(rev_after_lift, DEFAULT_FRAME_LIMIT, &NEVER)
        .unwrap();
}

/// A checkpoint saved by a receiver that only followed the frames must hold the
/// pending ramp too: a run continued from it refuses the reversal the producer
/// itself would refuse.
#[test]
fn a_receivers_checkpoint_keeps_the_pending_ramp() {
    use camlib::stream::{DEFAULT_FRAME_LIMIT, RunStockSpec, StreamProducer, StreamReceiver};
    let height_spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., 0.],
        max_mm: [25., 20., 6.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    };
    let base: StreamManifest =
        serde_json::from_str(include_str!("../fixtures/operations/facing.json")).unwrap();
    let mut lost = vec![];
    for use_dexel in [false, true] {
        let mut manifest = base.clone();
        manifest.stock = if use_dexel {
            RunStockSpec::Dexel(dexel_spec(height_spec.min_mm, height_spec.max_mm, 0.5))
        } else {
            RunStockSpec::Height(height_spec.clone())
        };
        manifest.initial_stock = None;
        manifest.tools = vec![tool(false)];
        manifest.operations = vec![];
        manifest.initial_position_mm = [-8., 0., 12.];
        manifest.tool_change = None;
        manifest.end_position = None;
        manifest.sweep = SweepOptions::default();
        manifest.verification = None;
        manifest.indexed = None;
        let step = |id: u64, kind: MoveKind, start: Vec3, end: Vec3| Motion {
            id,
            operation: "ramp".into(),
            tool: "mill".into(),
            kind,
            curve: Curve::Line { start, end },
            feed_mm_min: Some(100.),
            axis: Default::default(),
        };
        let mut producer = StreamProducer::new(manifest.clone()).unwrap();
        let mut receiver = StreamReceiver::new(manifest.clone()).unwrap();
        for motion in [
            step(1, MoveKind::Plunge, [-8., 0., 12.], [-8., 0., 6.02]),
            step(2, MoveKind::Cut, [-8., 0., 6.02], [8., 0., 5.62]),
        ] {
            let frame = producer
                .push_motion(motion, DEFAULT_FRAME_LIMIT, &NEVER)
                .unwrap();
            receiver.accept(&frame, DEFAULT_FRAME_LIMIT).unwrap();
        }
        let back = step(3, MoveKind::Cut, [8., 0., 5.62], [-8., 0., 5.62]);
        assert!(
            producer
                .push_motion(back.clone(), DEFAULT_FRAME_LIMIT, &NEVER)
                .is_err()
        );
        let saved = receiver.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();
        let mut restored =
            StreamProducer::from_checkpoint(manifest, &saved, DEFAULT_FRAME_LIMIT).unwrap();
        let after = restored.push_motion(back, DEFAULT_FRAME_LIMIT, &NEVER);
        if after.is_ok() {
            lost.push(use_dexel);
        }
    }
    assert!(
        lost.is_empty(),
        "the reversal was admitted after a receiver's checkpoint (dexel: {lost:?})"
    );
}

#[test]
fn receivers_checkpoint_keeps_pending_ramp_on_indexed_off_z_setups() {
    use camlib::{
        indexed::IndexedSetup,
        motion::WorkFrame,
        stream::{DEFAULT_FRAME_LIMIT, RunStockSpec, StreamProducer, StreamReceiver},
    };
    let view_spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., -15.],
        max_mm: [25., 20., 10.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    };
    let base: StreamManifest =
        serde_json::from_str(include_str!("../fixtures/operations/facing.json")).unwrap();
    // Test both a stock-axis flipped (-Z) setup (routed via Axis::NegZ.setup)
    // and a tilted (20 deg) setup (routed via preview_sweep_pose / admit_indexable).
    let tilt = [20f64.to_radians().sin(), 0., 20f64.to_radians().cos()];
    let setups = [
        (
            "neg-z",
            [-25., -20., 0.],
            [25., 20., 6.],
            WorkFrame {
                origin_mm: [0., 0., 6.],
                x: [1., 0., 0.],
                y: [0., -1., 0.],
                z: [0., 0., -1.],
            },
            [-8., 0., 12.],
            [-8., 0., 6.02],
            [8., 0., 5.62],
            [8., 0., 5.75],
            [-8., 0., 5.75],
            [-8., 0., 5.62],
        ),
        (
            "tilt-20",
            [-10., -8., 0.],
            [10., 8., 6.],
            WorkFrame {
                origin_mm: [10., 0., 6.],
                x: [tilt[2], 0., -tilt[0]],
                y: [0., 1., 0.],
                z: tilt,
            },
            [-1., -9., 4.],
            [-1., -9., 0.1],
            [-1., 0., -0.2],
            [-1., 0., -0.04],
            [-1., -9., -0.04],
            [-1., -9., -0.2],
        ),
    ];
    for (
        label,
        box_min,
        box_max,
        frame,
        start,
        ramp_a,
        ramp_b,
        lift_end,
        rev_after_lift_end,
        bad_rev_end,
    ) in setups
    {
        let mut manifest = base.clone();
        manifest.stock = RunStockSpec::Dexel(dexel_spec(box_min, box_max, 0.5));
        manifest.initial_stock = None;
        manifest.tools = vec![tool(false)];
        manifest.operations = vec![];
        manifest.initial_position_mm = start;
        manifest.tool_change = None;
        manifest.end_position = None;
        manifest.sweep = SweepOptions::default();
        manifest.verification = None;
        manifest.indexed = Some(IndexedSetup {
            mounted_tool: None,
            frame,
            view: view_spec.clone(),
            stock_before: None,
            machine: None,
            next: None,
            start_axis: None,
            mill_turn: None,
        });
        let step = |id: u64, kind: MoveKind, a: Vec3, b: Vec3| Motion {
            id,
            operation: "ramp".into(),
            tool: "mill".into(),
            kind,
            curve: Curve::Line { start: a, end: b },
            feed_mm_min: Some(200.),
            axis: Default::default(),
        };
        let mut producer = StreamProducer::new(manifest.clone()).unwrap();
        let mut receiver = StreamReceiver::new(manifest.clone()).unwrap();
        for m in [
            step(1, MoveKind::Plunge, start, ramp_a),
            step(2, MoveKind::Cut, ramp_a, ramp_b),
        ] {
            let frame = producer
                .push_motion(m, DEFAULT_FRAME_LIMIT, &NEVER)
                .unwrap();
            receiver.accept(&frame, DEFAULT_FRAME_LIMIT).unwrap();
        }
        let saved = receiver.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();
        let bad_rev = step(3, MoveKind::Cut, ramp_b, bad_rev_end);

        let mut restored =
            StreamProducer::from_checkpoint(manifest.clone(), &saved, DEFAULT_FRAME_LIMIT).unwrap();
        let err = restored
            .push_motion(bad_rev.clone(), DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap_err();
        assert!(
            err.contains("exit/reversal"),
            "{label} from_checkpoint: {err}"
        );

        let mut cursor = std::io::Cursor::new(&saved);
        let mut restored_reader = StreamProducer::from_checkpoint_reader(
            manifest.clone(),
            &mut cursor,
            DEFAULT_FRAME_LIMIT,
        )
        .unwrap();
        let err = restored_reader
            .push_motion(bad_rev, DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap_err();
        assert!(
            err.contains("exit/reversal"),
            "{label} from_checkpoint_reader: {err}"
        );

        let mut restored_ok =
            StreamProducer::from_checkpoint(manifest, &saved, DEFAULT_FRAME_LIMIT).unwrap();
        restored_ok
            .push_motion(
                step(3, MoveKind::Retract, ramp_b, lift_end),
                DEFAULT_FRAME_LIMIT,
                &NEVER,
            )
            .unwrap();
        restored_ok
            .push_motion(
                step(4, MoveKind::Cut, lift_end, rev_after_lift_end),
                DEFAULT_FRAME_LIMIT,
                &NEVER,
            )
            .unwrap();
    }
}

#[test]
fn receivers_checkpoint_tracks_steep_then_shallow_runout_and_air_descents() {
    use camlib::stream::{DEFAULT_FRAME_LIMIT, RunStockSpec, StreamProducer, StreamReceiver};
    let height_spec = StockSpec {
        version: 1,
        units: "mm".into(),
        min_mm: [-25., -20., 0.],
        max_mm: [25., 20., 6.],
        cell_size_mm: 0.5,
        max_cells: 100_000,
    };
    let base: StreamManifest =
        serde_json::from_str(include_str!("../fixtures/operations/facing.json")).unwrap();
    let step = |id: u64, kind: MoveKind, start: Vec3, end: Vec3| Motion {
        id,
        operation: "ramp".into(),
        tool: "mill".into(),
        kind,
        curve: Curve::Line { start, end },
        feed_mm_min: Some(300.),
        axis: Default::default(),
    };
    for use_dexel in [false, true] {
        let mut manifest = base.clone();
        manifest.stock = if use_dexel {
            RunStockSpec::Dexel(dexel_spec(height_spec.min_mm, height_spec.max_mm, 0.5))
        } else {
            RunStockSpec::Height(height_spec.clone())
        };
        manifest.initial_stock = None;
        manifest.tools = vec![tool(false)];
        manifest.operations = vec![];
        manifest.initial_position_mm = [-10., 0., 12.];
        manifest.tool_change = None;
        manifest.end_position = None;
        manifest.sweep = SweepOptions::default();
        manifest.verification = None;
        manifest.indexed = None;

        // 1. Steep ramp followed by short collinear shallow ramp: receiver must
        // preserve the steeper ramp's higher clear_z_mm across checkpoint.
        let mut prod = StreamProducer::new(manifest.clone()).unwrap();
        let mut recv = StreamReceiver::new(manifest.clone()).unwrap();
        for m in [
            step(1, MoveKind::Plunge, [-10., 0., 12.], [-10., 0., 6.02]),
            step(2, MoveKind::Cut, [-10., 0., 6.02], [0., 0., 5.60]),
            step(3, MoveKind::Cut, [0., 0., 5.60], [0.5, 0., 5.598]),
        ] {
            let f = prod.push_motion(m, DEFAULT_FRAME_LIMIT, &NEVER).unwrap();
            recv.accept(&f, DEFAULT_FRAME_LIMIT).unwrap();
        }
        let saved = recv.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();
        let mut restored =
            StreamProducer::from_checkpoint(manifest.clone(), &saved, DEFAULT_FRAME_LIMIT).unwrap();
        restored
            .push_motion(
                step(4, MoveKind::Retract, [0.5, 0., 5.598], [0.5, 0., 5.65]),
                DEFAULT_FRAME_LIMIT,
                &NEVER,
            )
            .unwrap();
        let err = restored
            .push_motion(
                step(5, MoveKind::Cut, [0.5, 0., 5.65], [-8., 0., 5.65]),
                DEFAULT_FRAME_LIMIT,
                &NEVER,
            )
            .unwrap_err();
        assert!(
            err.contains("exit/reversal"),
            "steep+shallow receiver checkpoint dexel={use_dexel}: {err}"
        );

        // 2. Level forward run-out reaching d_center clears the receiver's
        // pending exit so a checkpoint after run-out admits immediate reversal.
        let runout = step(4, MoveKind::Cut, [0.5, 0., 5.598], [5.0, 0., 5.598]);
        let f = prod
            .push_motion(runout, DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap();
        recv.accept(&f, DEFAULT_FRAME_LIMIT).unwrap();
        let cleared = recv.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();
        let mut restored_ok =
            StreamProducer::from_checkpoint(manifest.clone(), &cleared, DEFAULT_FRAME_LIMIT)
                .unwrap();
        restored_ok
            .push_motion(
                step(5, MoveKind::Cut, [5.0, 0., 5.598], [-8., 0., 5.598]),
                DEFAULT_FRAME_LIMIT,
                &NEVER,
            )
            .unwrap();

        // 3. Descending cutting line in air: the receiver sees on its own stock
        // that nothing was met, so a run resumed there goes on as the producer.
        let mut prod_air = StreamProducer::new(manifest.clone()).unwrap();
        let mut recv_air = StreamReceiver::new(manifest.clone()).unwrap();
        let air_ramp = step(1, MoveKind::Cut, [-10., 0., 12.], [6., 0., 11.6]);
        let f1 = prod_air
            .push_motion(air_ramp, DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap();
        recv_air.accept(&f1, DEFAULT_FRAME_LIMIT).unwrap();
        let air_cp = recv_air.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();
        let air_rev = step(2, MoveKind::Cut, [6., 0., 11.6], [-10., 0., 11.6]);
        let mut restored_air =
            StreamProducer::from_checkpoint(manifest.clone(), &air_cp, DEFAULT_FRAME_LIMIT)
                .unwrap();
        restored_air
            .push_motion(air_rev.clone(), DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap();
        let f2 = prod_air
            .push_motion(air_rev, DEFAULT_FRAME_LIMIT, &NEVER)
            .unwrap();
        recv_air.accept(&f2, DEFAULT_FRAME_LIMIT).unwrap();
    }
}

/// Random runs, in the stock and off its edge: a run restored from a receiver that only followed the frames answers the
/// next move as one restored from the producer does. It neither forgets a pending ramp nor holds one made in air.
#[test]
fn a_receiver_answers_a_ramps_next_move_as_the_producer_does() {
    use camlib::stream::{DEFAULT_FRAME_LIMIT, RunStockSpec, StreamProducer, StreamReceiver};
    let mut state = 0x9e3779b97f4a7c15u64;
    let mut rnd = move || { state ^= state << 13; state ^= state >> 7; state ^= state << 17; (state >> 11) as f64 / (1u64 << 53) as f64 };
    let height_spec = StockSpec { version: 1, units: "mm".into(), min_mm: [-25., -20., 0.], max_mm: [25., 20., 6.], cell_size_mm: 1., max_cells: 100_000 };
    let base: StreamManifest = serde_json::from_str(include_str!("../fixtures/operations/facing.json")).unwrap();
    let (mut asked, mut both, mut stricter, mut taken, mut pending) = (0, 0, 0, 0, 0);
    let mut lost = vec![];
    let runs = std::env::var("PROBE_N").ok().and_then(|v| v.parse().ok()).unwrap_or(60);
    for run in 0..runs {
        let use_dexel = run % 4 == 3;
        let mut m = base.clone();
        m.stock = if use_dexel { RunStockSpec::Dexel(dexel_spec(height_spec.min_mm, height_spec.max_mm, 1.)) } else { RunStockSpec::Height(height_spec.clone()) };
        m.initial_stock = None; m.tools = vec![tool(false)]; m.operations = vec![];
        let th = rnd() * std::f64::consts::TAU;
        let near_edge = run % 2 == 0;
        let start = if near_edge { [12. * th.cos(), 12. * th.sin()] } else { [-6. * th.cos(), -6. * th.sin()] };
        m.initial_position_mm = [start[0], start[1], 12.];
        m.tool_change = None; m.end_position = None; m.sweep = SweepOptions::default(); m.verification = None; m.indexed = None;
        let step = |id: u64, kind: MoveKind, start: Vec3, end: Vec3| Motion { id, operation: "ramp".into(), tool: "mill".into(), kind, curve: Curve::Line { start, end }, feed_mm_min: Some(100.), axis: Default::default() };
        let mut p = StreamProducer::new(m.clone()).unwrap();
        let mut r = StreamReceiver::new(m.clone()).unwrap();
        let mut at = [start[0], start[1], 12.];
        let mut id = 1;
        let mut go = |p: &mut StreamProducer, r: &mut StreamReceiver, at: &mut Vec3, kind, to: Vec3| -> Result<(), String> {
            let frame = p.push_motion(step(id, kind, *at, to), DEFAULT_FRAME_LIMIT, &NEVER)?;
            r.accept(&frame, DEFAULT_FRAME_LIMIT).expect("the receiver takes what the producer made");
            id += 1; *at = to; Ok(())
        };
        go(&mut p, &mut r, &mut at, MoveKind::Plunge, [start[0], start[1], 6.02]).unwrap();
        for _ in 0..6 {
            // Mostly on in the same direction, a little to either side, down, level or up; sometimes anything.
            let turn = if rnd() < 0.8 { (rnd() - 0.5) * 0.085 } else { rnd() * std::f64::consts::TAU };
            let len = [0.3, 1., 3., 12., 30.][(rnd() * 5.) as usize];
            let dz = match (rnd() * 4.) as usize { 0 | 1 => -len * 0.05 * rnd(), 2 => 0., _ => 0.3 * rnd() };
            let to = [at[0] + len * (th + turn).cos(), at[1] + len * (th + turn).sin(), (at[2] + dz).max(0.5)];
            if to[0].abs() > 200. || to[1].abs() > 200. || go(&mut p, &mut r, &mut at, MoveKind::Cut, to).is_err() { continue; }
            taken += 1;
            let own = p.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();
            let got = r.checkpoint(DEFAULT_FRAME_LIMIT).unwrap();
            for k in 0..6 {
                let a = th + k as f64 * std::f64::consts::PI / 3. + 0.02;
                let next = step(900 + k, MoveKind::Cut, at, [at[0] + 2. * a.cos(), at[1] + 2. * a.sin(), at[2]]);
                let mut one = StreamProducer::from_checkpoint(m.clone(), &own, DEFAULT_FRAME_LIMIT).unwrap();
                let mut two = StreamProducer::from_checkpoint(m.clone(), &got, DEFAULT_FRAME_LIMIT).unwrap();
                let (x, y) = (one.push_motion(next.clone(), DEFAULT_FRAME_LIMIT, &NEVER), two.push_motion(next, DEFAULT_FRAME_LIMIT, &NEVER));
                asked += 1;
                match (x, y) {
                    (Err(e), Ok(_)) if e.contains("exit/reversal") => lost.push(format!("run {run} dexel={use_dexel} at {at:?} k={k}: {}", &e[..90])),
                    (Err(e), Err(_)) if e.contains("exit/reversal") => { both += 1; pending += 1 }
                    (Ok(_), Err(e)) => { stricter += 1; lost.push(format!("run {run} dexel={use_dexel} at {at:?} k={k}, only the receiver refuses: {}", &e[..90.min(e.len())])) }
                    _ => {}
                }
            }
        }
    }
    println!("PROBE3 moves {taken}, asked {asked}, refused by both {both} (pending {pending}), only the restored receiver refuses {stricter}, forgotten {}", lost.len());
    for l in lost.iter().take(6) { println!("PROBE3 FORGOT {l}"); }
    assert!(both > 0 && lost.is_empty(), "{:?}", lost.first());
}
