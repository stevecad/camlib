//! The stock as it looks: what the tool leaves on the centre line of each
//! ray, and which way the surface faces there. For pictures only.
//!
//! The stock a run is checked with holds bounds for the whole cross-section
//! of a ray (`crate::dexel`), so on a slope its possible material stands
//! above the surface by up to half a cell's rise, by another amount along
//! each of the three axes. Drawn as the surface, that shows steps and stray
//! facets no tool leaves. Here a ray is its centre line alone: an end is
//! where the tool's surface crosses the line, within the sweep's own errors
//! (`SweepOptions::axis_error_mm`, `chord_error_mm`), with the surface's
//! slope there. The grid is the picture's own and may be finer.
//!
//! Nothing here decides whether a program is right, and nothing that does
//! reads it (AGENTS.md, correctness rule 6).
use super::*;
use crate::{
    dexel::{DexelBlank, DexelStockSpec},
    kinematics::Pose,
    tool::PreparedAssembly,
};
use std::{collections::BTreeMap, sync::Arc};

/// A point of the cutter's outline this near (mm) is one the surface may have
/// been made by.
const NEAR_MM: f64 = 0.01;
/// A surface the tool passes over is along its way: the most the sine of the
/// angle between them may be.
const PASSES: f64 = 0.02;
/// Material thinner than this along a line (mm), between two parts of a tool
/// or two pieces of a move, is their joint's rounding.
const SLIVER_MM: f64 = 4e-3;

/// Where a line crosses the surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ShownEnd {
    /// Along the line's axis (mm).
    pub at: f64,
    /// How much further along it the surface lies per mm along the two cross
    /// axes, in their order (`DexelGrid::cross`).
    pub slope: [f32; 2],
}
/// A stretch of material on a line, or of a cut: where it begins and ends.
type Span = [ShownEnd; 2];

/// One grid's lines after a cut, by index.
type Lines = Vec<(u32, Vec<Span>)>;

/// The stock as it looks after the moves it was shown.
#[derive(Clone)]
pub struct Shown {
    /// The same material in the picture's own grid, for the sweep's index.
    stock: DexelStock,
    lines: [Vec<Vec<Span>>; 3],
    tools: BTreeMap<String, Arc<PreparedAssembly>>,
}

/// Where a cut begins or ends on a line, and the part of the move it is from.
#[derive(Clone, Copy)]
struct Edge {
    at: f64,
    within: [f64; 2],
}
type Cut = [Edge; 2];

/// The cutter's outline as it is, for which way the surface it leaves faces.
struct Outline {
    stretches: Vec<Stretch>,
    /// The heights and the radius of its flat faces across the axis, and
    /// which way each looks.
    faces: Vec<(f64, f64, f64)>,
}
/// The nearest point of a piece of the outline: how far it is, the outward
/// normal there (out from the axis, along it), and whether it is an end.
type Nearest = (f64, [f64; 2], bool);

impl Outline {
    fn new(tool: &PreparedAssembly, open: f64, beam: Option<[f64; 2]>) -> Result<Self, String> {
        let stretches = match (beam, tool.cutter().indexable()) {
            (Some([radius, depth]), _) => Stretch::straight([radius, -depth], [radius, 0.])
                .into_iter()
                .collect(),
            (_, Some(geometry)) => geometry
                .cutting()
                .definition()
                .regions
                .iter()
                .filter_map(|region| match *region {
                    ProfileRegion::AnnularFrustum {
                        z_mm: z,
                        outer_radius_mm: r,
                        ..
                    } => Stretch::straight([r[0], z[0]], [r[1], z[1]]),
                    ProfileRegion::CircularRing {
                        center_rz_mm: [r, height],
                        radius_mm: radius,
                        z_mm: z,
                    } => Stretch::arc(
                        [r, height],
                        radius,
                        [
                            (z[0].max(height - radius) - height) / radius,
                            (z[1].min(height + radius) - height) / radius,
                        ],
                    ),
                })
                .collect(),
            _ => cutter_outline(tool, open)?,
        };
        let faces = stretches
            .first()
            .map(|s: &Stretch| (s.heights()[0], Self::end(s, 0)[0], -1.))
            .filter(|(_, r, _)| *r > NO_HEIGHT_MM && beam.is_none())
            .into_iter()
            .collect();
        Ok(Self { stretches, faces })
    }
    fn end(s: &Stretch, i: usize) -> [f64; 2] {
        match *s {
            Stretch::Straight { from, to } => [from, to][i],
            Stretch::Arc {
                center,
                radius,
                turn,
            } => {
                let (sin, cos) = metallic::sincos(turn[i]);
                [center[0] + radius * cos, center[1] + radius * sin]
            }
        }
    }
    /// Every piece's nearest point to `(r, h)`.
    fn pieces(&self, q: [f64; 2]) -> impl Iterator<Item = Nearest> {
        let stretches = self.stretches.iter().map(move |s| match *s {
            Stretch::Straight { from, to } => {
                let d = [to[0] - from[0], to[1] - from[1]];
                let length = d[0] * d[0] + d[1] * d[1];
                let t = ((q[0] - from[0]) * d[0] + (q[1] - from[1]) * d[1]) / length;
                let on = t.clamp(0., 1.);
                let p = [from[0] + on * d[0], from[1] + on * d[1]];
                let length = length.sqrt();
                (
                    metallic::hypot(q[0] - p[0], q[1] - p[1]),
                    [d[1] / length, -d[0] / length],
                    t != on,
                )
            }
            Stretch::Arc {
                center,
                radius,
                turn,
            } => {
                let angle = metallic::atan2(q[1] - center[1], q[0] - center[0]);
                let on = angle.clamp(turn[0], turn[1]);
                let (sin, cos) = metallic::sincos(on);
                let p = [center[0] + radius * cos, center[1] + radius * sin];
                (
                    metallic::hypot(q[0] - p[0], q[1] - p[1]),
                    [cos, sin],
                    angle != on,
                )
            }
        });
        let faces = self.faces.iter().map(move |(h, r, up)| {
            let out = (q[0] - r).max(0.);
            (metallic::hypot(out, q[1] - h), [0., *up], out > 0.)
        });
        stretches.chain(faces)
    }
    /// How far `(r, h)` is outside the cutter; inside, below zero.
    fn distance(&self, q: [f64; 2]) -> f64 {
        let far = self.pieces(q).map(|p| p.0).fold(f64::INFINITY, f64::min);
        let inside = self.stretches.iter().any(|s| {
            let h = s.heights();
            h[0] <= q[1]
                && q[1] <= h[1]
                && q[0]
                    <= match *s {
                        Stretch::Straight { from, to } => {
                            from[0] + (to[0] - from[0]) * (q[1] - from[1]) / (to[1] - from[1])
                        }
                        Stretch::Arc { center, radius, .. } => {
                            let up = q[1] - center[1];
                            center[0] + ((radius - up) * (radius + up)).max(0.).sqrt()
                        }
                    }
        });
        if inside { -far } else { far }
    }
}

/// A point seen from the tool: out from its axis and along it, and the
/// direction outward.
fn seen_from(pose: &Pose, p: Vec3) -> ([f64; 2], Vec3) {
    let q = along(p, pose.tip, -1.);
    let h = dot(q, pose.axis);
    let out = along(q, pose.axis, -h);
    let r = dot(out, out).sqrt();
    let out = if r > 0. { out.map(|v| v / r) } else { [0.; 3] };
    ([r, h], out)
}
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The surface a move leaves at `p`: when the tool made it, how far it is
/// from there, and its normal out of the tool. The tool's own outline is
/// asked, not the pieces the move was swept in.
fn surface(
    outline: &Outline,
    pose: &PoseMove,
    within: [f64; 2],
    p: Vec3,
) -> Result<(f64, Vec3), String> {
    const LOOKS: u32 = 8;
    let far =
        |t: f64| -> Result<f64, String> { Ok(outline.distance(seen_from(&pose.pose(t)?, p).0)) };
    let step = (within[1] - within[0]) / f64::from(LOOKS);
    let mut best = (within[0], far(within[0])?);
    for i in 1..=LOOKS {
        let t = (within[0] + f64::from(i) * step).min(within[1]);
        let d = far(t)?;
        if d < best.1 {
            best = (t, d);
        }
    }
    let (mut a, mut b) = (
        (best.0 - step).max(within[0]),
        (best.0 + step).min(within[1]),
    );
    const GOLDEN: f64 = 0.618_033_988_749_894_9;
    let mut t = [b - GOLDEN * (b - a), a + GOLDEN * (b - a)];
    let mut d = [far(t[0])?, far(t[1])?];
    for _ in 0..36 {
        if d[0] < d[1] {
            (b, t[1], d[1]) = (t[1], t[0], d[0]);
            t[0] = b - GOLDEN * (b - a);
            d[0] = far(t[0])?;
        } else {
            (a, t[0], d[0]) = (t[0], t[1], d[1]);
            t[1] = a + GOLDEN * (b - a);
            d[1] = far(t[1])?;
        }
    }
    for (t, d) in t.into_iter().zip(d) {
        if d < best.1 {
            best = (t, d);
        }
    }
    let (t, distance) = best;
    let at = pose.pose(t)?;
    let ([r, h], out) = seen_from(&at, p);
    let placed =
        |n: [f64; 2]| -> Vec3 { std::array::from_fn(|k| n[0] * out[k] + n[1] * at.axis[k]) };
    // Which way the point of the tool that is here goes.
    let near = 1e-4_f64.min(within[1] - within[0]);
    let (before, after) = ((t - near).max(0.), (t + near).min(1.));
    let carried = |t: f64| -> Result<Vec3, String> {
        let pose = pose.pose(t)?;
        let q = along(out, pose.axis, -dot(out, pose.axis));
        let length = dot(q, q).sqrt().max(f64::MIN_POSITIVE);
        Ok(std::array::from_fn(|k| {
            pose.tip[k] + h * pose.axis[k] + r * q[k] / length
        }))
    };
    let way = along(carried(after)?, carried(before)?, -1.);
    let length = dot(way, way).sqrt();
    let mut pieces: Vec<Nearest> = outline.pieces([r, h]).collect();
    pieces.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
    let first = pieces.first().ok_or("a cutter without an outline")?.1;
    let ended = t <= 1e-6 || t >= 1. - 1e-6;
    if ended || length <= 0. {
        return Ok((distance, placed(first)));
    }
    let way = way.map(|v| v / length);
    pieces.retain(|p| p.0 <= NEAR_MM + distance.abs());
    let passes = pieces
        .iter()
        .map(|p| (dot(placed(p.1), way).abs(), p.1))
        .min_by(|a, b| a.0.total_cmp(&b.0));
    match passes {
        Some((off, n)) if off <= PASSES || pieces.len() < 2 => Ok((distance, placed(n))),
        _ => {
            // An edge of the cutter leaves the surface its circle sweeps.
            let n = cross(cross(at.axis, out), way);
            let size = dot(n, n).sqrt();
            if size <= 1e-9 {
                return Ok((distance, placed(first)));
            }
            let mean = pieces
                .iter()
                .fold([0.; 3], |sum, p| along(sum, placed(p.1), 1.));
            let side = if dot(n, mean) < 0. { -size } else { size };
            Ok((distance, n.map(|v| v / side)))
        }
    }
}

impl Body {
    /// Where a line is in the body's sweep over a piece, as near as the piece
    /// is known: neither grown nor shrunk.
    fn crossed(&self, seen: &Seen, w: [f64; 2], c: [f64; 2], slack: f64) -> Option<[f64; 2]> {
        let s = &seen.slide;
        let l = s.line(c);
        let x = match &self.form {
            Form::Ball { radius } => s.ball(&l, radius[1], slack),
            Form::Turned { outer, .. } => outer.grown(s, &l, w, [0.; 2], slack),
        }?;
        let base = s.base[s.grid[0]];
        Some([x[0] + base, x[1] + base])
    }
    /// The open middle of a ring that the line stays in.
    fn open(&self, seen: &Seen, c: [f64; 2], slack: f64) -> Option<[f64; 2]> {
        let bore = &self.hole.as_ref()?.bore;
        let more = seen.slide.gamma.abs() * seen.slide.len;
        Hole::both_ends(
            &seen.slide,
            c,
            bore.over([bore.h[0] - more, bore.h[1] + more]),
            slack,
        )
    }
}

impl Kernel<'_> {
    /// What a cutting body takes from a line over a piece and its halves.
    #[allow(clippy::too_many_arguments)]
    fn line(
        &mut self,
        body: &Body,
        root: usize,
        place: usize,
        w: [f64; 2],
        cell: &Cell,
        material: &[[f64; 2]],
        covered: &mut Vec<[f64; 2]>,
        cuts: &mut Vec<Cut>,
    ) -> Result<(), String> {
        let n = self.pieces.get(root, place)?;
        let Some((seen, w, x)) = self.look(body, &n, w, cell, material) else {
            return Ok(());
        };
        if body.cost(&seen, w) > self.limit && place.ilog2() < self.pieces.depth {
            if missing(material, covered, x) > self.limit {
                for half in [2 * place, 2 * place + 1] {
                    self.line(body, root, half, w, cell, material, covered, cuts)?;
                }
            }
            return Ok(());
        }
        let (c, slack) = (cell.center, self.guard.slack);
        let Some(x) = body.crossed(&seen, w, c, slack) else {
            return Ok(());
        };
        // The part of the move this piece is, and as much on either side.
        let width = (self.pieces.held.len() << place.ilog2()) as f64;
        let first = ((root << place.ilog2()) + place - (1 << place.ilog2())) as f64;
        let within = [
            ((first - 1.) / width).max(0.),
            ((first + 2.) / width).min(1.),
        ];
        let open = body.open(&seen, c, slack);
        let open = open.filter(|open| open[0] < x[1] && open[1] > x[0]);
        for s in match open {
            Some(open) => [[x[0], open[0]], [open[1], x[1]]],
            None => [x, [0.; 2]],
        } {
            if s[0] < s[1] {
                add(covered, s);
                cuts.push(s.map(|at| Edge { at, within }));
            }
        }
        Ok(())
    }
}

/// Cuts joined where they meet or nearly do, in order.
fn joined(cuts: &mut Vec<Cut>) {
    cuts.sort_unstable_by(|a, b| a[0].at.total_cmp(&b[0].at));
    let mut kept: usize = 0;
    for i in 0..cuts.len() {
        let next = cuts[i];
        if kept > 0 && next[0].at <= cuts[kept - 1][1].at + SLIVER_MM {
            if next[1].at > cuts[kept - 1][1].at {
                cuts[kept - 1][1] = next[1];
            }
        } else {
            cuts[kept] = next;
            kept += 1;
        }
    }
    cuts.truncate(kept);
}

/// What is left of `material` after `cuts` (joined). `end` makes an end of
/// the material where a cut ends or begins. None: nothing was taken.
fn left(
    material: &[Span],
    cuts: &[Cut],
    mut end: impl FnMut(Edge, bool) -> Result<ShownEnd, String>,
) -> Result<Option<Vec<Span>>, String> {
    let mut out = Vec::with_capacity(material.len() + cuts.len());
    let mut taken = false;
    for s in material {
        let mut from = s[0];
        let mut some = true;
        for c in cuts {
            if c[1].at <= from.at {
                continue;
            }
            if c[0].at >= s[1].at {
                break;
            }
            taken = true;
            if c[0].at > from.at + SLIVER_MM {
                out.push([from, end(c[0], true)?]);
            }
            if c[1].at >= s[1].at - SLIVER_MM {
                some = false;
                break;
            }
            from = end(c[1], false)?;
        }
        if some {
            out.push([from, s[1]]);
        }
    }
    Ok(taken.then_some(out))
}

/// An end of the material where a cut has one: the point settled on the
/// surface itself, and the surface's slope. `leaves`: the line goes out of
/// the material there.
fn end(
    outline: &Outline,
    pose: &PoseMove,
    cell: &Cell,
    edge: Edge,
    leaves: bool,
) -> Result<ShownEnd, String> {
    let [a, u, v] = cell.grid;
    let mut p = [0.; 3];
    (p[a], p[u], p[v]) = (edge.at, cell.center[0], cell.center[1]);
    let (distance, n) = surface(outline, pose, edge.within, p)?;
    // Out of the tool is into the material.
    let steep = if leaves { -1e-3 } else { 1e-3 };
    let along = if (n[a] < 0.) == leaves && n[a].abs() > 1e-3 {
        n[a]
    } else {
        steep
    };
    let settled = -distance / along;
    Ok(ShownEnd {
        at: edge.at
            + if settled.abs() < SLIVER_MM {
                settled
            } else {
                0.
            },
        slope: [u, v].map(|k| (-n[k] / along) as f32),
    })
}

/// The rows a worker cut.
#[derive(Default)]
struct Part {
    lines: Lines,
    visits: u64,
}

impl Shown {
    /// The blank `spec` declares, on lines `cell_mm` apart (none: its own
    /// cells).
    pub fn new(
        spec: &DexelStockSpec,
        cell_mm: Option<f64>,
        cancel: &impl CancelSignal,
    ) -> Result<Self, String> {
        let mut spec = spec.clone();
        spec.grid()?;
        let blank = spec.blank.take();
        if let Some(cell) = cell_mm {
            spec.cell_size_mm = cell;
        }
        let grid = spec.grid()?;
        let lines = blank_lines(&spec, grid, blank.as_ref(), cancel)?;
        let rays = [0, 1, 2].map(|a: usize| lines[a].iter().map(|l| ray(l)).collect());
        let stock = DexelStock::of_rays(spec, 0, rays, [0.; 2])?;
        Ok(Self {
            stock,
            lines,
            tools: BTreeMap::new(),
        })
    }
    pub fn grid(&self) -> DexelGrid {
        self.stock.grid()
    }
    pub fn spec(&self) -> &DexelStockSpec {
        self.stock.spec()
    }
    /// The stretches of material on the lines along `axis`, in the order of
    /// the stock's rays.
    pub fn lines(&self, axis: usize) -> &[Vec<Span>] {
        &self.lines[axis]
    }
    /// A tool of the run, prepared once.
    pub(crate) fn tool(
        &mut self,
        definition: &crate::tool::ToolAssembly,
    ) -> Result<Arc<PreparedAssembly>, String> {
        if let Some(tool) = self.tools.get(&definition.id)
            && tool.definition() == definition
        {
            return Ok(Arc::clone(tool));
        }
        let tool = Arc::new(definition.prepare()?);
        self.tools.insert(definition.id.clone(), Arc::clone(&tool));
        Ok(tool)
    }

    /// Take a cutting move's sweep away. Returns the lines it changed, in
    /// (axis, index) order.
    pub fn cut(
        &mut self,
        tool: &PreparedAssembly,
        pose: &PoseMove,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<Vec<(u8, u32)>, String> {
        options.validate()?;
        let (bodies, outline) =
            if matches!(tool.cutter().definition().shape, CutterShape::Beam { .. }) {
                let [cutting, _] = self.stock.tool_bodies(tool, pose, 1., options)?;
                let beam = cutting
                    .first()
                    .map(|b| [b.reach(), b.heights[1] - b.heights[0]]);
                (cutting, Outline::new(tool, 0., beam)?)
            } else {
                // What stands over the flutes was refused or is not there.
                let open = 2. * self.stock.grid.step_mm.into_iter().fold(0., f64::max);
                (
                    cutting_bodies(tool, options.chord_error_mm, open)?,
                    Outline::new(tool, open, None)?,
                )
            };
        let mut changed = vec![];
        let mut kernel = self.stock.pose_kernel(pose, 1., &bodies, options)?;
        for a in 0..3 {
            let shadows = DexelStock::shadows(&mut kernel, &bodies, a)?;
            let Some([first, last]) = all_rows(&self.stock.shadow_rows(a, &shadows)) else {
                continue;
            };
            let parts = (last + 1 - first).div_ceil(ROWS);
            let done = if pose.fixed_axis() || parts < 2 || workers() < 2 {
                vec![self.rows(
                    (a, [first, last]),
                    (&bodies, &outline),
                    &shadows,
                    &mut kernel,
                    options,
                    cancel,
                )?]
            } else {
                crate::roughing::parallel::ordered(
                    parts,
                    workers(),
                    cancel,
                    |i, stop: &dyn CancelSignal| {
                        let from = first + i * ROWS;
                        self.rows(
                            (a, [from, (from + ROWS - 1).min(last)]),
                            (&bodies, &outline),
                            &shadows,
                            &mut self.stock.pose_kernel(pose, 1., &bodies, options)?,
                            options,
                            &Signal(stop),
                        )
                    },
                    |_| Ok(()),
                )?
            };
            for (index, line) in done.into_iter().flat_map(|part| part.lines) {
                changed.push((a as u8, index));
                self.stock.rays[a][index as usize] = ray(&line);
                self.lines[a][index as usize] = line;
            }
        }
        Ok(changed)
    }

    fn rows(
        &self,
        (a, rows): (usize, [usize; 2]),
        (bodies, outline): (&[Body], &Outline),
        shadows: &[Shadow],
        kernel: &mut Kernel,
        options: SweepOptions,
        cancel: &impl CancelSignal,
    ) -> Result<Part, String> {
        let mut budget = Budget {
            visits: 0,
            most: options.max_cell_visits,
        };
        let mut out = Part::default();
        let (mut covered, mut cuts) = (vec![], vec![]);
        self.stock.shadowed(
            a,
            shadows,
            Some(rows),
            &mut budget,
            cancel,
            |cell, index, here| {
                // The line, not the ray's whole cross-section.
                let cell = Cell {
                    half: [0.; 2],
                    diagonal: 0.,
                    ..*cell
                };
                let material = self.stock.rays[a][index].possible.as_slice();
                covered.clear();
                cuts.clear();
                for i in here {
                    let s = &shadows[*i];
                    let body = &bodies[s.body];
                    kernel.line(
                        body,
                        s.root,
                        1,
                        body.heights,
                        &cell,
                        material,
                        &mut covered,
                        &mut cuts,
                    )?;
                }
                joined(&mut cuts);
                let pose = kernel.pieces.pose;
                let made = |edge: Edge, leaves: bool| end(outline, pose, &cell, edge, leaves);
                if let Some(line) = left(&self.lines[a][index], &cuts, made)? {
                    out.lines.push((index as u32, line));
                }
                Ok(true)
            },
        )?;
        out.visits = budget.visits;
        Ok(out)
    }
}

/// A line as a ray whose bounds are the line's own.
fn ray(line: &[Span]) -> Ray {
    let spans: Vec<[f64; 2]> = line.iter().map(|s| [s[0].at, s[1].at]).collect();
    Ray {
        possible: Spans::from_vec(spans.clone()),
        certain: Spans::from_vec(spans),
    }
}

fn blank_lines(
    spec: &DexelStockSpec,
    grid: DexelGrid,
    blank: Option<&DexelBlank>,
    cancel: &impl CancelSignal,
) -> Result<[Vec<Vec<Span>>; 3], String> {
    let mut out: [Vec<Vec<Span>>; 3] = Default::default();
    let end = |at: f64, slope: [f64; 2]| ShownEnd {
        at,
        slope: slope.map(|s| s as f32),
    };
    for (a, lines) in out.iter_mut().enumerate() {
        cancelled(cancel)?;
        let [u, v] = DexelGrid::cross(a);
        let (lo, hi) = (spec.min_mm[a], spec.max_mm[a]);
        let whole = [end(lo, [0.; 2]), end(hi, [0.; 2])];
        let at = |k: usize, i: usize| spec.min_mm[k] + (i as f64 + 0.5) * grid.step_mm[k];
        let each = |i: usize| [at(u, i % grid.cells[u]), at(v, i / grid.cells[u])];
        *lines = match blank {
            None => vec![vec![whole]; grid.rays(a)],
            Some(DexelBlank::RoundBar {
                axis,
                point_mm,
                radius_mm,
            }) => {
                let along = *axis as usize;
                (0..grid.rays(a))
                    .map(|i| {
                        let c = each(i);
                        let off = [c[0] - point_mm[u], c[1] - point_mm[v]];
                        if along == a {
                            let inside = off[0] * off[0] + off[1] * off[1] < radius_mm * radius_mm;
                            return if inside { vec![whole] } else { vec![] };
                        }
                        let k = usize::from(u == along);
                        let square = radius_mm * radius_mm - off[k] * off[k];
                        if square <= 0. {
                            return vec![];
                        }
                        let half = square.sqrt();
                        let mut ends = [-1., 1.].map(|side: f64| {
                            let mut slope = [0.; 2];
                            slope[k] = -side * off[k] / half;
                            end(point_mm[a] + side * half, slope)
                        });
                        if ends[0].at < lo {
                            ends[0] = whole[0];
                        }
                        if ends[1].at > hi {
                            ends[1] = whole[1];
                        }
                        if ends[0].at < ends[1].at {
                            vec![ends]
                        } else {
                            vec![]
                        }
                    })
                    .collect()
            }
            Some(DexelBlank::Mesh { mesh }) => {
                // A hair off the centres, so that no line runs along an edge.
                let hair = [1.1e-6, 1.7e-6];
                let mut hits: Vec<Vec<(ShownEnd, bool)>> = vec![vec![]; grid.rays(a)];
                for t in mesh.indices() {
                    let p = t.map(|i| mesh.vertices()[i as usize]);
                    let (e, f) = (along(p[1], p[0], -1.), along(p[2], p[0], -1.));
                    let normal = [u, v, a].map(|k| {
                        let (i, j) = ((k + 1) % 3, (k + 2) % 3);
                        e[i] * f[j] - e[j] * f[i]
                    });
                    if normal[2] == 0. {
                        continue;
                    }
                    let slope = [-normal[0] / normal[2], -normal[1] / normal[2]];
                    let range = |k: usize, by: f64| {
                        let of = p.map(|p| (p[k] - spec.min_mm[k] - by) / grid.step_mm[k] - 0.5);
                        let low = of.into_iter().fold(f64::INFINITY, f64::min).ceil().max(0.);
                        let high = of.into_iter().fold(f64::NEG_INFINITY, f64::max).floor();
                        (low as usize)..((high + 1.).max(0.) as usize).min(grid.cells[k])
                    };
                    for iv in range(v, hair[1]) {
                        for iu in range(u, hair[0]) {
                            let c = [at(u, iu) + hair[0], at(v, iv) + hair[1]];
                            let side = |i: usize| {
                                let (q, r) = (p[i], p[(i + 1) % 3]);
                                (r[u] - q[u]) * (c[1] - q[v]) - (r[v] - q[v]) * (c[0] - q[u])
                            };
                            let s = [side(0), side(1), side(2)];
                            if s.iter().all(|s| *s >= 0.) || s.iter().all(|s| *s <= 0.) {
                                let x = p[0][a]
                                    + slope[0] * (c[0] - p[0][u])
                                    + slope[1] * (c[1] - p[0][v]);
                                hits[iv * grid.cells[u] + iu]
                                    .push((end(x.clamp(lo, hi), slope), normal[2] < 0.));
                            }
                        }
                    }
                }
                hits.into_iter()
                    .map(|mut hits| {
                        hits.sort_by(|a, b| a.0.at.total_cmp(&b.0.at));
                        let (mut line, mut from, mut deep) = (vec![], None, 0);
                        for (end, enters) in hits {
                            if enters {
                                if deep == 0 {
                                    from = Some(end);
                                }
                                deep += 1;
                            } else {
                                deep -= 1;
                                if deep == 0
                                    && let Some(from) = from.take()
                                    && end.at > from.at + SLIVER_MM
                                {
                                    line.push([from, end]);
                                }
                            }
                        }
                        line
                    })
                    .collect()
            }
        };
    }
    Ok(out)
}
