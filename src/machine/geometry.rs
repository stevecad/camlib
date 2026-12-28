//! Continuous translation of closed convex solids. Face normals and edge
//! cross products are the separating axes (Eberly, sections 4 and 6):
//! https://www.geometrictools.com/Documentation/MethodOfSeparatingAxes.pdf
//! Projection enclosures prove an entire interval clear. Point evaluations
//! supply collision witnesses only; they never prove a motion clear.
use crate::{
    motion::Vec3,
    stock::CancelSignal,
    turning::{body::clip_polyhedron, ops::hull},
    verification::Status,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub(crate) fn add(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] + b[k])
}
pub(crate) fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}
pub(crate) fn mul(a: Vec3, s: f64) -> Vec3 {
    a.map(|v| v * s)
}
pub(crate) fn dot(a: Vec3, b: Vec3) -> f64 {
    (0..3).map(|k| a[k] * b[k]).sum()
}
pub(crate) fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn norm(a: Vec3) -> f64 {
    a[0].hypot(a[1]).hypot(a[2])
}
pub(crate) fn point(p: Vec3) -> bool {
    p.into_iter().all(|v| v.is_finite() && v.abs() <= 1e6)
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Solid {
    Box {
        min_mm: Vec3,
        max_mm: Vec3,
    },
    /// A closed, outward-wound convex mesh. Concave fixtures are a union of
    /// caller-supplied convex solids, never a silently substituted hull.
    ConvexMesh {
        vertices_mm: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
    },
}

pub(crate) struct Budget<'a, C: CancelSignal> {
    pub remaining: u64,
    pub cancel: &'a C,
}
impl<C: CancelSignal> Budget<'_, C> {
    pub fn tick(&mut self) -> Result<(), String> {
        if self.cancel.is_cancelled() {
            return Err("machine crash check cancelled".into());
        }
        self.remaining = self
            .remaining
            .checked_sub(1)
            .ok_or("machine crash check work budget exceeded; clearance is unproven")?;
        Ok(())
    }
}

#[derive(Clone)]
pub(crate) struct Shape {
    pub vertices: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub edges: Vec<Vec3>,
}
fn unique_axis(axes: &mut Vec<Vec3>, seen: &mut BTreeSet<[u64; 3]>, mut n: Vec3) {
    let length = norm(n);
    if length == 0. {
        return;
    }
    n = mul(n, 1. / length);
    if n.iter().find(|v| **v != 0.).is_some_and(|v| *v < 0.) {
        n = mul(n, -1.);
    }
    n = n.map(|v| if v == 0. { 0. } else { v });
    if seen.insert(n.map(f64::to_bits)) {
        axes.push(n);
    }
}
impl Solid {
    pub(crate) fn prepare<C: CancelSignal>(
        &self,
        tolerance: f64,
        work: &mut Budget<'_, C>,
    ) -> Result<Shape, String> {
        let (vertices, triangles) = match self {
            Self::Box {
                min_mm: a,
                max_mm: b,
            } => {
                if !point(*a) || !point(*b) || (0..3).any(|k| b[k] - a[k] <= tolerance) {
                    return Err(
                        "machine box needs finite ordered bounds larger than the check tolerance"
                            .into(),
                    );
                }
                let v = (0..8)
                    .map(|i| std::array::from_fn(|k| if i & (1 << k) == 0 { a[k] } else { b[k] }))
                    .collect();
                (
                    v,
                    vec![
                        [0, 2, 3],
                        [0, 3, 1],
                        [4, 5, 7],
                        [4, 7, 6],
                        [0, 1, 5],
                        [0, 5, 4],
                        [2, 6, 7],
                        [2, 7, 3],
                        [0, 4, 6],
                        [0, 6, 2],
                        [1, 3, 7],
                        [1, 7, 5],
                    ],
                )
            }
            Self::ConvexMesh {
                vertices_mm,
                triangles,
            } => (vertices_mm.clone(), triangles.clone()),
        };
        if vertices.len() < 4 || vertices.iter().any(|p| !point(*p)) || triangles.len() < 4 {
            return Err("machine mesh needs a finite closed three-dimensional convex solid".into());
        }
        crate::resources::check_memory(
            (vertices.len() as u128 * 8 + triangles.len() as u128 * 16) * 8,
            "machine convex solid",
        )?;
        let mut edge_counts = BTreeMap::new();
        let mut referenced = BTreeSet::new();
        let (mut normals, mut edges, mut normal_keys, mut edge_keys) =
            (vec![], vec![], BTreeSet::new(), BTreeSet::new());
        let mut volume = false;
        for face in triangles {
            work.tick()?;
            if face.iter().any(|i| *i >= vertices.len()) {
                return Err("machine mesh triangle index out of range".into());
            }
            let [a, b, c] = face.map(|i| vertices[i]);
            let n = cross(sub(b, a), sub(c, a));
            if norm(n) <= tolerance * tolerance {
                return Err("machine mesh has a degenerate or sub-resolution triangle".into());
            }
            let coord = |p: Vec3| robust::Coord3D {
                x: p[0],
                y: p[1],
                z: p[2],
            };
            for &p in &vertices {
                work.tick()?;
                let side = robust::orient3d(coord(a), coord(b), coord(c), coord(p));
                if side < 0. {
                    return Err("machine mesh must be convex with outward-wound faces; supply a convex decomposition".into());
                }
                volume |= side > 0.;
            }
            unique_axis(&mut normals, &mut normal_keys, n);
            for k in 0..3 {
                let (i, j) = (face[k], face[(k + 1) % 3]);
                if i == j {
                    return Err("machine mesh has a repeated face vertex".into());
                }
                referenced.insert(i);
                let key = (i.min(j), i.max(j));
                let entry = edge_counts.entry(key).or_insert((0_u32, 0_i32));
                entry.0 += 1;
                entry.1 += if i < j { 1 } else { -1 };
                unique_axis(&mut edges, &mut edge_keys, sub(vertices[j], vertices[i]));
            }
        }
        if !volume
            || referenced.len() != vertices.len()
            || edge_counts.values().any(|v| *v != (2, 0))
        {
            return Err(
                "machine mesh must be a closed consistently wound volume with every vertex used"
                    .into(),
            );
        }
        Ok(Shape {
            vertices,
            normals,
            edges,
        })
    }
}
impl Shape {
    pub(crate) fn contains(
        &self,
        other: &Shape,
        shift: Vec3,
        error: [Vec3; 2],
        tolerance: f64,
    ) -> bool {
        self.normals.iter().all(|&n| {
            let outer = self.project(n);
            let inner = other.project(n);
            let u = Pair::uncertainty(n, error);
            let s = dot(n, shift);
            let guard =
                tolerance + 4096. * f64::EPSILON * (1. + s.abs() + outer[0].abs() + outer[1].abs());
            inner[0] + s + u[0] >= outer[0] + guard && inner[1] + s + u[1] <= outer[1] - guard
        })
    }
    /// Internal enclosing boxes may be degenerate (empty stock faces).
    pub(crate) fn aabb(a: Vec3, b: Vec3) -> Self {
        Self {
            vertices: (0..8)
                .map(|i| std::array::from_fn(|k| if i & (1 << k) == 0 { a[k] } else { b[k] }))
                .collect(),
            normals: vec![[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            edges: vec![[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        }
    }
    /// Circumscribed regular prism. Every circular section is inside it;
    /// the excess radius is bounded by the declared resolution.
    pub(crate) fn cylinder<C: CancelSignal>(
        r: f64,
        z: [f64; 2],
        resolution: f64,
        work: &mut Budget<'_, C>,
    ) -> Result<Self, String> {
        let n = (std::f64::consts::PI / (r / (r + resolution)).acos())
            .ceil()
            .max(4.) as usize;
        crate::resources::check_memory(n as u128 * 256, "machine tool enclosure")?;
        if n as u64 > work.remaining {
            return Err("machine tool enclosure exceeds work budget".into());
        }
        let r = r / (std::f64::consts::PI / n as f64).cos();
        let mut vertices = vec![];
        let mut normals = vec![[0., 0., 1.]];
        let mut edges = vec![[0., 0., 1.]];
        for i in 0..n {
            work.tick()?;
            let angle = std::f64::consts::TAU * i as f64 / n as f64;
            for h in z {
                vertices.push([r * angle.cos(), r * angle.sin(), h]);
            }
            let angle = angle + std::f64::consts::PI / n as f64;
            normals.push([angle.cos(), angle.sin(), 0.]);
            edges.push([-angle.sin(), angle.cos(), 0.]);
        }
        Ok(Self {
            vertices,
            normals,
            edges,
        })
    }
    /// The convex solid of `points`, or one round it whose faces pass none of
    /// the solid's own by more than `resolution`.
    ///
    /// It is cut out of the box round the points, by planes with every point
    /// on their inner side: each stands where the farthest point along its
    /// normal is. So it encloses the points whatever the planes are, is never
    /// larger than that box, and how well the hull's faces were found
    /// ([`face_normals`]) only decides how closely it fits. Of those faces the
    /// one passed the most is cut first, until none is passed by more than
    /// `resolution`: a round of fine chords becomes a few tangent planes, and
    /// a flat side of any size is itself.
    ///
    /// The box's three directions stay among `normals`, first, so what the box
    /// alone shows clear is shown clear by them.
    pub(crate) fn enclosing(points: &[Vec3], resolution: f64) -> Self {
        let bounds = Self::around(points);
        let (lo, hi, scale) = (bounds.vertices[0], bounds.vertices[7], size(points));
        // Points this near each other are one. Every plane stands `grow`
        // farther out than its points: more than all that rounding, and the
        // points taken for one, can take away.
        let eps = 1e-12 * scale;
        let grow = 16. * eps;
        // The box a little farther still, or it would cut a speck off every
        // corner that touches it.
        let (lo, hi) = (lo.map(|v| v - 8. * grow), hi.map(|v| v + 8. * grow));
        let corner =
            |i: usize| std::array::from_fn(|k| if i & (1 << k) == 0 { lo[k] } else { hi[k] });
        let mut faces: Vec<Vec<Vec3>> = [
            [0, 2, 6, 4],
            [1, 5, 7, 3],
            [0, 4, 5, 1],
            [2, 3, 7, 6],
            [0, 1, 3, 2],
            [4, 6, 7, 5],
        ]
        .iter()
        .map(|f| f.map(corner).to_vec())
        .collect();
        let farthest = |n: Vec3| {
            points
                .iter()
                .fold(f64::NEG_INFINITY, |m, p| m.max(dot(n, *p)))
        };
        let passed = |faces: &[Vec<Vec3>], n: Vec3, c: f64| {
            faces
                .iter()
                .flatten()
                .fold(f64::NEG_INFINITY, |m, p| m.max(dot(n, *p)))
                - c
        };
        // Each plane, and how far the solid passes it at most: a cut only
        // lessens that, so it is worked out again only for the greatest.
        let mut planes: Vec<(Vec3, f64, f64)> = face_normals(points)
            .into_iter()
            .map(|n| (n, farthest(n) + grow))
            .map(|(n, c)| (n, c, passed(&faces, n, c)))
            .collect();
        let mut normals = bounds.normals;
        while let Some(k) = (0..planes.len()).max_by(|a, b| planes[*a].2.total_cmp(&planes[*b].2)) {
            let (n, c, before) = planes[k];
            if before <= resolution {
                break;
            }
            let now = passed(&faces, n, c);
            planes[k].2 = now;
            if now < before {
                continue;
            }
            clip_polyhedron(&mut faces, n, c, eps);
            normals.push(n);
            planes.swap_remove(k);
        }
        let mut vertices: Vec<Vec3> = vec![];
        let mut edges: Vec<Vec3> = vec![];
        for face in &faces {
            for (i, &p) in face.iter().enumerate() {
                if !vertices.iter().any(|q| norm(sub(*q, p)) <= eps) {
                    vertices.push(p);
                }
                let along = sub(face[(i + 1) % face.len()], p);
                let length = norm(along);
                if length > 4. * eps {
                    let e = mul(along, 1. / length);
                    if !edges.iter().any(|f| norm(cross(e, *f)) < 1e-9) {
                        edges.push(e);
                    }
                }
            }
        }
        Self {
            vertices,
            normals,
            edges,
        }
    }
    /// The box round `points`.
    pub(crate) fn around(points: &[Vec3]) -> Self {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in points {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        Self::aabb(lo, hi)
    }
    pub(crate) fn transformed(
        &self,
        f: impl Fn(Vec3) -> Vec3,
        direction: impl Fn(Vec3) -> Vec3,
    ) -> Self {
        // WorkFrame validation permits small orthogonality residuals. Use the
        // actual inverse transpose for face normals, not an assumed rotation.
        let [x, y, z] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(&direction);
        let determinant = dot(x, cross(y, z));
        let normal = |n: Vec3| {
            mul(
                add(
                    add(mul(cross(y, z), n[0]), mul(cross(z, x), n[1])),
                    mul(cross(x, y), n[2]),
                ),
                1. / determinant,
            )
        };
        Self {
            vertices: self.vertices.iter().copied().map(f).collect(),
            normals: self.normals.iter().copied().map(normal).collect(),
            edges: self.edges.iter().copied().map(direction).collect(),
        }
    }
    pub(crate) fn project(&self, n: Vec3) -> [f64; 2] {
        self.vertices
            .iter()
            .fold([f64::INFINITY, f64::NEG_INFINITY], |b, p| {
                let s = dot(*p, n);
                [b[0].min(s), b[1].max(s)]
            })
    }
}

/// The greatest coordinate, at least 1.
fn size(points: &[Vec3]) -> f64 {
    points.iter().flatten().fold(1., |m, v| m.max(v.abs()))
}

/// The outward unit normals of the faces of the convex hull of `points`, one
/// or more for each face. [`Shape::enclosing`] stands every plane against the
/// points itself, so a face missed or turned a little by rounding makes that
/// solid larger and never too small. None for points in one plane.
fn face_normals(points: &[Vec3]) -> Vec<Vec3> {
    // A prism along an axis: its sides are those of its section.
    for k in 0..3 {
        let (i, j) = ((k + 1) % 3, (k + 2) % 3);
        let ends = points
            .iter()
            .fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], p| {
                [a.min(p[k]), b.max(p[k])]
            });
        let mut sections = [vec![], vec![]];
        let mut prism = ends[0] < ends[1];
        for p in points {
            match ends.iter().position(|e| *e == p[k]) {
                Some(end) => sections[end].push([p[i], p[j]]),
                None => prism = false,
            }
        }
        if !prism {
            continue;
        }
        for s in &mut sections {
            s.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
            s.dedup();
        }
        let [section, other] = sections;
        if section != other {
            continue;
        }
        // Counter-clockwise: outward is to the right of each side.
        let around = hull(section);
        return (0..around.len())
            .filter_map(|v| {
                let (a, b) = (around[v], around[(v + 1) % around.len()]);
                let mut n = [0.; 3];
                (n[i], n[j]) = (b[1] - a[1], a[0] - b[0]);
                let length = norm(n);
                (length > 0.).then(|| mul(n, 1. / length))
            })
            .collect();
    }
    hull_normals(points)
}

/// [`face_normals`] of any points: each face of the hull grown from four of
/// them, the farthest point outside a face taken next (Barber, Dobkin and
/// Huhdanpaa, "The Quickhull Algorithm for Convex Hulls", ACM TOMS 22, 1996).
fn hull_normals(points: &[Vec3]) -> Vec<Vec3> {
    struct Face {
        corners: [usize; 3],
        n: Vec3,
        c: f64,
        outside: Vec<usize>,
    }
    let face = |corners: [usize; 3]| {
        let [a, b, c] = corners.map(|i| points[i]);
        let n = cross(sub(b, a), sub(c, a));
        let length = norm(n);
        let n = if length > 0. { mul(n, 1. / length) } else { n };
        Face {
            corners,
            n,
            c: dot(n, a),
            outside: vec![],
        }
    };
    let scale = size(points);
    // A point nearer a face than this is on it.
    let on = 1e-9 * scale;
    let most = |f: &dyn Fn(Vec3) -> f64| {
        (0..points.len()).max_by(|a, b| f(points[*a]).total_cmp(&f(points[*b])))
    };
    let Some(a) = most(&|p| -p[0]) else {
        return vec![];
    };
    let from = points[a];
    let Some(b) = most(&|p| norm(sub(p, from))) else {
        return vec![];
    };
    let along = sub(points[b], from);
    let Some(c) = most(&|p| norm(cross(sub(p, from), along))) else {
        return vec![];
    };
    let base = face([a, b, c]);
    let Some(d) = most(&|p| (dot(base.n, p) - base.c).abs()) else {
        return vec![];
    };
    let height = dot(base.n, points[d]) - base.c;
    if height.abs() <= on {
        return vec![];
    }
    let (b, c) = if height > 0. { (c, b) } else { (b, c) };
    let mut faces = Vec::from([[a, b, c], [a, d, b], [b, d, c], [c, d, a]].map(face));
    let assign = |faces: &mut [Face], loose: &mut dyn Iterator<Item = usize>| {
        for i in loose {
            if let Some(f) = faces.iter_mut().find(|f| dot(f.n, points[i]) - f.c > on) {
                f.outside.push(i);
            }
        }
    };
    assign(&mut faces, &mut (0..points.len()));
    // Every round takes one point for good.
    while let Some(k) = faces.iter().position(|f| !f.outside.is_empty()) {
        let (n, c) = (faces[k].n, faces[k].c);
        let above = |i: usize| dot(n, points[i]) - c;
        let Some(&apex) =
            (faces[k].outside.iter()).max_by(|a, b| above(**a).total_cmp(&above(**b)))
        else {
            break;
        };
        let (seen, mut kept): (Vec<Face>, Vec<Face>) = std::mem::take(&mut faces)
            .into_iter()
            .partition(|f| dot(f.n, points[apex]) - f.c > on);
        let sides: BTreeSet<[usize; 2]> = seen
            .iter()
            .flat_map(|f| (0..3).map(|k| [f.corners[k], f.corners[(k + 1) % 3]]))
            .collect();
        let mut new: Vec<Face> = sides
            .iter()
            .filter(|[a, b]| !sides.contains(&[*b, *a]))
            .map(|&[a, b]| face([a, b, apex]))
            .collect();
        let mut loose = seen
            .iter()
            .flat_map(|f| f.outside.iter().copied())
            .filter(|i| *i != apex);
        assign(&mut new, &mut loose);
        kept.append(&mut new);
        faces = kept;
    }
    // A sliver's normal is rounding; the faces beside it have the true one.
    faces
        .iter()
        .filter(|f| {
            let [a, b, c] = f.corners.map(|i| points[i]);
            let longest = [sub(b, a), sub(c, b), sub(a, c)].map(norm);
            let longest = longest.into_iter().fold(0., f64::max);
            norm(cross(sub(b, a), sub(c, a))) > 1e-7 * scale * longest
        })
        .map(|f| f.n)
        .collect()
}

pub(crate) struct Pair {
    axes: Vec<(Vec3, [f64; 2], [f64; 2])>,
    reliable: bool,
    scale: f64,
}
#[derive(Debug, Clone, Copy)]
pub(crate) struct Contact {
    pub status: Status,
    pub fraction: f64,
    pub margin_mm: f64,
}
impl Pair {
    pub(crate) fn new<C: CancelSignal>(
        a: &Shape,
        b: &Shape,
        work: &mut Budget<'_, C>,
    ) -> Result<Self, String> {
        crate::resources::check_memory(
            (a.edges.len() as u128 * b.edges.len() as u128
                + a.normals.len() as u128
                + b.normals.len() as u128)
                * 192,
            "machine separating axes",
        )?;
        let (mut axes, mut seen) = (vec![], BTreeSet::new());
        for &n in a.normals.iter().chain(&b.normals) {
            work.tick()?;
            unique_axis(&mut axes, &mut seen, n);
        }
        let mut reliable = true;
        for &e in &a.edges {
            for &f in &b.edges {
                work.tick()?;
                let n = cross(e, f);
                let l = norm(n);
                if l > 0. && l < 1024. * f64::EPSILON {
                    reliable = false;
                }
                unique_axis(&mut axes, &mut seen, n);
            }
        }
        let scale = a
            .vertices
            .iter()
            .chain(&b.vertices)
            .flatten()
            .map(|v| v.abs())
            .fold(1., f64::max);
        Ok(Self {
            axes: axes
                .into_iter()
                .map(|n| (n, a.project(n), b.project(n)))
                .collect(),
            reliable,
            scale,
        })
    }
    fn guard(&self, tolerance: f64, shift: Vec3) -> f64 {
        tolerance
            + 4096.
                * f64::EPSILON
                * (1. + self.scale + shift.into_iter().map(f64::abs).fold(1., f64::max))
    }
    pub(crate) fn uncertainty(n: Vec3, error: [Vec3; 2]) -> [f64; 2] {
        std::array::from_fn(|s| {
            (0..3)
                .map(|k| n[k] * error[if n[k] >= 0. { s } else { 1 - s }][k])
                .sum()
        })
    }
    fn witness<C: CancelSignal>(
        &self,
        shift: Vec3,
        error: [Vec3; 2],
        tol: f64,
        work: &mut Budget<'_, C>,
    ) -> Result<(Status, f64), String> {
        let mut margin = f64::INFINITY;
        let guard = self.guard(tol, shift);
        for &(n, a, b) in &self.axes {
            work.tick()?;
            let u = Self::uncertainty(n, error);
            let s = dot(n, shift);
            if b[1] + s + u[1] < a[0] - guard || b[0] + s + u[0] > a[1] + guard {
                return Ok((Status::Clear, 0.));
            }
            margin = margin
                .min(b[1] + s + u[0] - a[0])
                .min(a[1] - b[0] - s - u[1]);
        }
        Ok((
            if self.reliable && margin > guard {
                Status::Violation
            } else {
                Status::Uncertain
            },
            (margin - guard).max(0.),
        ))
    }
    pub(crate) fn linear<C: CancelSignal>(
        &self,
        from: Vec3,
        to: Vec3,
        error: [Vec3; 2],
        tol: f64,
        work: &mut Budget<'_, C>,
    ) -> Result<Contact, String> {
        let velocity = sub(to, from);
        let guard = self.guard(tol, from).max(self.guard(tol, to));
        let (mut enter, mut exit) = (0_f64, 1_f64);
        for &(n, a, b) in &self.axes {
            work.tick()?;
            let u = Self::uncertainty(n, error);
            let range = [a[0] - b[1] - u[1] - guard, a[1] - b[0] - u[0] + guard];
            let (s, v) = (dot(n, from), dot(n, velocity));
            if v == 0. {
                if s < range[0] || s > range[1] {
                    return Ok(Contact {
                        status: Status::Clear,
                        fraction: 0.,
                        margin_mm: 0.,
                    });
                }
            } else {
                let t0 = (range[0] - s) / v;
                let t1 = (range[1] - s) / v;
                enter = enter.max(t0.min(t1).next_down());
                exit = exit.min(t0.max(t1).next_up());
                if enter > exit {
                    return Ok(Contact {
                        status: Status::Clear,
                        fraction: 0.,
                        margin_mm: 0.,
                    });
                }
            }
        }
        let t = (enter + exit) / 2.;
        let (status, margin) = self.witness(add(from, mul(velocity, t)), error, tol, work)?;
        Ok(Contact {
            status: if status == Status::Clear {
                Status::Uncertain
            } else {
                status
            },
            fraction: t,
            margin_mm: margin,
        })
    }
    /// `speed` bounds the complete relative trajectory's length over unit
    /// parameter time, including all transformed axis coefficients.
    pub(crate) fn curved<C: CancelSignal>(
        &self,
        pose: impl Fn(f64) -> Result<Vec3, String>,
        speed: f64,
        error: [Vec3; 2],
        tol: f64,
        resolution: f64,
        work: &mut Budget<'_, C>,
    ) -> Result<Contact, String> {
        let mut stack = vec![(0., 1.)];
        let mut possible = None;
        while let Some((a, b)) = stack.pop() {
            work.tick()?;
            let mid = (a + b) / 2.;
            let shift = pose(mid)?;
            let radius = speed * (b - a) / 2.;
            let broad = [sub(error[0], [radius; 3]), add(error[1], [radius; 3])];
            if self.witness(shift, broad, tol, work)?.0 == Status::Clear {
                continue;
            }
            let (status, margin) = self.witness(shift, error, tol, work)?;
            if status == Status::Violation {
                return Ok(Contact {
                    status,
                    fraction: mid,
                    margin_mm: margin,
                });
            }
            if speed * (b - a) <= resolution || mid == a || mid == b {
                possible.get_or_insert(Contact {
                    status: Status::Uncertain,
                    fraction: mid,
                    margin_mm: 0.,
                });
            } else {
                stack.push((mid, b));
                stack.push((a, mid));
            }
        }
        Ok(possible.unwrap_or(Contact {
            status: Status::Clear,
            fraction: 0.,
            margin_mm: 0.,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn translated_boxes_check_entire_paths_and_offset_ranges() {
        let mut work = Budget {
            remaining: 100000,
            cancel: &crate::stock::NEVER,
        };
        let a = Solid::Box {
            min_mm: [-1.; 3],
            max_mm: [1.; 3],
        }
        .prepare(1e-6, &mut work)
        .unwrap();
        let pair = Pair::new(&a, &a, &mut work).unwrap();
        let contact = pair
            .linear([-5., 0., 0.], [5., 0., 0.], [[0.; 3]; 2], 1e-6, &mut work)
            .unwrap();
        assert_eq!(contact.status, Status::Violation);
        assert!(contact.fraction > 0. && contact.fraction < 1.);
        assert_eq!(
            pair.linear([-5., 3., 0.], [5., 3., 0.], [[0.; 3]; 2], 1e-6, &mut work)
                .unwrap()
                .status,
            Status::Clear
        );
        assert_eq!(
            pair.linear([-5., 2., 0.], [5., 2., 0.], [[0.; 3]; 2], 1e-6, &mut work)
                .unwrap()
                .status,
            Status::Uncertain
        );
        assert_ne!(
            pair.linear(
                [-5., 3., 0.],
                [5., 3., 0.],
                [[-2.; 3], [2.; 3]],
                1e-6,
                &mut work
            )
            .unwrap()
            .status,
            Status::Clear
        );
    }

    /// Every face of the hull of a few points, by trying every three of them:
    /// (outward normal, how far out).
    fn faces(points: &[Vec3]) -> Vec<(Vec3, f64)> {
        let mut found = vec![];
        for i in 0..points.len() {
            for j in i + 1..points.len() {
                for k in j + 1..points.len() {
                    let n = cross(sub(points[j], points[i]), sub(points[k], points[i]));
                    let length = norm(n);
                    if length < 1e-9 {
                        continue;
                    }
                    let n = mul(n, 1. / length);
                    for n in [n, mul(n, -1.)] {
                        let c = dot(n, points[i]);
                        if points.iter().all(|p| dot(n, *p) <= c + 1e-9) {
                            found.push((n, c));
                        }
                    }
                }
            }
        }
        found
    }
    /// Directions spread evenly over the sphere.
    fn directions(count: usize) -> impl Iterator<Item = Vec3> {
        (0..count).map(move |k| {
            let z = 1. - (2. * k as f64 + 1.) / count as f64;
            let (sin, cos) = (k as f64 * 2.399963229728653).sin_cos();
            let r = (1. - z * z).sqrt();
            [r * cos, r * sin, z]
        })
    }

    #[test]
    fn an_enclosing_solid_holds_its_points_and_passes_no_face_by_more_than_asked() {
        let mut seed = 7_u64;
        let mut random = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1_u64 << 31) as f64 * 2. - 1.
        };
        for round in 0..60 {
            let size = [0.3, 12., 400.][round % 3];
            let points: Vec<Vec3> = (0..5 + round % 14)
                .map(|_| std::array::from_fn(|k| size * random() + 30. * k as f64))
                .collect();
            let truth = faces(&points);
            for resolution in [1e-6, 0.05 * size] {
                let s = Shape::enclosing(&points, resolution);
                for n in directions(500).chain(s.normals.iter().copied()) {
                    let (own, held) = (s.project(n)[1], points.iter().map(|p| dot(n, *p)));
                    assert!(
                        held.fold(f64::NEG_INFINITY, f64::max) <= own,
                        "{round} {n:?}"
                    );
                }
                // The faces of the solid are its normals': no vertex is
                // outside the box, or any true face, by more than asked.
                let bounds = Shape::around(&points);
                for v in &s.vertices {
                    for k in 0..3 {
                        let [lo, hi] = [bounds.vertices[0][k], bounds.vertices[7][k]];
                        assert!(lo - 1e-7 < v[k] && v[k] < hi + 1e-7, "{round}");
                    }
                    for (n, c) in &truth {
                        let over = dot(*n, *v) - c;
                        assert!(over <= resolution + 1e-7, "{round}: {over}");
                    }
                }
            }
        }
        // A cube with points on its faces, edges and inside is that cube.
        let grid = |k: usize| [0., 1., 3.][k];
        let cube: Vec<Vec3> = (0..27)
            .map(|i| [grid(i % 3), grid(i / 3 % 3), grid(i / 9)])
            .collect();
        let s = Shape::enclosing(&cube, 1e-3);
        assert_eq!(
            (s.vertices.len(), s.normals.len(), s.edges.len()),
            (8, 3, 3)
        );
        // The same cube turned has its own six sides, and no more.
        let (sin, cos) = 0.4_f64.sin_cos();
        let turn = |p: Vec3| {
            let q = [p[0] * cos - p[1] * sin, p[0] * sin + p[1] * cos, p[2]];
            [q[0], q[1] * cos - q[2] * sin, q[1] * sin + q[2] * cos]
        };
        let turned: Vec<Vec3> = cube.iter().map(|p| turn(*p)).collect();
        let s = Shape::enclosing(&turned, 1e-3);
        assert_eq!((s.vertices.len(), s.edges.len()), (8, 3));
        // Points of one plane, one line and one place have a box round them.
        for flat in [
            vec![[0.; 3], [1., 0., 1.], [0., 1., 1.], [1., 1., 2.]],
            vec![[0.; 3], [1., 1., 1.], [2., 2., 2.]],
            vec![[5.; 3]; 4],
        ] {
            let s = Shape::enclosing(&flat, 1e-3);
            for n in directions(200) {
                assert!(flat.iter().all(|p| dot(n, *p) <= s.project(n)[1]));
            }
        }
    }

    /// What it costs to look at a turned bar as the prism round it, not as a
    /// box: nothing where the box is clear, and this once where it is not.
    #[test]
    fn a_bar_as_a_prism_costs_some_hundred_directions() {
        let tests = |tool: &Shape, bar: &Shape| {
            let mut work = Budget {
                remaining: 1_000_000,
                cancel: &crate::stock::NEVER,
            };
            let pair = Pair::new(tool, bar, &mut work).unwrap();
            pair.linear([0.; 3], [0., 0., 1.], [[0.; 3]; 2], 1e-5, &mut work)
                .unwrap();
            1_000_000 - work.remaining
        };
        let mut work = Budget {
            remaining: 1_000_000,
            cancel: &crate::stock::NEVER,
        };
        let block = Shape::aabb([10., 10., -30.], [30., 30., -10.]);
        // An insert's wedge, 35 degrees, with a round nose of 0.8.
        let mut wedge = vec![];
        for y in [0., -3.] {
            wedge.push([14.1, y, -5.]);
            wedge.push([14.1, y, 5.]);
            for k in 0..=72 {
                let (sin, cos) = (107.5 + 2.014 * k as f64).to_radians().sin_cos();
                wedge.push([0.8 * cos, y, 0.8 * sin]);
            }
        }
        let wedge = Shape::enclosing(&wedge, 0.05);
        for r in [10., 20., 100.] {
            let square = Shape::aabb([-r, -r, -60.], [r, r, 0.]);
            let ring = Shape::cylinder(r, [-60., 0.], 0.05, &mut work).unwrap();
            for (what, tool) in [("block", &block), ("insert", &wedge)] {
                let (a, b) = (tests(tool, &square), tests(tool, &ring));
                println!("bar {r}, {what}: box {a} axis tests, prism {b}");
                assert!(a < 100 && b < 2_500, "{r} {what}: {a} {b}");
            }
        }
    }
}
