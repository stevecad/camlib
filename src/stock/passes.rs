//! What passes emptied that no level pass of a flat cutter did (#732): along
//! sloped lines and helices, and with a ball, a bull nose or another cutter
//! that is not flat. Kept beside the committed columns, never among them:
//! those say what floor was cut, and the engagement scenes, the air moves, the
//! union rule and the planners that choose a path by them read every one of
//! them so. These answer one question, `Stock::cut_clearance`.
use super::*;
use crate::engagement::cover::{self, ClearedPass};

#[derive(Debug)]
struct Node {
    bounds: [Point; 2],
    /// The lowest height any pass below emptied anything from.
    lowest: f64,
    size: usize,
    kind: Kind,
}
#[derive(Debug)]
enum Kind {
    Leaf(ClearedPass),
    Branch([Arc<Node>; 2]),
}

/// The passes in the order they were committed, as a persistent binary forest
/// (as `CommittedColumns`: clones share it, an append takes O(log N)).
#[derive(Clone, Debug, Default)]
pub(super) struct ClearedPasses {
    roots: Vec<Arc<Node>>,
    count: usize,
}
impl ClearedPasses {
    pub(super) fn append(&mut self, pass: ClearedPass) {
        if self.count == MAX_COMMITTED_COLUMNS {
            // One proof less later on, never a wrong one.
            return;
        }
        let mut node = Arc::new(Node {
            bounds: pass.bounds(),
            lowest: pass.lowest(),
            size: 1,
            kind: Kind::Leaf(pass),
        });
        while self.roots.last().is_some_and(|r| r.size == node.size) {
            let left = self.roots.pop().unwrap();
            node = Arc::new(Node {
                bounds: [
                    std::array::from_fn(|k| left.bounds[0][k].min(node.bounds[0][k])),
                    std::array::from_fn(|k| left.bounds[1][k].max(node.bounds[1][k])),
                ],
                lowest: left.lowest.min(node.lowest),
                size: 2 * node.size,
                kind: Kind::Branch([left, node]),
            });
        }
        self.roots.push(node);
        self.count += 1;
    }
    /// Those whose reach meets the box `area` and that emptied something from
    /// no higher than `height`; None when `work` runs out.
    fn near(
        &self,
        area: [Point; 2],
        height: f64,
        work: &mut u64,
        cancel: &impl CancelSignal,
    ) -> Result<Option<Vec<&ClearedPass>>, String> {
        let mut out = vec![];
        let mut stack: Vec<&Node> = self.roots.iter().map(AsRef::as_ref).collect();
        while let Some(node) = stack.pop() {
            cancelled(cancel)?;
            if *work == 0 {
                return Ok(None);
            }
            *work -= 1;
            if node.lowest > height || apart(node.bounds, area) {
                continue;
            }
            match &node.kind {
                Kind::Leaf(pass) => out.push(pass),
                Kind::Branch([left, right]) => stack.extend([left.as_ref(), right.as_ref()]),
            }
        }
        Ok(Some(out))
    }
    /// Every pass, oldest first.
    pub(super) fn all(&self) -> Vec<&ClearedPass> {
        let mut out = Vec::with_capacity(self.count);
        let mut stack: Vec<&Node> = self.roots.iter().rev().map(AsRef::as_ref).collect();
        while let Some(node) = stack.pop() {
            match &node.kind {
                Kind::Leaf(pass) => out.push(pass),
                Kind::Branch([left, right]) => stack.extend([right.as_ref(), left.as_ref()]),
            }
        }
        out
    }
}
fn apart(a: [Point; 2], b: [Point; 2]) -> bool {
    (0..2).any(|k| a[0][k] > b[1][k] || a[1][k] < b[0][k])
}

/// The straight move that holds, in plan, the way of an arc in a vertical
/// plane, at its lowest tip, and its path error (`engagement::cover`, module
/// documentation: that error is one of height and of length too).
fn under_vertical_arc(motion: &Motion, tolerance_mm: f64) -> Option<(Motion, f64)> {
    let Curve::Arc { start, plane, .. } = motion.curve else {
        return None;
    };
    let along = match plane {
        Plane::Xy => return None,
        Plane::Xz => 0,
        Plane::Yz => 1,
    };
    let bounds = motion.curve.prepare(tolerance_mm).ok()?.bounds();
    let error = crate::verification::path_error(motion, tolerance_mm);
    let at = |v: f64| {
        let mut p = start;
        p[along] = v;
        p[2] = bounds.min[2] - error;
        p
    };
    let curve = Curve::Line {
        start: at(bounds.min[along] - error),
        end: at(bounds.max[along] + error),
    };
    Some((
        Motion {
            curve,
            ..motion.clone()
        },
        error,
    ))
}

impl Stock {
    /// What this move empties besides a committed column, if nothing stands
    /// over the cutter anywhere along it: nothing for a level pass of a flat
    /// cutter (that is a column), one that goes straight up or down, or a
    /// cutter with no full radius up to the end of its flutes. And nothing in
    /// a stock no higher than the flutes are long: the tool that cut it then
    /// never has anything of it over them.
    pub(super) fn pass_cleared_by(
        &self,
        tool: &PreparedAssembly,
        motion: &Motion,
        tolerance_mm: f64,
    ) -> Option<ClearedPass> {
        let cutter = tool.cutter();
        let full_from = cutter.full_radius_from()?;
        let level = full_from == 0. && motion.curve.start()[2] == motion.curve.end()[2];
        let higher =
            self.spec.max_mm[2] - self.spec.min_mm[2] > cutter.definition().cutting_length_mm;
        if level || !higher || !motion.kind.cuts() {
            return None;
        }
        let radius = cutter.definition().diameter_mm / 2.;
        ClearedPass::from_motion(motion, radius, full_from, tolerance_mm)
    }

    /// `history_clearance` (or `flutes_end_clearance`, for `Floor::FlutesEnd`)
    /// by everything the committed passes emptied, not only by the level ones
    /// of flat cutters: where those do not prove the section clear, the passes
    /// it follows point by point do (`engagement::cover`, certificate 5), or,
    /// along an arc in a vertical plane, the level ones under all of it.
    ///
    /// What asks whether a move may be made asks this: an operation deeper
    /// than its flutes before it hands one out, the stock before it is cut,
    /// the stock-contact check. A planner that takes one way or another by the
    /// answer keeps to `history_clearance`.
    ///
    /// What is looked up beyond the level passes is charged to `work` where it
    /// proves something; a "no" costs what it always did, so that nothing
    /// that is counted changes where these passes do not help.
    pub(crate) fn cut_clearance(
        &self,
        motion: &Motion,
        radius: f64,
        height: f64,
        on: Floor,
        work: &mut u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let level = match on {
            Floor::FlutesEnd => self.flutes_end_clearance(motion, radius, height, work, cancel)?,
            _ => self.history_clearance(motion, radius, height, work, cancel)?,
        };
        if level || self.heightfield_unproven {
            return Ok(level);
        }
        let mut left = *work;
        let clear = self.other_clearance(motion, radius, height, on, &mut left, cancel)?;
        if clear {
            *work = left;
        }
        Ok(clear)
    }
    fn other_clearance(
        &self,
        motion: &Motion,
        radius: f64,
        height: f64,
        on: Floor,
        work: &mut u64,
        cancel: &impl CancelSignal,
    ) -> Result<bool, String> {
        let tolerance = self.committed_columns.tolerance_mm;
        if let Curve::Arc {
            plane: Plane::Xz | Plane::Yz,
            ..
        } = motion.curve
        {
            return match under_vertical_arc(motion, tolerance) {
                Some((under, error)) => {
                    let bottom = under.curve.start()[2] + height;
                    self.columns_hold(&under.curve, radius, bottom, error, work, cancel, on)
                }
                None => Ok(false),
            };
        }
        let (a, b) = (motion.curve.start(), motion.curve.end());
        let (mut lo, mut hi) = (
            [a[0].min(b[0]), a[1].min(b[1])],
            [a[0].max(b[0]), a[1].max(b[1])],
        );
        if let Curve::Arc { center, .. } | Curve::Helix { center, .. } = motion.curve {
            let r = (a[0] - center[0]).hypot(a[1] - center[1]);
            for k in 0..2 {
                lo[k] = lo[k].min(center[k] - r);
                hi[k] = hi[k].max(center[k] + r);
            }
        }
        // The highest the section's bottom comes: what was emptied from
        // higher up is no use to it. (More than the last digits it is
        // compared to.)
        let highest = a[2].max(b[2]) + height + 1e-6;
        if !(highest.is_finite() && lo.iter().chain(&hi).all(|v| v.is_finite())) {
            return Ok(false);
        }
        let Some(mut passes) = self.passes.near([lo, hi], highest, work, cancel)? else {
            return Ok(false);
        };
        let mut level = vec![];
        let mut stack: Vec<&ColumnNode> = self
            .committed_columns
            .roots
            .iter()
            .map(AsRef::as_ref)
            .collect();
        while let Some(node) = stack.pop() {
            cancelled(cancel)?;
            if *work == 0 {
                return Ok(false);
            }
            *work -= 1;
            let reach = node.reach();
            if reach.min_floor > highest || apart(reach.bounds, [lo, hi]) {
                continue;
            }
            match node {
                ColumnNode::Leaf { column, .. } => level.push(ClearedPass::level(&column.sweep)),
                ColumnNode::Branch { children, .. } => {
                    stack.extend([children[0].as_ref(), children[1].as_ref()]);
                }
            }
        }
        passes.extend(&level);
        let reach = self
            .spec
            .min_mm
            .iter()
            .chain(&self.spec.max_mm)
            .fold(0., |m: f64, v| m.max(v.abs()));
        Ok(cover::follows(
            &passes,
            &motion.curve,
            radius,
            height,
            reach,
            on,
        ))
    }

    /// `committed_clearance_fingerprint` with what the other passes emptied:
    /// all that `cut_clearance` reads.
    pub(crate) fn cut_clearance_fingerprint(&self) -> [u8; 32] {
        let mut hash = Sha256::new();
        hash.update(b"camlib-cut-clearance-v1");
        hash.update(self.committed_clearance_fingerprint());
        for pass in self.passes.all() {
            let (tag, words) = pass.encode();
            hash.update([tag]);
            for word in words {
                hash.update(word.to_le_bytes());
            }
        }
        hash.finalize().into()
    }
}
