//! Multi-axis contouring: a cutter led along an edge or a curve on the part
//! with an axis field (#6; `docs/multi-axis.md` 8.7).
//!
//! The curve is a pass of the contact point like any other, so everything
//! of `finish` holds for it: the normal is that of the face being cut (or
//! the one given with the curve, as on a sharp edge to be broken), the tip
//! follows from it, and every move is proven against the part. With a rest
//! threshold it is cut only where the stock still stands: the clean-up of an
//! inside corner a larger cutter left.
//!
//! With a depth the curve is cut into the surface instead, as a groove, with
//! a pointed cutter (`groove`).
use super::{
    field::AxisField,
    finish::{AxisMachine, MultiaxisFinishOperation, MultiaxisPlan, Unreachable},
    groove::GrooveSpec,
    passes::{ContactCurve, ContactPattern},
};
use crate::{
    motion::{Coolant, Vec3},
    stock::{CancelSignal, Stock, StockSpec},
    surface::SurfaceMesh,
    tool::ToolAssembly,
};
use serde::{Deserialize, Serialize};

fn is_zero(v: &f64) -> bool {
    *v == 0.
}
fn is_false(v: &bool) -> bool {
    !*v
}
fn is_refuse(v: &Unreachable) -> bool {
    *v == Unreachable::Refuse
}

/// The fields it shares with [`MultiaxisFinishOperation`] mean the same.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MultiaxisContourOperation<G = SurfaceMesh> {
    pub id: String,
    pub tool: String,
    /// The face being cut along the curves.
    pub surface: G,
    #[serde(default = "Option::default", skip_serializing_if = "Option::is_none")]
    pub part: Option<G>,
    /// Curves on that face, each followed from its first point.
    pub curves: Vec<ContactCurve>,
    /// Cut the curves into the face as grooves this deep, measured along its
    /// normal, with a V-bit or an engraving or chamfer mill. None: the cutter
    /// touches the face along them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub depth_mm: Option<f64>,
    /// With `depth_mm`, and needed there: how far either edge of the groove
    /// may be from where it is in a flat face, which is where the face's
    /// bending across it shows.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_error_mm: Option<f64>,
    pub axis: AxisField,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub avoid_tilt_deg: f64,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub max_deviation_deg: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_turn_deg_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machine: Option<Box<AxisMachine>>,
    #[serde(default, skip_serializing_if = "is_refuse")]
    pub unreachable: Unreachable,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_threshold_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub link_within_mm: Option<f64>,
    /// Follow the curves from their last points.
    #[serde(default, skip_serializing_if = "is_false")]
    pub reverse: bool,
    #[serde(default, skip_serializing_if = "is_zero")]
    pub stock_to_leave_mm: f64,
    pub path_error_mm: f64,
    pub clearance_mm: f64,
    pub retract_mm: f64,
    pub clearance_z_mm: f64,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub tolerance_mm: f64,
    pub spindle_rpm: f64,
    pub work_offset: u8,
    pub tool_number: u32,
    pub length_register: u32,
    pub coolant: Coolant,
}
impl<G> MultiaxisContourOperation<G> {
    pub(crate) fn map_geometry<H, E>(
        self,
        f: &mut impl FnMut(G) -> Result<H, E>,
    ) -> Result<MultiaxisContourOperation<H>, E> {
        Ok(MultiaxisContourOperation {
            surface: f(self.surface)?,
            part: self.part.map(&mut *f).transpose()?,
            id: self.id,
            tool: self.tool,
            curves: self.curves,
            depth_mm: self.depth_mm,
            width_error_mm: self.width_error_mm,
            axis: self.axis,
            avoid_tilt_deg: self.avoid_tilt_deg,
            max_deviation_deg: self.max_deviation_deg,
            max_turn_deg_mm: self.max_turn_deg_mm,
            machine: self.machine,
            unreachable: self.unreachable,
            rest_threshold_mm: self.rest_threshold_mm,
            link_within_mm: self.link_within_mm,
            reverse: self.reverse,
            stock_to_leave_mm: self.stock_to_leave_mm,
            path_error_mm: self.path_error_mm,
            clearance_mm: self.clearance_mm,
            retract_mm: self.retract_mm,
            clearance_z_mm: self.clearance_z_mm,
            feed_mm_min: self.feed_mm_min,
            plunge_mm_min: self.plunge_mm_min,
            tolerance_mm: self.tolerance_mm,
            spindle_rpm: self.spindle_rpm,
            work_offset: self.work_offset,
            tool_number: self.tool_number,
            length_register: self.length_register,
            coolant: self.coolant,
        })
    }
}
impl MultiaxisContourOperation {
    /// The groove it cuts, if it does. What says nothing of a groove is
    /// refused with one.
    fn groove(&self) -> Result<Option<GrooveSpec>, String> {
        let (depth_mm, width_error_mm) = match (self.depth_mm, self.width_error_mm) {
            (None, None) => return Ok(None),
            (Some(depth), Some(error)) => (depth, error),
            (Some(_), None) => return Err("invalid multiaxis_contour parameters: a groove (depth_mm) needs width_error_mm, how far each of its edges may be from where it is in a flat face".into()),
            (None, Some(_)) => return Err("invalid multiaxis_contour parameters: width_error_mm is of a groove; give its depth_mm".into()),
        };
        let refused = [
            (
                self.stock_to_leave_mm != 0.,
                "leaves no stock_to_leave_mm: its depth says how deep it is",
            ),
            (
                self.rest_threshold_mm.is_some(),
                "takes no rest_threshold_mm: it is cut whole",
            ),
            (
                self.link_within_mm.is_some(),
                "takes no link_within_mm: a link along the surface would cut one between two curves",
            ),
            (
                self.curves.iter().any(|c| c.normals.is_some()),
                "is cut square to the surface, or leaning from that by axis: its curves take no normals of their own",
            ),
        ];
        match refused.into_iter().find(|(wrong, _)| *wrong) {
            Some((_, why)) => Err(format!(
                "invalid multiaxis_contour parameters: a groove (depth_mm) {why}"
            )),
            None => Ok(Some(GrooveSpec {
                depth_mm,
                width_error_mm,
            })),
        }
    }
    /// The same cut as passes over the surface.
    fn passes(self) -> MultiaxisFinishOperation {
        MultiaxisFinishOperation {
            id: self.id,
            tool: self.tool,
            surface: self.surface,
            part: self.part,
            pattern: ContactPattern::Curves {
                curves: self.curves,
            },
            stepover_mm: None,
            scallop_height_mm: None,
            max_stepover_mm: None,
            axis: self.axis,
            avoid_tilt_deg: self.avoid_tilt_deg,
            max_deviation_deg: self.max_deviation_deg,
            max_turn_deg_mm: self.max_turn_deg_mm,
            machine: self.machine,
            unreachable: self.unreachable,
            rest_threshold_mm: self.rest_threshold_mm,
            link_within_mm: self.link_within_mm,
            one_way: true,
            reverse: self.reverse,
            stock_to_leave_mm: self.stock_to_leave_mm,
            path_error_mm: self.path_error_mm,
            clearance_mm: self.clearance_mm,
            retract_mm: self.retract_mm,
            clearance_z_mm: self.clearance_z_mm,
            feed_mm_min: self.feed_mm_min,
            plunge_mm_min: self.plunge_mm_min,
            tolerance_mm: self.tolerance_mm,
            spindle_rpm: self.spindle_rpm,
            work_offset: self.work_offset,
            tool_number: self.tool_number,
            length_register: self.length_register,
            coolant: self.coolant,
        }
    }
    /// The plan, against the stock left by the operations before it where
    /// there is one (rest contouring needs it).
    pub fn plan(
        self,
        assembly: &ToolAssembly,
        spec: &StockSpec,
        stock: Option<&Stock>,
        initial: Vec3,
        first_id: u64,
        cancel: &impl CancelSignal,
    ) -> Result<MultiaxisPlan, String> {
        let groove = self.groove()?;
        MultiaxisPlan::plan(
            self.passes(),
            "multiaxis_contour",
            groove,
            assembly,
            spec,
            stock,
            initial,
            first_id,
            cancel,
        )
    }
}
