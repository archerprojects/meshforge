//! MeshForge — Plane Cut tool values | v1.0.0 | Thursday 31 December 2026
//!
//! The Plane Cut tool's values this session (M07, §4.7; a fast tool, §2 item
//! 23): the plane passes through the 3D cursor, its normal an axis; Flip
//! chooses the kept side, Cap closes the cut. The cut itself is
//! [`forge_repair::plane_cut`].
//!
//! Scope: when faces are selected as the tool opens, the cut is confined to
//! them and every other face is left whole (the snapshot is held in the shell);
//! with nothing selected it cuts the whole active object.

/// Plane Cut's values.
#[derive(Clone, Copy, PartialEq)]
pub struct PlaneCutTool {
    /// The plane's normal axis: 0 = X, 1 = Y, 2 = Z.
    pub axis: u8,
    /// Keep the side the axis points away from, not toward.
    pub flip: bool,
    /// Cap the cut.
    pub cap: bool,
}

impl Default for PlaneCutTool {
    fn default() -> Self {
        PlaneCutTool {
            axis: 0,
            flip: false,
            cap: true,
        }
    }
}
