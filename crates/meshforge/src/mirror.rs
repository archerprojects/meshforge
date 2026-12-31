//! MeshForge — Mirror tool values | v1.0.0 | Thursday 31 December 2026
//!
//! The Mirror tool's values this session (M07, §4.7; a fast tool, §2 item 23):
//! the plane passes through the 3D cursor, its normal an axis; Flip chooses
//! which side is kept and reflected. The mirror itself is
//! [`forge_repair::mirror`]. When faces are selected (snapshotted when the tool
//! opens) Mirror reflects just that patch across the plane and adds the copy,
//! leaving the rest whole; with nothing selected, the whole active object is
//! symmetrized.

/// Mirror's values. Default: X axis, not flipped.
#[derive(Clone, Copy, PartialEq, Default)]
pub struct MirrorTool {
    /// The plane's normal axis: 0 = X, 1 = Y, 2 = Z.
    pub axis: u8,
    /// Keep and reflect the side the axis points away from, not toward.
    pub flip: bool,
}
