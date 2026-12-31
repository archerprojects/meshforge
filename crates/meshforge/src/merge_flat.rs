//! MeshForge — Merge Flat tool values | v1.0.0 | Thursday 31 December 2026
//!
//! The Merge Flat tool's values this session (M07, §4.7; a fast tool, §2 item
//! 23): faces meeting within the Angle are joined into one n-gon each. The
//! merge itself is [`forge_repair::merge_flat`]. When faces are selected the
//! merge is scoped to them (snapshotted when the tool opens), leaving every
//! other face whole; with nothing selected, the whole active object.

/// Merge Flat's values.
#[derive(Clone, Copy, PartialEq)]
pub struct MergeFlatTool {
    /// Faces whose dihedral angle is within this, in degrees, are joined.
    pub angle: f64,
}

impl Default for MergeFlatTool {
    fn default() -> Self {
        MergeFlatTool { angle: 1.0 }
    }
}
