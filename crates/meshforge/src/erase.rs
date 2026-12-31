//! MeshForge — Erase and Fill tool values | v1.0.0 | Thursday 31 December 2026
//!
//! The Erase and Fill tool's values this session (M07, §4.7): the selected
//! faces are deleted and the opening filled, blended to the surround (Faired)
//! or flat. The erase itself is [`forge_repair::erase`]. The selection to
//! erase is snapshotted when the tool opens (held in the shell).

/// Erase and Fill's values.
#[derive(Clone, Copy, PartialEq)]
pub struct EraseFillTool {
    /// Blend the patch to the surround (Faired); else a flat patch.
    pub faired: bool,
}

impl Default for EraseFillTool {
    fn default() -> Self {
        EraseFillTool { faired: true }
    }
}
