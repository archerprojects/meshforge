//! MeshForge — the Thicken Walls and Thicken Shell tools | v1.0.0 | Thursday 31 December 2026
//!
//! Thicken Walls in Generate → Mesh (`forge_rebuild::thicken`), the fix for
//! Thin Faces: choosing T in the fault key opens it too. Its table sits in
//! Operation Inputs: a row per vertex group and one for the points in none
//! (Role, Thickness, Rule, Justification, Meld), and the table's Meld. A
//! slow tool, as Hollow: **Preview** runs on a worker and shows the result
//! as one undo step, **Apply** keeps it, **Cancel** takes it back. The
//! groups' rows last for the session, by group name; the Ungrouped row and
//! the table's Meld are saved. A new row's thickness starts at the
//! printer's Minimum Wall.
//!
//! **Thicken Shell** (`forge_rebuild::shell`, 0.0.38) works the same way on
//! an open sheet: a table of vertex groups (Use, Thickness, Meld), one Side
//! for the sheet (Out or In) and the table's Meld; Preview, Apply, Cancel.

use std::collections::HashMap;
use std::sync::mpsc::Receiver;
use std::time::Instant;

use forge_rebuild::shell::Shelled;
use forge_rebuild::thicken::{Justify, Role, Row, Rule, Thickened};

/// The table's Meld to start with, mm (Claude's value: wide enough that a
/// spot thickened by a few tenths rises gently).
pub const DEFAULT_MELD: f64 = 2.0;

/// Thicken Walls' state.
#[derive(Default)]
pub struct ThickenTool {
    /// The tool is open: its table shows in Operation Inputs.
    pub open: bool,
    /// A Preview is applied and not yet kept or taken back.
    pub previewing: bool,
    /// A Preview running on a worker, and when it began.
    pub running: Option<(Receiver<Result<Thickened, &'static str>>, Instant)>,
    /// Each vertex group's row, by name, for the session.
    pub rows: HashMap<String, Row>,
}

/// Thicken Shell's state.
#[derive(Default)]
pub struct ShellTool {
    /// The tool is open: its table shows in Operation Inputs.
    pub open: bool,
    /// A Preview is applied and not yet kept or taken back.
    pub previewing: bool,
    /// A Preview running on a worker, and when it began.
    pub running: Option<(Receiver<Result<Shelled, &'static str>>, Instant)>,
    /// Each vertex group's row, by name, for the session: `None` when the
    /// group takes no part.
    pub rows: HashMap<String, Option<forge_rebuild::shell::Row>>,
}

/// A role's name as shown.
pub fn role_name(role: Role) -> &'static str {
    match role {
        Role::Off => "Off",
        Role::Keep => "Keep",
        Role::Thicken => "Thicken",
    }
}

/// A rule's name as shown.
pub fn rule_name(rule: Rule) -> &'static str {
    match rule {
        Rule::AtLeast => "At Least",
        Rule::Exactly => "Exactly",
    }
}

/// A justification's name as shown.
pub fn justify_name(justify: Justify) -> &'static str {
    match justify {
        Justify::Centre => "Centre",
        Justify::Out => "Out",
        Justify::In => "In",
    }
}
