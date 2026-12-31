//! MeshForge — the Remesh tool | v1.0.0 | Thursday 31 December 2026
//!
//! **Remesh** in Generate → Create (production notes §4.21;
//! `forge_remesh::isotropic`). Its table sits in Operation Inputs: a row
//! per vertex group and one for the faces in none, each **Keep**, **Edge
//! Length** (mm), **Tolerance** (mm off the original) or **Count** (faces),
//! and the **Feature Angle** (°; 0 is not set, and no crease is held).
//! Tolerance and Count rows size faces by curvature, between the
//! **Shortest Edge** and the **Longest Edge**, a Tolerance met by the
//! **Measured** choice, Worst or Average (§4.21; 0.0.50). The **Output**
//! is Tris, Quads or Mixed (`forge_remesh::quad`; 0.0.51), with Mixed's
//! **Weighting** and the **Variant**. A slow tool, as Thicken Walls: **Preview** runs on a
//! worker and shows the result as one undo step with each row's figures,
//! **Apply** keeps it, **Cancel** takes it back. Above
//! [`ASK_ABOVE`] faces, Preview asks first.
//!
//! **Which row a face takes:** a selected face (or one touching a selected
//! point or edge) takes the **Selected** row, shown while anything is
//! selected and starting on Edge Length, so Select All then Remesh remeshes
//! everything (Overwatch, Friday 13 November 2026); else Keep wins (a face
//! with a point in a Keep group stays); else the Edge Length group holding
//! all its points, the shortest Edge Length if several, else the first of
//! them in the list; else Ungrouped. A value not typed (0) keeps the row's
//! faces. Groups' rows and the Selected row last for the session; the
//! Ungrouped row and the values beside the table are saved.

use std::collections::HashMap;
use std::sync::mpsc::Receiver;
use std::time::Instant;

use forge_mesh::raw::RawMesh;
use forge_remesh::isotropic::{KEEP, Measure, Remeshed, RowFigures, Target};
use serde::{Deserialize, Serialize};

/// Above this many faces, Preview asks first (Overwatch, Thursday 12
/// November 2026).
pub const ASK_ABOVE: u64 = 10_000_000;

/// A row's setting.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Setting {
    /// The row's faces stay.
    #[default]
    Keep,
    /// Even faces at a length, mm.
    EdgeLength,
    /// The fewest faces within a distance of the original, mm.
    Tolerance,
    /// About a number of faces.
    Count,
}

impl Setting {
    /// Its name in the table.
    pub fn label(self) -> &'static str {
        match self {
            Setting::Keep => "Keep",
            Setting::EdgeLength => "Edge Length",
            Setting::Tolerance => "Tolerance",
            Setting::Count => "Count",
        }
    }
}

/// One row of the table.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(from = "RowFile")]
pub struct RemeshRow {
    pub setting: Setting,
    /// The Edge Length, mm; 0 until typed.
    pub length: f64,
    /// The Tolerance, mm; 0 until typed.
    pub tolerance: f64,
    /// The Count, faces; 0 until typed.
    pub count: u64,
}

/// A row as saved, before 0.0.50 too (`edge_length = true`).
#[derive(Default, Deserialize)]
#[serde(default)]
struct RowFile {
    setting: Option<Setting>,
    edge_length: bool,
    length: f64,
    tolerance: f64,
    count: u64,
}

impl From<RowFile> for RemeshRow {
    fn from(f: RowFile) -> Self {
        Self {
            setting: f.setting.unwrap_or(if f.edge_length {
                Setting::EdgeLength
            } else {
                Setting::Keep
            }),
            length: f.length,
            tolerance: f.tolerance,
            count: f.count,
        }
    }
}

impl RemeshRow {
    /// A row on Edge Length.
    #[cfg(test)]
    pub fn edge_length(length: f64) -> Self {
        Self {
            setting: Setting::EdgeLength,
            length,
            ..Self::default()
        }
    }

    /// What the engine takes: a value of 0 keeps.
    pub fn target(self) -> Target {
        match self.setting {
            Setting::Keep => Target::Keep,
            Setting::EdgeLength => Target::Length(self.length.max(0.0)),
            Setting::Tolerance => Target::Tolerance(self.tolerance.max(0.0)),
            Setting::Count => Target::Count(self.count),
        }
    }
}

/// How a Tolerance is met, as saved.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Measured {
    /// No point further.
    #[default]
    Worst,
    /// The mean distance.
    Average,
}

impl From<Measured> for Measure {
    fn from(m: Measured) -> Self {
        match m {
            Measured::Worst => Measure::Worst,
            Measured::Average => Measure::Average,
        }
    }
}

/// What Remesh makes, as saved.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Output {
    /// Triangles (the isotropic remesh).
    #[default]
    Tris,
    /// Every face a quad.
    Quads,
    /// Quads, triangles only where needed, by the Weighting.
    Mixed,
}

impl Output {
    /// The name shown.
    pub fn label(self) -> &'static str {
        match self {
            Output::Tris => "Tris",
            Output::Quads => "Quads",
            Output::Mixed => "Mixed",
        }
    }
}

/// What a Preview's worker sends back.
pub enum Outcome {
    /// The remesh, to show.
    Done(Box<Remeshed>),
    /// Above [`ASK_ABOVE`] faces: about this many, ask first.
    Ask(u64),
    /// Nothing made, and why.
    Failed(&'static str),
}

/// Remesh's state.
#[derive(Default)]
pub struct RemeshTool {
    /// Its table shows in Operation Inputs.
    pub open: bool,
    /// A Preview is applied and not yet kept or taken back.
    pub previewing: bool,
    /// A Preview running on a worker, and when it began.
    pub running: Option<(Receiver<Outcome>, Instant)>,
    /// Each vertex group's row, by name, for the session.
    pub rows: HashMap<String, RemeshRow>,
    /// The estimate Preview is asking about.
    pub asking: Option<u64>,
    /// The last Preview's figures, by row name.
    pub figures: Vec<(String, RowFigures)>,
    /// The Selected row, for the session.
    pub selected: RemeshRow,
    /// The Selected row has been set up: it starts on Edge Length.
    pub selected_set: bool,
}

/// The engine's rows (each group's, then Ungrouped's, then the Selected
/// row's when `selected` gives one set, with the faces it covers) and
/// each face's row.
pub fn face_rows(
    mesh: &RawMesh,
    rows: &[RemeshRow],
    ungrouped: RemeshRow,
    selected: Option<(&[bool], RemeshRow)>,
) -> (Vec<Target>, Vec<u32>) {
    let groups = mesh.vertex_groups();
    let mut targets: Vec<Target> = rows.iter().map(|r| r.target()).collect();
    targets.resize(groups.len(), Target::Keep);
    targets.push(ungrouped.target());
    let none = groups.len() as u32;
    // A Selected row with no value takes nothing: the faces follow their
    // groups and Ungrouped (0.0.49).
    let selected = selected.filter(|(_, row)| row.target().is_set());
    if let Some((_, row)) = selected {
        targets.push(row.target());
    }
    let chosen = none + 1;
    // Among groups holding a face: the shortest Edge Length, else the
    // first in the list.
    let order = |g: usize| match targets[g] {
        Target::Length(l) => (0, l),
        _ => (1, g as f64),
    };
    let face_row = (0..mesh.face_count())
        .map(|f| {
            if !mesh.is_live(f) {
                return KEEP;
            }
            if selected.is_some_and(|(scope, _)| scope.get(f).copied().unwrap_or(false)) {
                return chosen;
            }
            let c = mesh.face(f);
            let row = |g: usize| rows.get(g).copied().unwrap_or_default();
            let in_group = |g: usize, v: u32| groups[g].weight(v as usize).is_some();
            if (0..groups.len())
                .any(|g| row(g).setting == Setting::Keep && c.iter().any(|&v| in_group(g, v)))
            {
                return KEEP;
            }
            (0..groups.len())
                .filter(|&g| row(g).setting != Setting::Keep && c.iter().all(|&v| in_group(g, v)))
                .min_by(|&a, &b| {
                    order(a)
                        .partial_cmp(&order(b))
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .map_or(none, |g| g as u32)
        })
        .collect();
    (targets, face_row)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keep_wins_then_the_shortest_group_then_ungrouped() {
        let mut m = forge_mesh::test_meshes::quad_box(10.0);
        let a = m.insert_vertex_group(0, "a".into());
        let b = m.insert_vertex_group(1, "b".into());
        // a: the bottom face's points; b: point 0 only.
        for v in [0, 1, 2, 3] {
            m.set_weight(a, v, Some(1.0));
        }
        m.set_weight(b, 0, Some(1.0));
        let edge = RemeshRow::edge_length;
        let ungrouped = edge(2.0);
        // Both Edge Length: the bottom takes a; the rest Ungrouped.
        let (lengths, rows) = face_rows(&m, &[edge(0.5), edge(0.2)], ungrouped, None);
        assert_eq!(
            lengths,
            vec![
                Target::Length(0.5),
                Target::Length(0.2),
                Target::Length(2.0)
            ]
        );
        assert_eq!(rows[0], 0);
        assert!(rows[1..].iter().all(|&r| r == 2));
        // b Keep: every face with point 0 stays.
        let (_, rows) = face_rows(&m, &[edge(0.5), RemeshRow::default()], ungrouped, None);
        assert_eq!(rows[0], KEEP);
        assert_eq!(rows[2], KEEP);
        assert_eq!(rows[1], 2);
    }

    #[test]
    fn the_selection_wins() {
        let mut m = forge_mesh::test_meshes::quad_box(10.0);
        let a = m.insert_vertex_group(0, "a".into());
        for v in 0..8 {
            m.set_weight(a, v, Some(1.0));
        }
        // Group a is Keep, yet the selected faces take the Selected row.
        let scope = [true, false, false, false, false, true];
        let row = RemeshRow::edge_length(0.3);
        let (lengths, rows) = face_rows(
            &m,
            &[RemeshRow::default()],
            RemeshRow::default(),
            Some((&scope, row)),
        );
        assert_eq!(
            lengths,
            vec![Target::Keep, Target::Keep, Target::Length(0.3)]
        );
        assert_eq!(rows, vec![2, KEEP, KEEP, KEEP, KEEP, 2]);
        // With no length, the selection takes nothing: Ungrouped's 0.4
        // applies where group a does not keep.
        m.set_weight(a, 0, None);
        let ungrouped = RemeshRow::edge_length(0.4);
        let (lengths, rows) = face_rows(
            &m,
            &[RemeshRow::default()],
            ungrouped,
            Some((&scope, RemeshRow::default())),
        );
        assert_eq!(lengths, vec![Target::Keep, Target::Length(0.4)]);
        assert!(rows.iter().all(|&r| r == KEEP), "{rows:?}");
        let plain = forge_mesh::test_meshes::quad_box(10.0);
        let (_, rows) = face_rows(&plain, &[], ungrouped, Some((&scope, RemeshRow::default())));
        assert!(rows.iter().all(|&r| r == 0), "{rows:?}");
    }

    #[test]
    fn a_tolerance_group_takes_its_faces_and_old_rows_load() {
        let mut m = forge_mesh::test_meshes::quad_box(10.0);
        let a = m.insert_vertex_group(0, "a".into());
        for v in [0, 1, 2, 3] {
            m.set_weight(a, v, Some(1.0));
        }
        let tol = RemeshRow {
            setting: Setting::Tolerance,
            tolerance: 0.02,
            ..RemeshRow::default()
        };
        let (targets, rows) = face_rows(&m, &[tol], RemeshRow::default(), None);
        assert_eq!(targets, vec![Target::Tolerance(0.02), Target::Keep]);
        assert_eq!(rows[0], 0);
        // A row saved before 0.0.50.
        let old: RemeshRow = toml::from_str("edge_length = true\nlength = 0.3\n").unwrap();
        assert_eq!(old, RemeshRow::edge_length(0.3));
        let kept: RemeshRow = toml::from_str("length = 0.3\n").unwrap();
        assert_eq!(kept.setting, Setting::Keep);
        let new: RemeshRow = toml::from_str(&toml::to_string(&tol).unwrap()).unwrap();
        assert_eq!(new, tol);
    }
}
