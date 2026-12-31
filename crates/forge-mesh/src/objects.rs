//! MeshForge — objects | v1.0.0 | Thursday 31 December 2026
//!
//! Objects as a **face-partition** of the single merged mesh (§2 item 26):
//! the partition itself lives in `RawMesh` (an object id per face, a name per
//! object, one active), so every edit and its undo carry it. Combine,
//! Separate Shells, Separate Selection, Rename and making an object active
//! each return an [`Edit`] of [`ObjectChange`]s, applied through `History`
//! as one undo step. Per-object visibility and lock come with the
//! Objects-box transfer.
//!
//! Connected components ("shells") are found with a union-find over live faces
//! that share an edge, so this crate needs nothing from `forge-repair`.

use std::collections::HashMap;

use crate::history::{Edit, ObjectChange};
use crate::raw::{RawMesh, edge_key};

/// An edit of `changes` alone, or `None` when there are none.
fn edit(changes: Vec<ObjectChange>) -> Option<Edit> {
    (!changes.is_empty()).then(|| Edit {
        object_changes: changes,
        ..Edit::default()
    })
}

/// The live faces of object `id`.
pub fn faces_of(mesh: &RawMesh, id: u32) -> Vec<u32> {
    (0..mesh.face_count() as u32)
        .filter(|&f| mesh.is_live(f as usize) && mesh.object_of(f as usize) == id)
        .collect()
}

/// The number of live faces in each object.
pub fn face_counts(mesh: &RawMesh) -> Vec<usize> {
    let mut counts = vec![0; mesh.object_count()];
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        if let Some(c) = counts.get_mut(mesh.object_of(f) as usize) {
            *c += 1;
        }
    }
    counts
}

/// Append the welded Draw Quads output as a new object. Only its own
/// corners share indices, even when they lie exactly on the reference.
pub fn append_retopo(mesh: &RawMesh, drawn: &RawMesh) -> Result<Edit, &'static str> {
    use crate::selection::{self, Kind};
    let active = mesh.active_object();
    if mesh.object_locked(active) || !mesh.object_visible(active) {
        return Err("Unlock and show the reference first");
    }
    if drawn.face_count() == 0 {
        return Err("Draw a complete quad first");
    }
    let at = mesh.object_count() as u32;
    let mut name = "Retopo".to_string();
    let mut suffix = 2;
    while (0..at).any(|i| mesh.object_label(i) == name) {
        name = format!("Retopo {suffix}");
        suffix += 1;
    }
    let mut edit = selection::none(mesh, Kind::Faces).into_edit();
    let base = mesh.vertex_count() as u32;
    let mut moves = Vec::with_capacity(drawn.face_count());
    for f in 0..drawn.face_count() {
        let ring = drawn.face(f);
        if !drawn.is_live(f)
            || ring.len() != 4
            || ring.iter().enumerate().any(|(i, v)| ring[..i].contains(v))
        {
            return Err("Each quad needs four distinct corners");
        }
        edit.added_faces
            .push(ring.iter().map(|v| base + v).collect());
        moves.push(((mesh.face_count() + f) as u32, active, at));
    }
    edit.added_points = drawn.positions().to_vec();
    edit.object_changes = vec![
        ObjectChange::Add { at, name },
        ObjectChange::Assign(moves),
        ObjectChange::Active {
            before: active,
            after: at,
        },
    ];
    Ok(edit)
}

/// Copy the active object's live faces in place. Each source vertex maps
/// to one new vertex, even along a boundary shared with another object.
pub fn duplicate(mesh: &RawMesh) -> Result<Edit, &'static str> {
    use crate::selection::{self, Kind};
    let active = mesh.active_object();
    if mesh.object_locked(active) || !mesh.object_visible(active) {
        return Err("Unlock And Show The Active Object First");
    }
    let faces = faces_of(mesh, active);
    if faces.is_empty() {
        return Err("No Faces To Duplicate");
    }
    let at = mesh.object_count() as u32;
    let base = format!("{} Copy", mesh.object_label(active));
    let mut name = base.clone();
    let mut suffix = 2;
    while (0..at).any(|id| mesh.object_label(id) == name) {
        name = format!("{base} {suffix}");
        suffix += 1;
    }
    let mut edit = selection::none(mesh, Kind::Faces).into_edit();
    let mut copies = HashMap::new();
    let mut edges = std::collections::BTreeSet::new();
    let mut moves = Vec::with_capacity(faces.len());
    for f in faces {
        let source = mesh.face(f as usize);
        let mut ring = Vec::with_capacity(source.len());
        for &v in source {
            let id = *copies.entry(v).or_insert_with(|| {
                let id = (mesh.vertex_count() + edit.added_points.len()) as u32;
                edit.added_points.push(mesh.positions()[v as usize]);
                edit.toggled_points.push(id);
                let density = mesh.density(v);
                if density != 0.5 {
                    edit.painted.push((id, 0.5, density));
                }
                for (g, group) in mesh.vertex_groups().iter().enumerate() {
                    if let Some(w) = group.weight(v as usize) {
                        edit.reweighted.push((g as u32, id, None, Some(w)));
                    }
                }
                id
            });
            ring.push(id);
        }
        for ([a, b], edge) in selection::face_edges(source).zip(selection::face_edges(&ring)) {
            if edges.insert(edge) && mesh.is_feature(a, b) {
                edit.toggled_features.push(edge);
            }
        }
        let face = (mesh.face_count() + edit.added_faces.len()) as u32;
        moves.push((face, active, at));
        edit.toggled.push(face);
        edit.added_faces.push(ring);
    }
    edit.toggled_edges.extend(edges);
    edit.object_changes = vec![
        ObjectChange::Add { at, name },
        ObjectChange::Assign(moves),
        ObjectChange::Active {
            before: active,
            after: at,
        },
    ];
    Ok(edit)
}

/// Separate Shells: the active object's faces split by connected component
/// (faces sharing an edge); each component past the first becomes a new
/// object at the end of the list, named after the active one with a
/// number. `None` when it is one piece.
pub fn separate_shells(mesh: &RawMesh) -> Option<Edit> {
    let active = mesh.active_object();
    let faces = faces_of(mesh, active);
    if faces.len() < 2 {
        return None;
    }
    let comp = components(mesh, &faces);
    let mut roots: Vec<u32> = comp.values().copied().collect();
    roots.sort_unstable();
    roots.dedup();
    if roots.len() < 2 {
        return None;
    }
    let base = mesh.object_label(active);
    let first_new = mesh.object_count() as u32;
    let mut changes = Vec::new();
    let mut root_obj: HashMap<u32, u32> = HashMap::new();
    for (k, &r) in roots.iter().enumerate() {
        if k == 0 {
            root_obj.insert(r, active);
        } else {
            let at = first_new + k as u32 - 1;
            changes.push(ObjectChange::Add {
                at,
                name: format!("{base} {}", k + 1),
            });
            root_obj.insert(r, at);
        }
    }
    let mut moves: Vec<(u32, u32, u32)> = faces
        .iter()
        .map(|&f| (f, active, root_obj[&comp[&f]]))
        .filter(|&(_, a, b)| a != b)
        .collect();
    moves.sort_unstable();
    changes.push(ObjectChange::Assign(moves));
    edit(changes)
}

/// Separate Selection: the selected live faces of the active object become
/// a new object at the end of the list. `None` when none or all of it is
/// selected.
pub fn separate_selection(mesh: &RawMesh) -> Option<Edit> {
    let active = mesh.active_object();
    let all = faces_of(mesh, active);
    let picked: Vec<u32> = all
        .iter()
        .copied()
        .filter(|&f| mesh.is_selected(f as usize))
        .collect();
    if picked.is_empty() || picked.len() == all.len() {
        return None;
    }
    let at = mesh.object_count() as u32;
    edit(vec![
        ObjectChange::Add {
            at,
            name: format!("{} Part", mesh.object_label(active)),
        },
        ObjectChange::Assign(picked.into_iter().map(|f| (f, active, at)).collect()),
    ])
}

/// Combine, as Blender's Join: objects `ids` go into the active object,
/// which keeps its name; they are removed and the rest renumbered. `None`
/// when no other object is named.
pub fn combine(mesh: &RawMesh, ids: &[u32]) -> Option<Edit> {
    let active = mesh.active_object();
    let mut gone: Vec<u32> = ids
        .iter()
        .copied()
        .filter(|&i| (i as usize) < mesh.object_count() && i != active)
        .collect();
    gone.sort_unstable();
    gone.dedup();
    if gone.is_empty() {
        return None;
    }
    // Every face of a gone object, removed ones too, so none is left behind.
    let moves: Vec<(u32, u32, u32)> = (0..mesh.face_count() as u32)
        .filter_map(|f| {
            let o = mesh.object_of(f as usize);
            gone.binary_search(&o).is_ok().then_some((f, o, active))
        })
        .collect();
    let mut changes = vec![ObjectChange::Assign(moves)];
    // Highest first, so each index is as it stands when removed.
    for &g in gone.iter().rev() {
        changes.push(ObjectChange::Remove {
            at: g,
            name: mesh.object_name(g).to_owned(),
        });
    }
    edit(changes)
}

/// Makes object `o` active. `None` when it already is, or there is none.
pub fn make_active(mesh: &RawMesh, o: u32) -> Option<Edit> {
    let before = mesh.active_object();
    ((o as usize) < mesh.object_count()
        && o != before
        && mesh.object_visible(o)
        && !mesh.object_locked(o))
    .then(|| edit(vec![ObjectChange::Active { before, after: o }]))
    .flatten()
}

/// Renames object `o`. `None` when the name is unchanged or empty.
pub fn rename(mesh: &RawMesh, o: u32, name: &str) -> Option<Edit> {
    let name = name.trim();
    let before = mesh.object_name(o).to_owned();
    ((o as usize) < mesh.object_count() && !name.is_empty() && name != mesh.object_label(o))
        .then(|| {
            edit(vec![ObjectChange::Rename {
                at: o,
                before,
                after: name.to_owned(),
            }])
        })
        .flatten()
}

/// Shows or hides object `o`. `None` when it is already that.
pub fn set_visible(mesh: &RawMesh, o: u32, visible: bool) -> Option<Edit> {
    ((o as usize) < mesh.object_count() && mesh.object_visible(o) != visible)
        .then(|| {
            edit(vec![ObjectChange::Visible {
                at: o,
                after: visible,
            }])
        })
        .flatten()
}

/// Locks or unlocks object `o`. `None` when it is already that.
pub fn set_locked(mesh: &RawMesh, o: u32, locked: bool) -> Option<Edit> {
    ((o as usize) < mesh.object_count() && mesh.object_locked(o) != locked)
        .then(|| {
            edit(vec![ObjectChange::Locked {
                at: o,
                after: locked,
            }])
        })
        .flatten()
}

/// Face → the component's root face, over the live faces `faces` joined where
/// they share an edge.
fn components(mesh: &RawMesh, faces: &[u32]) -> HashMap<u32, u32> {
    let mut uf: Vec<usize> = (0..faces.len()).collect();
    let mut edge_face: HashMap<[u32; 2], usize> = HashMap::new();
    for (i, &f) in faces.iter().enumerate() {
        let c = mesh.face(f as usize);
        for k in 0..c.len() {
            let e = edge_key(c[k], c[(k + 1) % c.len()]);
            match edge_face.get(&e) {
                Some(&j) => union(&mut uf, i, j),
                None => {
                    edge_face.insert(e, i);
                }
            }
        }
    }
    faces
        .iter()
        .enumerate()
        .map(|(i, &f)| (f, faces[find(&mut uf, i)]))
        .collect()
}

fn find(uf: &mut [usize], mut x: usize) -> usize {
    while uf[x] != x {
        uf[x] = uf[uf[x]];
        x = uf[x];
    }
    x
}

fn union(uf: &mut [usize], a: usize, b: usize) {
    let (ra, rb) = (find(uf, a), find(uf, b));
    if ra != rb {
        uf[ra.max(rb)] = ra.min(rb);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::history::History;

    /// Two triangles that share no vertex: two shells in one object.
    fn two_shells() -> RawMesh {
        let mut m = RawMesh::new("two");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [5.0, 5.0, 0.0],
            [6.0, 5.0, 0.0],
            [5.0, 6.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[3, 4, 5]);
        m
    }

    #[test]
    fn draw_quads_preserves_reference_and_welds_only_within_new_object() {
        let mut mesh = crate::test_meshes::quad_box(2.);
        mesh.insert_object(1, "Retopo".into());
        mesh.set_object_of(5, 1);
        mesh.set_object_locked(1, true);
        mesh.set_object_visible(1, false);
        mesh.set_active_object(0);
        mesh.set_selected(0, true);
        let mut drawn = RawMesh::new("Retopo");
        for &p in mesh.positions() {
            drawn.add_vertex(p);
        }
        drawn.add_face(&[0, 1, 5, 4]);
        drawn.add_face(&[1, 2, 6, 5]);
        let before = mesh.clone();
        let mut history = History::default();
        let edit = append_retopo(&mesh, &drawn).unwrap();
        history.apply(&mut mesh, edit);
        assert_eq!(mesh.active_object(), 2);
        assert_eq!(mesh.object_label(2), "Retopo 2");
        assert_eq!(face_counts(&mesh), [5, 1, 2]);
        assert!(mesh.object_locked(1) && !mesh.object_visible(1));
        assert_eq!(mesh.face(6), [8, 9, 13, 12]);
        assert_eq!(mesh.face(7), [9, 10, 14, 13]);
        let after = mesh.clone();
        assert!(history.undo(&mut mesh));
        assert_eq!(mesh, before);
        assert!(history.redo(&mut mesh));
        assert_eq!(mesh, after);
    }

    #[test]
    fn draw_quads_rejects_unavailable_sources_and_collapsed_corners() {
        let mut mesh = crate::test_meshes::quad_box(2.);
        let mut drawn = crate::test_meshes::quad_box(1.);
        mesh.set_object_locked(0, true);
        assert!(append_retopo(&mesh, &drawn).is_err());
        mesh.set_object_locked(0, false);
        mesh.set_object_visible(0, false);
        assert!(append_retopo(&mesh, &drawn).is_err());
        mesh.set_object_visible(0, true);
        drawn.add_face(&[0, 1, 2, 0]);
        assert!(append_retopo(&mesh, &drawn).is_err());
        assert!(append_retopo(&mesh, &RawMesh::new("empty")).is_err());
    }

    #[test]
    fn duplicate_independent_copy_with_marks_and_history() {
        let mut m = crate::test_meshes::quad_box(2.);
        m.insert_object(1, "other".into());
        m.set_object_of(1, 1);
        m.set_removed(2, true);
        m.insert_vertex_group(0, "group".into());
        m.set_weight(0, 0, Some(0.7));
        m.set_selected(0, true);
        History::default().apply(
            &mut m,
            Edit {
                painted: vec![(0, 0.5, 0.8)],
                toggled_features: vec![[0, 1]],
                ..Edit::default()
            },
        );
        let before = m.clone();
        let mut h = History::default();
        let e = duplicate(&m).unwrap();
        h.apply(&mut m, e);
        assert_eq!(m.active_object(), 2);
        assert_eq!(face_counts(&m), [4, 1, 4]);
        assert_eq!(m.vertex_count(), 16);
        assert_eq!(m.selected_count(), 4);
        assert!(!m.is_selected(0));
        let copy = |v| m.face(6)[m.face(0).iter().position(|&x| x == v).unwrap()];
        assert!(m.is_feature(copy(0), copy(1)));
        assert_eq!(m.density(copy(0)), 0.8);
        assert_eq!(m.vertex_groups()[0].weight(copy(0) as usize), Some(0.7));
        assert!(m.face(6).iter().all(|&v| v >= 8));
        let after = m.clone();
        assert!(h.undo(&mut m));
        assert_eq!(m, before);
        assert!(h.redo(&mut m));
        assert_eq!(m, after);
        m.set_active_object(0);
        let e = duplicate(&m).unwrap();
        h.apply(&mut m, e);
        assert!(m.object_label(3).ends_with("Copy 2"));
    }

    #[test]
    fn duplicate_refuses_locked_hidden_and_empty() {
        let mut m = two_shells();
        m.set_object_locked(0, true);
        assert!(duplicate(&m).is_err());
        m.set_object_locked(0, false);
        m.set_object_visible(0, false);
        assert!(duplicate(&m).is_err());
        assert!(duplicate(&RawMesh::new("empty")).is_err());
    }

    #[test]
    fn separate_shells_makes_one_object_per_component_and_undoes() {
        let original = two_shells();
        let mut m = original.clone();
        let mut h = History::default();
        assert_eq!(m.object_count(), 1);
        let e = separate_shells(&m).expect("two shells");
        assert!(e.keeps_shape() && e.changes_objects());
        h.apply(&mut m, e);
        assert_eq!(m.object_count(), 2, "two shells, two objects");
        assert_ne!(m.object_of(0), m.object_of(1), "the two faces part");
        assert_eq!(m.object_label(1), "two 2");
        assert!(separate_shells(&m).is_none(), "nothing left to split");
        assert!(h.undo(&mut m));
        assert_eq!(m, original, "Ctrl+Z puts the partition back");
        assert!(h.redo(&mut m) && m.object_count() == 2);
    }

    #[test]
    fn separate_selection_splits_off_the_selection() {
        let mut m = two_shells();
        m.set_selected(0, true);
        let mut h = History::default();
        {
            let e = separate_selection(&m).expect("one of two");
            h.apply(&mut m, e);
        }
        assert_eq!(m.object_count(), 2);
        assert_ne!(m.object_of(0), m.object_of(1));
        // New faces join the active object.
        m.add_face(&[0, 1, 2]);
        assert_eq!(m.object_of(2), m.active_object());
        // The whole object selected: nothing to split off.
        let mut m2 = two_shells();
        m2.set_selected(0, true);
        m2.set_selected(1, true);
        assert!(separate_selection(&m2).is_none());
    }

    #[test]
    fn hide_lock_toggle_undo_and_block_active() {
        let mut m = two_shells();
        let mut h = History::default();
        {
            let e = separate_shells(&m).unwrap();
            h.apply(&mut m, e);
        }
        let other = if m.active_object() == 0 { 1 } else { 0 };
        assert!(m.object_visible(other));
        {
            let e = set_visible(&m, other, false).expect("toggles");
            assert!(e.changes_objects() && e.keeps_shape());
            h.apply(&mut m, e);
        }
        assert!(!m.object_visible(other));
        assert!(set_visible(&m, other, false).is_none(), "already hidden");
        assert!(make_active(&m, other).is_none(), "hidden can't be active");
        {
            let e = set_visible(&m, other, true).unwrap();
            h.apply(&mut m, e);
        }
        {
            let e = set_locked(&m, other, true).unwrap();
            h.apply(&mut m, e);
        }
        assert!(m.object_locked(other));
        assert!(make_active(&m, other).is_none(), "locked can't be active");
        assert!(h.undo(&mut m));
        assert!(!m.object_locked(other));
        assert!(make_active(&m, other).is_some());
    }

    #[test]
    fn combine_merges_into_the_active_object_and_undoes() {
        let mut m = two_shells();
        let mut h = History::default();
        {
            let e = separate_shells(&m).unwrap();
            h.apply(&mut m, e);
        }
        {
            let e = make_active(&m, 1).unwrap();
            h.apply(&mut m, e);
        }
        {
            let e = rename(&m, 1, "Right").unwrap();
            h.apply(&mut m, e);
        }
        let split = m.clone();
        {
            let e = combine(&m, &[0]).unwrap();
            h.apply(&mut m, e);
        }
        assert_eq!(m.object_count(), 1, "back to one object");
        assert_eq!(m.object_of(0), m.object_of(1));
        assert_eq!(m.active_object(), 0);
        assert_eq!(m.object_label(0), "Right", "the active one's name kept");
        assert!(h.undo(&mut m));
        assert_eq!(m, split);
        assert!(combine(&m, &[1]).is_none(), "the active alone: nothing");
    }

    #[test]
    fn compacted_keeps_the_objects() {
        let mut m = two_shells();
        let mut h = History::default();
        {
            let e = separate_shells(&m).unwrap();
            h.apply(&mut m, e);
        }
        m.set_removed(0, true);
        let c = m.compacted();
        assert_eq!(c.object_count(), 2);
        assert_eq!(c.object_of(0), 1);
    }
}
