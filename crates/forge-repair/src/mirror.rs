//! MeshForge — Mirror, a repair tool | v1.0.0 | Thursday 31 December 2026
//!
//! Makes the piece symmetric about a plane (production notes §4.7, M07): the
//! side the normal points to is kept, reflected across the plane, and the two
//! halves meet at the plane with no weld — points on the plane reflect to
//! themselves, so the mirrored faces share them. The kept side comes from
//! [`super::plane_cut`] (no cap); the two edits compose into one, as the cut's
//! own cap does.
//!
//! With a face set, Mirror instead reflects only those faces and adds the
//! mirrored copy (on-plane points shared); nothing is cut and the original
//! stays whole — mirroring a selected patch (§6.2 item 83, §4.7).
//!
//! The result is an [`Edit`] for the undo history.

use std::collections::{HashMap, HashSet};

use forge_geom::DVec3;
use forge_mesh::history::{Edit, History};
use forge_mesh::raw::RawMesh;

/// A point within this distance (mm) of the plane is on it, and reflects to
/// itself.
const ON: f64 = 1e-6;

/// Reflects the chosen live faces of `src` across the plane through `point` with
/// unit normal `n`, returning the new points (ids starting at `base`) and the
/// reflected faces (reversed winding). A point on the plane reflects onto itself
/// and is shared; a face lying wholly in the plane is skipped.
fn reflect_faces(
    src: &RawMesh,
    point: DVec3,
    n: DVec3,
    base: u32,
    include: impl Fn(usize) -> bool,
) -> (Vec<DVec3>, Vec<Vec<u32>>) {
    let at = |m: &RawMesh, v: u32| {
        let q = m.positions()[v as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let reflect = |q: DVec3| q - n * (2.0 * (q - point).dot(n));
    let mut added: Vec<DVec3> = Vec::new();
    let mut map: HashMap<u32, u32> = HashMap::new();
    let mut faces: Vec<Vec<u32>> = Vec::new();
    for f in (0..src.face_count()).filter(|&f| src.is_live(f) && include(f)) {
        let c = src.face(f);
        // A face lying in the plane reflects onto itself: skip, it is kept.
        if c.iter().all(|&v| ((at(src, v) - point).dot(n)).abs() <= ON) {
            continue;
        }
        let mut rf: Vec<u32> = Vec::with_capacity(c.len());
        for &v in c.iter().rev() {
            let id = *map.entry(v).or_insert_with(|| {
                let q = at(src, v);
                if ((q - point).dot(n)).abs() <= ON {
                    v
                } else {
                    let id = base + added.len() as u32;
                    added.push(reflect(q));
                    id
                }
            });
            rf.push(id);
        }
        faces.push(rf);
    }
    (added, faces)
}

/// Mirrors `mesh` about the plane through `point` with `normal`. With no face
/// set, the normal's side is kept and reflected across the plane (symmetrize).
/// With a set, only those faces are reflected and the mirrored copy added;
/// nothing is cut, so the original stays whole. Returns the edit.
pub fn mirror(mesh: &RawMesh, point: DVec3, normal: DVec3, only: Option<&HashSet<u32>>) -> Edit {
    let Some(n) = normal.try_normalize() else {
        return Edit::default();
    };
    match only {
        // Selection: reflect just the selected faces; nothing is cut, so the
        // original stays whole and the mirrored copy is added beside it.
        Some(set) => {
            let base = mesh.vertex_count() as u32;
            let (added, faces) = reflect_faces(mesh, point, n, base, |f| set.contains(&(f as u32)));
            let mut edit = Edit::default();
            edit.added_points
                .extend(added.iter().map(|q| [q.x as f32, q.y as f32, q.z as f32]));
            edit.added_faces.extend(faces);
            edit
        }
        // Whole object: keep the normal's side (no cap) and reflect it.
        None => {
            let cut = super::plane_cut::plane_cut(mesh, point, n, false, None);
            let mut half = mesh.clone();
            History::default().apply(&mut half, cut.clone());
            let base = half.vertex_count() as u32;
            let (added, faces) = reflect_faces(&half, point, n, base, |_| true);
            let mut edit = cut;
            edit.added_points
                .extend(added.iter().map(|q| [q.x as f32, q.y as f32, q.z as f32]));
            edit.added_faces.extend(faces);
            edit
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{HashMap, HashSet};

    fn half_box() -> RawMesh {
        // A box from x 0..1 with the x=0 face left open, so mirroring at x=0
        // closes it into a symmetric 0..1-reflected box.
        let mut m = RawMesh::new("half");
        for q in [
            [0.0f32, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ] {
            m.add_vertex(q);
        }
        // All faces except the x=0 face (0,3,7,4).
        for t in [
            [0u32, 2, 1],
            [0, 3, 2], // z=0
            [4, 5, 6],
            [4, 6, 7], // z=1
            [0, 1, 5],
            [0, 5, 4], // y=0
            [2, 3, 7],
            [2, 7, 6], // y=1
            [1, 2, 6],
            [1, 6, 5], // x=1
        ] {
            m.add_face(&t);
        }
        m
    }

    fn open_edges(mesh: &RawMesh, edit: &Edit) -> usize {
        let gone: HashSet<u32> = edit.removed.iter().copied().collect();
        let mut faces: Vec<Vec<u32>> = (0..mesh.face_count())
            .filter(|&f| mesh.is_live(f) && !gone.contains(&(f as u32)))
            .map(|f| mesh.face(f).to_vec())
            .collect();
        faces.extend(edit.added_faces.iter().cloned());
        let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
        for f in &faces {
            for i in 0..f.len() {
                let (a, b) = (f[i], f[(i + 1) % f.len()]);
                *uses.entry((a.min(b), a.max(b))).or_default() += 1;
            }
        }
        uses.values().filter(|&&u| u != 2).count()
    }

    #[test]
    fn mirror_closes_a_half_box() {
        let m = half_box();
        let edit = mirror(
            &m,
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            None,
        );
        assert!(!edit.added_faces.is_empty());
        // The x>0 half mirrored to x<0 is a closed box (no open edges).
        assert_eq!(open_edges(&m, &edit), 0, "symmetric and closed");
    }

    #[test]
    fn a_degenerate_normal_does_nothing() {
        let m = half_box();
        let edit = mirror(
            &m,
            DVec3::new(0.0, 0.0, 0.0),
            DVec3::new(0.0, 0.0, 0.0),
            None,
        );
        assert!(edit.is_empty());
    }

    #[test]
    fn a_plane_clear_of_the_piece_reflects_the_whole() {
        // The normal's side holds the whole box, so nothing is cut; the box is
        // reflected intact to the far side (its own faces + a mirrored copy).
        let m = half_box();
        let edit = mirror(
            &m,
            DVec3::new(-10.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            None,
        );
        assert!(edit.removed.is_empty());
        assert_eq!(edit.added_faces.len(), m.face_count());
    }

    #[test]
    fn a_selection_mirrors_only_the_patch() {
        // Reflect two selected faces across x=1: nothing is cut, the originals
        // stay and a mirrored copy of just those faces is added.
        let mut m = half_box();
        let only: HashSet<u32> = [0u32, 1].into_iter().collect();
        let edit = mirror(
            &m,
            DVec3::new(1.0, 0.0, 0.0),
            DVec3::new(1.0, 0.0, 0.0),
            Some(&only),
        );
        assert!(edit.removed.is_empty(), "nothing is cut");
        assert_eq!(
            edit.added_faces.len(),
            2,
            "the two selected faces reflected"
        );
        assert!(!edit.added_points.is_empty(), "off-plane points reflected");
        let before = m.live_face_count();
        let mut h = History::default();
        h.apply(&mut m, edit);
        assert_eq!(
            m.live_face_count(),
            before + 2,
            "originals kept, mirrored copy added"
        );
    }
}
