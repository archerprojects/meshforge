//! MeshForge — Split, Fuse's third step | v1.0.0 | Thursday 31 December 2026
//!
//! Makes the surface manifold where it is not (production notes §2 item 21,
//! §4.20), over the whole mesh or only inside given boxes (the selected
//! faults' areas). The method is **Remove** (Overwatch, Monday 2 November
//! 2026): faces are deleted, never moved, and the holes left are Open Edges
//! for Zip and Fill, as Meshmixer deletes a non-manifold area and fills it.
//!
//! * **Over-Shared Edges:** of the faces on one edge, the two wound opposite
//!   ways along it with the largest smaller area stay (the two largest when
//!   no pair is wound opposite ways); every other face on the edge goes.
//! * **Non-Manifold Points:** of the fans of faces meeting at one point, the
//!   one with the largest area stays; the other fans' faces at the point go.
//!
//! Deleting faces can leave a new bowtie beside the old one, so passes
//! repeat, each on the faces still left, until nothing is left to split
//! inside the boxes (at most [`MAX_PASSES`]). Edges are dealt with before
//! points: a pass that deletes faces on edges leaves the points to the next.
//!
//! **Pieces cut loose** (Overwatch, Monday 2 November 2026): deleting faces
//! can part small pieces from the rest. A piece left touching the deleted
//! faces, under `small_percent` % of the area left (Small Components, the
//! same value Inspect and Remove Small Components use), goes too, in the
//! same edit; the biggest piece always stays. Pieces are faces joined
//! through shared edges, as Inspect finds them.
//!
//! Faults are found as the Inspector finds them, so what is split is what
//! the dots showed: points at exactly one place count as one
//! ([`RawMesh::coincident_groups`]); sides are found by sorting, not by a
//! map per edge (§2 item 9); corners round a point are joined into fans by
//! union-find. Areas in `f64`.
//!
//! The result is an [`Edit`] for the undo history: the deleted faces,
//! marked removed.

use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// Most passes over the mesh.
pub const MAX_PASSES: usize = 8;

/// Union-find with path halving.
struct Sets(Vec<u32>);

impl Sets {
    fn find(&mut self, mut i: u32) -> u32 {
        while self.0[i as usize] != i {
            let up = self.0[self.0[i as usize] as usize];
            self.0[i as usize] = up;
            i = up;
        }
        i
    }

    fn join(&mut self, a: u32, b: u32) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a.max(b) as usize] = a.min(b);
        }
    }
}

/// The edit that splits `mesh` where it is not manifold: everywhere with
/// `None`, else only faults whose points lie inside a box of `regions`.
/// Pieces it cuts loose under `small_percent` % of the area go too.
pub fn split(mesh: &RawMesh, small_percent: f64, regions: Option<&[(DVec3, DVec3)]>) -> Edit {
    let (place, places) = mesh.coincident_groups();
    let mut at = vec![0u32; places];
    for (i, &g) in place.iter().enumerate().rev() {
        at[g as usize] = i as u32;
    }
    let pos = |g: u32| {
        let q = mesh.positions()[at[g as usize] as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let mut corner_face = Vec::with_capacity(mesh.corner_count());
    for f in 0..mesh.face_count() {
        corner_face.extend(std::iter::repeat_n(f as u32, mesh.face(f).len()));
    }
    let corner_place = |c: u32| {
        let f = corner_face[c as usize] as usize;
        place[mesh.face(f)[c as usize - mesh.face_offset(f)] as usize]
    };
    let next = |c: u32| {
        let f = corner_face[c as usize] as usize;
        let (o, n) = (mesh.face_offset(f), mesh.face(f).len());
        (o + (c as usize - o + 1) % n) as u32
    };
    let area: Vec<f64> = (0..mesh.face_count())
        .map(|f| {
            let c: Vec<DVec3> = mesh
                .face(f)
                .iter()
                .map(|&v| pos(place[v as usize]))
                .collect();
            (1..c.len() - 1)
                .map(|i| (c[i] - c[0]).cross(c[i + 1] - c[0]))
                .sum::<DVec3>()
                .length()
                * 0.5
        })
        .collect();
    // A point is picked when it lies inside a region's box, allowing for
    // rounding.
    let inside = |q: DVec3| {
        regions.is_none_or(|boxes| {
            boxes.iter().any(|(lo, hi)| {
                let slack = DVec3::splat(1e-6 * (1.0 + (*hi - *lo).length()));
                q.cmpge(*lo - slack).all() && q.cmple(*hi + slack).all()
            })
        })
    };

    let mut gone: Vec<bool> = (0..mesh.face_count()).map(|f| !mesh.is_live(f)).collect();
    let mut removed = Vec::new();
    for _ in 0..MAX_PASSES {
        // Every side of every face left, by its two places (lower first),
        // with the corner it starts at.
        let mut sides: Vec<(u64, u32)> = Vec::new();
        for c in 0..mesh.corner_count() as u32 {
            if gone[corner_face[c as usize] as usize] {
                continue;
            }
            let (a, b) = (corner_place(c), corner_place(next(c)));
            if a != b {
                sides.push(((u64::from(a.min(b)) << 32) | u64::from(a.max(b)), c));
            }
        }
        sides.sort_unstable();

        // Over-shared edges.
        let mut cut = Vec::new();
        for run in sides.chunk_by(|x, y| x.0 == y.0) {
            let ends = [(run[0].0 >> 32) as u32, run[0].0 as u32];
            if run.len() < 3 || !ends.iter().all(|&g| inside(pos(g))) {
                continue;
            }
            let face = |c: u32| corner_face[c as usize];
            let forward = |c: u32| corner_place(c) == ends[0];
            // The opposite-wound pair with the largest smaller area, else
            // the two largest.
            let mut keep: Option<(f64, f64, u32, u32)> = None;
            for (i, &(_, a)) in run.iter().enumerate() {
                for &(_, b) in &run[i + 1..] {
                    if forward(a) == forward(b) || face(a) == face(b) {
                        continue;
                    }
                    let (x, y) = (area[face(a) as usize], area[face(b) as usize]);
                    let score = (x.min(y), x + y, face(a), face(b));
                    if keep.is_none_or(|k| (score.0, score.1) > (k.0, k.1)) {
                        keep = Some(score);
                    }
                }
            }
            let (ka, kb) = match keep {
                Some((_, _, a, b)) => (a, b),
                None => {
                    let mut by_area: Vec<u32> = run.iter().map(|&(_, c)| face(c)).collect();
                    by_area.sort_by(|a, b| area[*b as usize].total_cmp(&area[*a as usize]));
                    by_area.dedup();
                    (by_area[0], by_area.get(1).copied().unwrap_or(by_area[0]))
                }
            };
            cut.extend(
                run.iter()
                    .map(|&(_, c)| face(c))
                    .filter(|&f| f != ka && f != kb),
            );
        }
        if !cut.is_empty() {
            for f in cut {
                if !gone[f as usize] {
                    gone[f as usize] = true;
                    removed.push(f);
                }
            }
            continue;
        }

        // Non-manifold points: corners at one place round a shared edge are
        // one fan.
        let mut corners = Sets((0..mesh.corner_count() as u32).collect());
        for run in sides.chunk_by(|x, y| x.0 == y.0) {
            let c0 = run[0].1;
            for &(_, c) in &run[1..] {
                for (x, y) in [(c0, c), (next(c0), next(c))] {
                    let y = if corner_place(x) == corner_place(y) {
                        y
                    } else if y == c {
                        next(c)
                    } else {
                        c
                    };
                    corners.join(x, y);
                }
            }
        }
        drop(sides);
        let mut fans: Vec<(u32, u32, u32)> = (0..mesh.corner_count() as u32)
            .filter(|&c| !gone[corner_face[c as usize] as usize])
            .map(|c| (corner_place(c), corners.find(c), c))
            .collect();
        fans.sort_unstable();
        let mut cut = Vec::new();
        for at_place in fans.chunk_by(|x, y| x.0 == y.0) {
            let groups: Vec<&[(u32, u32, u32)]> = at_place.chunk_by(|x, y| x.1 == y.1).collect();
            if groups.len() < 2 || !inside(pos(at_place[0].0)) {
                continue;
            }
            let fan_area = |g: &[(u32, u32, u32)]| -> f64 {
                g.iter()
                    .map(|x| area[corner_face[x.2 as usize] as usize])
                    .sum()
            };
            let biggest = (0..groups.len())
                .max_by(|a, b| fan_area(groups[*a]).total_cmp(&fan_area(groups[*b])))
                .unwrap_or(0);
            for (n, g) in groups.iter().enumerate() {
                if n != biggest {
                    cut.extend(g.iter().map(|x| corner_face[x.2 as usize]));
                }
            }
        }
        if cut.is_empty() {
            break;
        }
        for f in cut {
            if !gone[f as usize] {
                gone[f as usize] = true;
                removed.push(f);
            }
        }
    }

    // Pieces cut loose: faces left joined through shared sides.
    if !removed.is_empty() {
        let mut cut_at = vec![false; places];
        for &f in &removed {
            for &v in mesh.face(f as usize) {
                cut_at[place[v as usize] as usize] = true;
            }
        }
        let mut sides: Vec<(u64, u32)> = Vec::new();
        for c in 0..mesh.corner_count() as u32 {
            let f = corner_face[c as usize];
            let (a, b) = (corner_place(c), corner_place(next(c)));
            if !gone[f as usize] && a != b {
                sides.push(((u64::from(a.min(b)) << 32) | u64::from(a.max(b)), f));
            }
        }
        sides.sort_unstable();
        let mut pieces = Sets((0..mesh.face_count() as u32).collect());
        for run in sides.chunk_by(|x, y| x.0 == y.0) {
            for pair in run.windows(2) {
                pieces.join(pair[0].1, pair[1].1);
            }
        }
        drop(sides);
        let left: Vec<u32> = (0..mesh.face_count() as u32)
            .filter(|&f| !gone[f as usize])
            .collect();
        let mut piece_area = vec![0.0f64; mesh.face_count()];
        let mut touches = vec![false; mesh.face_count()];
        let mut root = vec![0u32; mesh.face_count()];
        let mut total = 0.0;
        for &f in &left {
            let r = pieces.find(f);
            root[f as usize] = r;
            piece_area[r as usize] += area[f as usize];
            total += area[f as usize];
            if mesh
                .face(f as usize)
                .iter()
                .any(|&v| cut_at[place[v as usize] as usize])
            {
                touches[r as usize] = true;
            }
        }
        let biggest = left
            .iter()
            .map(|&f| root[f as usize])
            .max_by(|a, b| piece_area[*a as usize].total_cmp(&piece_area[*b as usize]));
        let limit = total * small_percent / 100.0;
        for &f in &left {
            let r = root[f as usize];
            if Some(r) != biggest && touches[r as usize] && piece_area[r as usize] < limit {
                removed.push(f);
            }
        }
    }
    removed.sort_unstable();
    Edit {
        removed,
        ..Edit::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inspect::{Kind, Values, inspect};
    use forge_mesh::history::History;

    /// A closed box of quads, `size` mm, its low corner at `at`.
    fn add_box(m: &mut RawMesh, at: [f32; 3], size: f32) {
        let b = forge_mesh::test_meshes::quad_box(size);
        let (lo, _) = b.bounds().unwrap();
        let first = m.vertex_count() as u32;
        for p in b.positions() {
            m.add_vertex([0, 1, 2].map(|i| p[i] - lo[i] + at[i]));
        }
        for f in 0..b.face_count() {
            let c: Vec<u32> = b.face(f).iter().map(|v| v + first).collect();
            m.add_face(&c);
        }
    }

    fn manifold(m: &RawMesh) -> bool {
        let r = inspect(m, &Values::default());
        r.count(Kind::OverSharedEdges).0 == 0 && r.count(Kind::NonManifoldPoints).0 == 0
    }

    #[test]
    fn a_fin_loses_its_smallest_face() {
        // Three triangles on the edge 0–1: two wound opposite ways, the
        // third small.
        let mut m = RawMesh::new("fin");
        for p in [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [5.0, 10.0, 0.0],
            [5.0, -10.0, 0.0],
            [5.0, 0.0, 1.0],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[1, 0, 3]);
        m.add_face(&[0, 1, 4]);
        let original = m.clone();
        let edit = split(&m, 1.0, None);
        assert_eq!(edit.removed, [2]);
        let mut h = History::default();
        h.apply(&mut m, edit);
        assert!(manifold(&m));
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
    }

    #[test]
    fn boxes_touching_at_a_corner_come_apart() {
        let mut m = RawMesh::new("t");
        add_box(&mut m, [0.0; 3], 10.0);
        add_box(&mut m, [10.0, 10.0, 10.0], 2.0);
        assert!(!manifold(&m));
        let edit = split(&m, 1.0, None);
        assert_eq!(edit.removed.len(), 3, "the small box's faces at the corner");
        assert!(edit.removed.iter().all(|&f| f >= 6));
        History::default().apply(&mut m, edit);
        assert!(manifold(&m));
        // A region away from the corner splits nothing.
        let mut m = RawMesh::new("t");
        add_box(&mut m, [0.0; 3], 10.0);
        add_box(&mut m, [10.0, 10.0, 10.0], 2.0);
        let far = (DVec3::splat(-1.0), DVec3::splat(1.0));
        assert!(split(&m, 1.0, Some(&[far])).is_empty());
        let near = (DVec3::splat(9.0), DVec3::splat(11.0));
        assert_eq!(split(&m, 1.0, Some(&[near])).removed.len(), 3);
        // At 5 %, the rest of the small box is a piece cut loose, and goes.
        assert_eq!(split(&m, 5.0, Some(&[near])).removed.len(), 6);
    }

    #[test]
    fn a_clean_box_is_left_alone() {
        let m = forge_mesh::test_meshes::quad_box(10.0);
        assert!(split(&m, 1.0, None).is_empty());
    }
}
