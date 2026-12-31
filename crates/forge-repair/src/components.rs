//! MeshForge — Remove Small Components | v1.0.0 | Thursday 31 December 2026
//!
//! Deletes small pieces (production notes §4.7, §4.20): shells with less
//! than a share of the mesh's total area, as the Inspector's Small
//! Components check finds them, over the whole mesh or only those whose box
//! lies inside given boxes (the selected faults' areas). The biggest piece
//! is never deleted.
//!
//! Pieces are found as the Inspector finds them, so what is deleted is what
//! the dots showed: points at exactly one place count as one
//! ([`RawMesh::coincident_groups`]), and faces sharing an edge belong to one
//! piece, found by sorting the faces' sides, not by a map per edge (§2 item
//! 9). Areas in `f64`.
//!
//! The result is an [`Edit`] for the undo history: the deleted faces,
//! marked removed. Points left unused are dropped when the mesh is packed
//! for saving.

use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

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

/// The edit that deletes `mesh`'s pieces under `percent` % of its total
/// area: all of them with `None`, else only those whose box lies inside a
/// box of `regions`.
pub fn remove_small(mesh: &RawMesh, percent: f64, regions: Option<&[(DVec3, DVec3)]>) -> Edit {
    let (place, _) = mesh.coincident_groups();
    let p = |i: u32| {
        let q = mesh.positions()[i as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let faces: Vec<usize> = (0..mesh.face_count())
        .filter(|&f| mesh.is_live(f))
        .collect();

    // Join faces that share a side, by sorting every side by its places.
    let mut sides: Vec<(u64, u32)> = Vec::new();
    for (n, &f) in faces.iter().enumerate() {
        let c = mesh.face(f);
        for k in 0..c.len() {
            let (a, b) = (place[c[k] as usize], place[c[(k + 1) % c.len()] as usize]);
            if a != b {
                sides.push(((u64::from(a.min(b)) << 32) | u64::from(a.max(b)), n as u32));
            }
        }
    }
    sides.sort_unstable();
    let mut sets = Sets((0..faces.len() as u32).collect());
    for run in sides.chunk_by(|x, y| x.0 == y.0) {
        for pair in run.windows(2) {
            sets.join(pair[0].1, pair[1].1);
        }
    }
    drop(sides);

    // Each piece's area and box.
    let mut area = vec![0.0f64; faces.len()];
    let mut lo = vec![DVec3::splat(f64::INFINITY); faces.len()];
    let mut hi = vec![DVec3::splat(f64::NEG_INFINITY); faces.len()];
    let mut root = vec![0u32; faces.len()];
    let mut total = 0.0;
    for (n, &f) in faces.iter().enumerate() {
        let r = sets.find(n as u32);
        root[n] = r;
        let c: Vec<DVec3> = mesh.face(f).iter().map(|&v| p(v)).collect();
        let a: f64 = (1..c.len() - 1)
            .map(|i| (c[i] - c[0]).cross(c[i + 1] - c[0]))
            .sum::<DVec3>()
            .length()
            * 0.5;
        area[r as usize] += a;
        total += a;
        for q in c {
            lo[r as usize] = lo[r as usize].min(q);
            hi[r as usize] = hi[r as usize].max(q);
        }
    }
    let mut pieces: Vec<u32> = root.clone();
    pieces.sort_unstable();
    pieces.dedup();
    let mut edit = Edit::default();
    if pieces.len() < 2 {
        return edit;
    }
    let biggest = pieces
        .iter()
        .copied()
        .max_by(|a, b| area[*a as usize].total_cmp(&area[*b as usize]))
        .unwrap_or(0);
    let limit = total * percent / 100.0;
    // A piece is picked when its box lies inside a region's box, allowing
    // for rounding.
    let picked = |r: u32| {
        regions.is_none_or(|boxes| {
            let (l, h) = (lo[r as usize], hi[r as usize]);
            let slack = DVec3::splat(1e-6 * (1.0 + (h - l).length()));
            boxes
                .iter()
                .any(|(bl, bh)| l.cmpge(*bl - slack).all() && h.cmple(*bh + slack).all())
        })
    };
    let goes: Vec<bool> = (0..faces.len() as u32)
        .map(|r| r != biggest && area[r as usize] < limit && picked(r))
        .collect();
    edit.removed = faces
        .iter()
        .zip(&root)
        .filter(|(_, r)| goes[**r as usize])
        .map(|(f, _)| *f as u32)
        .collect();
    edit
}

#[cfg(test)]
mod tests {
    use super::*;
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

    #[test]
    fn small_pieces_go_and_the_big_one_stays() {
        let mut m = RawMesh::new("t");
        add_box(&mut m, [0.0; 3], 10.0);
        add_box(&mut m, [20.0, 0.0, 0.0], 0.5);
        add_box(&mut m, [0.0, 20.0, 0.0], 0.5);
        let original = m.clone();
        let mut h = History::default();
        let edit = remove_small(&m, 1.0, None);
        assert_eq!(edit.removed.len(), 12);
        h.apply(&mut m, edit);
        assert_eq!(m.live_face_count(), 6);
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
        // Only the piece inside the region.
        let near = (DVec3::new(19.0, -1.0, -1.0), DVec3::new(21.0, 1.0, 1.0));
        assert_eq!(remove_small(&m, 1.0, Some(&[near])).removed.len(), 6);
    }

    #[test]
    fn the_biggest_piece_is_never_removed() {
        let mut m = RawMesh::new("t");
        add_box(&mut m, [0.0; 3], 1.0);
        add_box(&mut m, [5.0, 0.0, 0.0], 1.1);
        let edit = remove_small(&m, 90.0, None);
        assert_eq!(edit.removed.len(), 6, "only the smaller box");
        let mut one = RawMesh::new("one");
        add_box(&mut one, [0.0; 3], 1.0);
        assert!(remove_small(&one, 100.0, None).is_empty());
    }
}
