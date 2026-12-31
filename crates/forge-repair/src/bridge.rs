//! MeshForge — Bridge, a repair tool | v1.0.0 | Thursday 31 December 2026
//!
//! Joins two rings with a strip of faces (production notes §4.7, M07): the two
//! rings the selected edges name are connected by a band, so two open ends
//! become one surface. No point is added and no face removed — the band spans
//! the rings' own points.
//!
//! Two sources of rings. A **boundary** selection names one edge on each of two
//! boundaries; the boundary rings are found as the hole fill finds them: open
//! edges at welded places ([`RawMesh::coincident_groups`]) walked into rings in
//! the way the surface is wound. An **interior** selection names a whole loop of
//! edges on each of two interior rings (edges each shared by two faces); those
//! closed loops are walked from the selection itself. Either source yields two
//! rings.
//!
//! When the two rings have equal counts the band is one quad per rung;
//! otherwise it is a shortest-diagonal triangle strip (handling unequal counts).
//! Either is built with one consistent winding and then turned as a whole to
//! agree with the surface — an interior edge has two incident faces, so the band
//! is turned to disagree with the lowest-indexed one.
//!
//! The result is an [`Edit`] for the undo history.

use std::collections::{HashMap, HashSet};

use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// Bridges the two rings the `edges` name with a strip of faces — two
/// boundaries (one edge each) or two interior edge-loops (a whole loop each).
/// Returns the edit, empty unless the edges resolve to exactly two rings.
pub fn bridge(mesh: &RawMesh, edges: &[[u32; 2]]) -> Edit {
    if edges.is_empty() {
        return Edit::default();
    }
    let (place, places) = mesh.coincident_groups();
    let at = |v: u32| {
        let q = mesh.positions()[v as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let mut rep = vec![0u32; places];
    for v in 0..mesh.vertex_count() as u32 {
        rep[place[v as usize] as usize] = v;
    }
    let key = |a: u32, b: u32| (u64::from(a.min(b)) << 32) | u64::from(a.max(b));

    // Each undirected place-edge and its directed sides (face winding).
    let mut dir: HashMap<u64, Vec<(u32, u32)>> = HashMap::new();
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let c = mesh.face(f);
        for k in 0..c.len() {
            let (a, b) = (place[c[k] as usize], place[c[(k + 1) % c.len()] as usize]);
            if a != b {
                dir.entry(key(a, b)).or_default().push((a, b));
            }
        }
    }
    // Boundary edges: a place-edge on exactly one face. Walk them into rings.
    let mut next: HashMap<u32, u32> = HashMap::new();
    for sides in dir.values() {
        if sides.len() == 1 {
            let (from, to) = sides[0];
            next.insert(from, to);
        }
    }
    let mut seen: HashMap<u32, usize> = HashMap::new();
    let mut rings: Vec<Vec<u32>> = Vec::new();
    for &start in next.keys() {
        if seen.contains_key(&start) {
            continue;
        }
        let mut ring = Vec::new();
        let mut cur = start;
        loop {
            if seen.contains_key(&cur) {
                break;
            }
            seen.insert(cur, rings.len());
            ring.push(cur);
            match next.get(&cur) {
                Some(&nx) => cur = nx,
                None => break,
            }
        }
        if ring.len() >= 3 {
            rings.push(ring);
        }
    }
    // The rings to bridge, as loops of place-ids. A boundary selection names
    // the boundary rings its edges lie on; an interior selection names whole
    // loops of interior edges (each place-edge on two faces), collected here as
    // an adjacency to walk into closed loops.
    let mut chosen: Vec<Vec<u32>> = Vec::new();
    let mut picked: Vec<usize> = Vec::new();
    let mut adj: HashMap<u32, Vec<u32>> = HashMap::new();
    for &[u, v] in edges {
        let (a, b) = (place[u as usize], place[v as usize]);
        if a == b {
            continue;
        }
        match dir.get(&key(a, b)).map(Vec::len) {
            Some(1) => {
                if let Some(&r) = seen.get(&a) {
                    picked.push(r);
                }
            }
            Some(2) => {
                adj.entry(a).or_default().push(b);
                adj.entry(b).or_default().push(a);
            }
            _ => {}
        }
    }
    picked.sort_unstable();
    picked.dedup();
    for r in picked {
        chosen.push(rings[r].clone());
    }
    // Walk the selected interior edges into closed loops: every loop vertex
    // carries exactly two of the selected edges.
    let mut walked: HashSet<u32> = HashSet::new();
    for &start in adj.keys() {
        if walked.contains(&start) {
            continue;
        }
        let mut lp = Vec::new();
        let (mut cur, mut prev) = (start, u32::MAX);
        let closed = loop {
            let nbrs = &adj[&cur];
            if nbrs.len() != 2 {
                break false;
            }
            walked.insert(cur);
            lp.push(cur);
            let nx = if nbrs[0] != prev { nbrs[0] } else { nbrs[1] };
            prev = cur;
            cur = nx;
            if cur == start {
                break true;
            }
            if walked.contains(&cur) {
                break false;
            }
        };
        if closed && lp.len() >= 3 {
            chosen.push(lp);
        }
    }

    if chosen.len() != 2 {
        return Edit::default();
    }
    let r1: Vec<u32> = chosen[0].iter().map(|&p| rep[p as usize]).collect();
    let r2: Vec<u32> = chosen[1].iter().map(|&p| rep[p as usize]).collect();
    if r1.len() < 3 || r2.len() < 3 {
        return Edit::default();
    }

    // The band that spans the rings best: try ring 2 both ways and every
    // start, keep the shortest total of its rung diagonals.
    let mut best: Option<(f64, Vec<Vec<u32>>)> = None;
    let quads = r1.len() == r2.len();
    for flip2 in [false, true] {
        let base: Vec<u32> = if flip2 {
            r2.iter().rev().copied().collect()
        } else {
            r2.clone()
        };
        for j0 in 0..base.len() {
            let rot: Vec<u32> = base[j0..].iter().chain(&base[..j0]).copied().collect();
            // Equal counts: one quad per rung; otherwise a triangle strip.
            let (faces, cost) = if quads {
                quad_strip(&r1, &rot, &at)
            } else {
                strip(&r1, &rot, &at)
            };
            if best.as_ref().is_none_or(|(c, _)| cost < *c) {
                best = Some((cost, faces));
            }
        }
    }
    let mut faces = best.map(|(_, f)| f).unwrap_or_default();

    // Turn the band as a whole to agree with the surface. The surface runs the
    // edge {r1[0], r1[1]} one way on its lowest-indexed live face (an interior
    // edge has two faces, running it opposite ways — the lowest-indexed one
    // fixes the band's side); the band must run that edge the other way.
    let (p0, p1) = (place[r1[0] as usize], place[r1[1] as usize]);
    let mut surf_fwd = None;
    'surf: for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let c = mesh.face(f);
        for k in 0..c.len() {
            let (x, y) = (place[c[k] as usize], place[c[(k + 1) % c.len()] as usize]);
            if x == p0 && y == p1 {
                surf_fwd = Some(true);
                break 'surf;
            }
            if x == p1 && y == p0 {
                surf_fwd = Some(false);
                break 'surf;
            }
        }
    }
    let mut band_fwd = false;
    'band: for f in &faces {
        for k in 0..f.len() {
            let (x, y) = (place[f[k] as usize], place[f[(k + 1) % f.len()] as usize]);
            if x == p0 && y == p1 {
                band_fwd = true;
                break 'band;
            }
            if x == p1 && y == p0 {
                break 'band;
            }
        }
    }
    if surf_fwd == Some(band_fwd) {
        for f in &mut faces {
            f.reverse();
        }
    }

    Edit {
        added_faces: faces,
        ..Edit::default()
    }
}

/// A shortest-diagonal triangle strip from ring `a` to ring `b` (both cyclic),
/// with a single consistent winding, and the total rung length. `a` and `b`
/// need at least three points each.
fn strip(a: &[u32], b: &[u32], at: &impl Fn(u32) -> DVec3) -> (Vec<Vec<u32>>, f64) {
    let (n, m) = (a.len(), b.len());
    let (mut i, mut j) = (0usize, 0usize);
    let mut faces = Vec::with_capacity(n + m);
    let mut cost = 0.0;
    while i < n || j < m {
        let adv_i = if i >= n {
            false
        } else if j >= m {
            true
        } else {
            let da = at(a[(i + 1) % n]).distance(at(b[j % m]));
            let db = at(a[i % n]).distance(at(b[(j + 1) % m]));
            da <= db
        };
        cost += at(a[i % n]).distance(at(b[j % m]));
        if adv_i {
            faces.push(vec![a[i % n], a[(i + 1) % n], b[j % m]]);
            i += 1;
        } else {
            // Ring 2 runs backward in the band, so it and ring 1 form an
            // oriented cylinder (consistent across every shared rung).
            faces.push(vec![a[i % n], b[(j + 1) % m], b[j % m]]);
            j += 1;
        }
    }
    (faces, cost)
}

/// A band of quads from ring `a` to ring `b` when they have equal counts, with
/// the same winding as [`strip`], and the total rung length. Each quad spans a
/// rung to the next: `a[k], a[k+1], b[k+1], b[k]`.
fn quad_strip(a: &[u32], b: &[u32], at: &impl Fn(u32) -> DVec3) -> (Vec<Vec<u32>>, f64) {
    let n = a.len();
    let mut faces = Vec::with_capacity(n);
    let mut cost = 0.0;
    for k in 0..n {
        cost += at(a[k]).distance(at(b[k]));
        faces.push(vec![a[k], a[(k + 1) % n], b[(k + 1) % n], b[k]]);
    }
    (faces, cost)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// A closed mesh (kept-plus-added faces) that is also consistently wound:
    /// every directed edge appears exactly once and its reverse exactly once.
    fn oriented_closed(mesh: &RawMesh, edit: &Edit) -> bool {
        let mut faces: Vec<Vec<u32>> = (0..mesh.face_count())
            .filter(|&f| mesh.is_live(f))
            .map(|f| mesh.face(f).to_vec())
            .collect();
        faces.extend(edit.added_faces.iter().cloned());
        let mut dir: HashMap<(u32, u32), i32> = HashMap::new();
        for f in &faces {
            for k in 0..f.len() {
                *dir.entry((f[k], f[(k + 1) % f.len()])).or_default() += 1;
            }
        }
        dir.iter()
            .all(|(&(x, y), &c)| c == 1 && dir.get(&(y, x)) == Some(&1))
    }

    fn quad(m: &mut RawMesh, vs: [[f32; 3]; 4], winding: [u32; 4]) -> [u32; 4] {
        let base = m.vertex_count() as u32;
        for v in vs {
            m.add_vertex(v);
        }
        let f = winding.map(|i| base + i);
        m.add_face(&f);
        f
    }

    #[test]
    fn two_quads_bridge_into_a_closed_box() {
        let mut m = RawMesh::new("box");
        // Bottom, normal down (wound 0,3,2,1); top, normal up (0,1,2,3).
        quad(
            &mut m,
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            [0, 3, 2, 1],
        );
        quad(
            &mut m,
            [
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [1.0, 1.0, 1.0],
                [0.0, 1.0, 1.0],
            ],
            [0, 1, 2, 3],
        );
        // One edge on each ring.
        let edit = bridge(&m, &[[0, 3], [4, 5]]);
        assert_eq!(edit.added_faces.len(), 4, "a band of four quads");
        assert!(
            edit.added_faces.iter().all(|f| f.len() == 4),
            "equal-count rings bridge as quads"
        );
        assert!(
            oriented_closed(&m, &edit),
            "the box is closed and consistent"
        );
    }

    #[test]
    fn two_interior_loops_bridge_as_quads() {
        // A square tube of four rings (z = 0..=3), four columns. Rings R1 and R2
        // are interior edge-loops: every horizontal edge is shared by two side
        // quads. Selecting both whole loops must bridge them.
        let mut m = RawMesh::new("tube");
        let corners = [[0.0f32, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        for r in 0..4 {
            for c in corners {
                m.add_vertex([c[0], c[1], r as f32]);
            }
        }
        for b in 0..3u32 {
            for c in 0..4u32 {
                let d = (c + 1) % 4;
                m.add_face(&[b * 4 + c, b * 4 + d, (b + 1) * 4 + d, (b + 1) * 4 + c]);
            }
        }
        // The whole loop of edges on R1 and on R2 (all interior).
        let mut edges = Vec::new();
        for r in [1u32, 2] {
            for c in 0..4u32 {
                edges.push([r * 4 + c, r * 4 + (c + 1) % 4]);
            }
        }
        let edit = bridge(&m, &edges);
        assert_eq!(
            edit.added_faces.len(),
            4,
            "equal-count interior rings bridge as four quads"
        );
        assert!(
            edit.added_faces.iter().all(|f| f.len() == 4),
            "equal counts bridge as quads"
        );
        // One consistently wound band: no directed edge appears twice.
        let mut dirs: HashMap<(u32, u32), i32> = HashMap::new();
        for f in &edit.added_faces {
            for k in 0..f.len() {
                *dirs.entry((f[k], f[(k + 1) % f.len()])).or_default() += 1;
            }
        }
        assert!(
            dirs.values().all(|&c| c == 1),
            "the band is consistently wound"
        );
    }

    #[test]
    fn a_quad_and_a_triangle_bridge_closed() {
        let mut m = RawMesh::new("wedge");
        quad(
            &mut m,
            [
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [2.0, 2.0, 0.0],
                [0.0, 2.0, 0.0],
            ],
            [0, 3, 2, 1],
        );
        let base = m.vertex_count() as u32;
        for v in [[0.5f32, 0.5, 1.0], [1.5, 0.5, 1.0], [1.0, 1.5, 1.0]] {
            m.add_vertex(v);
        }
        m.add_face(&[base, base + 1, base + 2]);
        let edit = bridge(&m, &[[0, 3], [base, base + 1]]);
        assert_eq!(edit.added_faces.len(), 7, "four plus three rungs");
        assert!(oriented_closed(&m, &edit));
    }

    #[test]
    fn one_boundary_does_nothing() {
        let mut m = RawMesh::new("lone");
        quad(
            &mut m,
            [
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            [0, 1, 2, 3],
        );
        assert!(bridge(&m, &[[0, 1]]).is_empty());
    }
}
