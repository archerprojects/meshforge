//! MeshForge — subdivide | v1.0.0 | Thursday 31 December 2026
//!
//! Subdivision of a triangle surface (M12): each triangle becomes four, with
//! a new point on every edge. Free of UI: a mesh and its values in, one
//! [`Edit`] out (the live faces replaced). Operates on the whole mesh it is
//! given; the shell scopes it to the active object, so a 1→4 split never
//! cracks against faces outside the scope.
//!
//! * **Loop** (Charles Loop, 1987) is approximating: new edge points and the
//!   original points are smoothed by the standard masks (Warren's β), so the
//!   surface relaxes toward a limit. Good for scans.
//! * **Butterfly** (Dyn, Levin, Gregory, 1990) is interpolating: the eight-
//!   point stencil places new edge points and **every original point is kept
//!   exactly** (M12's acceptance). Boundary and irregular edges fall back to
//!   the midpoint.

use std::collections::{HashMap, HashSet};

use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// Which subdivision scheme.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Scheme {
    /// Approximating, smoothing (Loop).
    Loop,
    /// Interpolating, keeps every original point (modified Butterfly).
    Butterfly,
}

/// How to subdivide.
#[derive(Debug, Clone, Copy)]
pub struct Values {
    /// The scheme.
    pub scheme: Scheme,
    /// How many times to subdivide (each pass quarters every triangle).
    pub iterations: u32,
}

/// What [`subdivide`] did.
#[derive(Debug, Default)]
pub struct Subdivided {
    /// The edit, one undo step.
    pub edit: Edit,
    /// Triangles before.
    pub before: usize,
    /// Triangles after.
    pub after: usize,
}

fn key(a: u32, b: u32) -> (u32, u32) {
    if a < b { (a, b) } else { (b, a) }
}

fn f32s(p: DVec3) -> [f32; 3] {
    [p.x as f32, p.y as f32, p.z as f32]
}

/// Subdivides every live face of `mesh` by `values`.
pub fn subdivide(mesh: &RawMesh, values: &Values) -> Subdivided {
    let live: Vec<u32> = (0..mesh.face_count() as u32)
        .filter(|&f| mesh.is_live(f as usize))
        .collect();
    let base = mesh.vertex_count() as u32;
    // Positions of the working mesh: the original points, then every point a
    // pass adds. The first `base` keep their indices (Loop may move them).
    let mut positions: Vec<DVec3> = (0..base)
        .map(|v| DVec3::from(mesh.positions()[v as usize].map(f64::from)))
        .collect();
    let raw = mesh.triangles();
    let mut tris: Vec<[u32; 3]> = raw.as_chunks::<3>().0.to_vec();
    let before = tris.len();

    for _ in 0..values.iterations.max(1) {
        tris = step(&mut positions, &tris, values.scheme);
    }

    let mut edit = Edit {
        removed: live,
        added_points: positions[base as usize..]
            .iter()
            .map(|&p| f32s(p))
            .collect(),
        added_faces: tris.iter().map(|t| t.to_vec()).collect(),
        ..Edit::default()
    };
    // Original points that moved (Loop).
    for (v, &was) in mesh.positions()[..base as usize].iter().enumerate() {
        let now = f32s(positions[v]);
        if was != now {
            edit.moved.push((v as u32, was, now));
        }
    }

    Subdivided {
        edit,
        before,
        after: tris.len(),
    }
}

/// One pass: a new point on each edge, every triangle quartered; for Loop,
/// the existing points are moved by the vertex mask. Appends new points to
/// `positions` and returns the new triangles.
fn step(positions: &mut Vec<DVec3>, tris: &[[u32; 3]], scheme: Scheme) -> Vec<[u32; 3]> {
    // Each edge's opposite vertices (the third corner of every triangle on
    // it): two on an interior edge, one on a boundary edge.
    let mut opp: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    for t in tris {
        for (a, b, c) in [(t[0], t[1], t[2]), (t[1], t[2], t[0]), (t[2], t[0], t[1])] {
            opp.entry(key(a, b)).or_default().push(c);
        }
    }

    // A new point on each edge.
    let mut mid: HashMap<(u32, u32), u32> = HashMap::new();
    for (&(a, b), others) in &opp {
        let (pa, pb) = (positions[a as usize], positions[b as usize]);
        let p = match scheme {
            Scheme::Loop => {
                if others.len() == 2 {
                    (pa + pb) * (3.0 / 8.0)
                        + (positions[others[0] as usize] + positions[others[1] as usize])
                            * (1.0 / 8.0)
                } else {
                    (pa + pb) * 0.5
                }
            }
            Scheme::Butterfly => butterfly_edge(positions, &opp, a, b, others),
        };
        let index = positions.len() as u32;
        positions.push(p);
        mid.insert((a, b), index);
    }

    // Loop moves the existing points. Compute from the current positions,
    // then apply, so no move feeds the next.
    if scheme == Scheme::Loop {
        let moved = loop_points(positions, &opp);
        for (v, p) in moved {
            positions[v as usize] = p;
        }
    }

    // Quarter every triangle.
    let m = |a: u32, b: u32| mid[&key(a, b)];
    let mut out = Vec::with_capacity(tris.len() * 4);
    for t in tris {
        let (i, j, k) = (t[0], t[1], t[2]);
        let (mij, mjk, mki) = (m(i, j), m(j, k), m(k, i));
        out.push([i, mij, mki]);
        out.push([mij, j, mjk]);
        out.push([mki, mjk, k]);
        out.push([mij, mjk, mki]);
    }
    out
}

/// The modified-Butterfly edge point for edge `a`–`b`: the eight-point
/// stencil on a regular interior edge, else the midpoint.
fn butterfly_edge(
    positions: &[DVec3],
    opp: &HashMap<(u32, u32), Vec<u32>>,
    a: u32,
    b: u32,
    others: &[u32],
) -> DVec3 {
    let (pa, pb) = (positions[a as usize], positions[b as usize]);
    // Across edge a–b sit c and d; across each of a–c, c–b, a–d, d–b sits a
    // wing. Any boundary there drops us to the midpoint.
    if others.len() != 2 {
        return (pa + pb) * 0.5;
    }
    let (c, d) = (others[0], others[1]);
    let wing = |u: u32, w: u32, exclude: u32| -> Option<u32> {
        let o = opp.get(&key(u, w))?;
        if o.len() != 2 {
            return None;
        }
        Some(if o[0] == exclude { o[1] } else { o[0] })
    };
    match (wing(a, c, b), wing(c, b, a), wing(a, d, b), wing(d, b, a)) {
        (Some(w1), Some(w2), Some(w3), Some(w4)) => {
            (pa + pb) * 0.5 + (positions[c as usize] + positions[d as usize]) * (1.0 / 8.0)
                - (positions[w1 as usize]
                    + positions[w2 as usize]
                    + positions[w3 as usize]
                    + positions[w4 as usize])
                    * (1.0 / 16.0)
        }
        _ => (pa + pb) * 0.5,
    }
}

/// The Loop-moved position of every current point, from the current points.
fn loop_points(positions: &[DVec3], opp: &HashMap<(u32, u32), Vec<u32>>) -> Vec<(u32, DVec3)> {
    let n = positions.len();
    let mut neighbours: Vec<HashSet<u32>> = vec![HashSet::new(); n];
    // Boundary neighbours: the points across a boundary edge.
    let mut boundary: Vec<Vec<u32>> = vec![Vec::new(); n];
    for (&(a, b), others) in opp {
        neighbours[a as usize].insert(b);
        neighbours[b as usize].insert(a);
        if others.len() == 1 {
            boundary[a as usize].push(b);
            boundary[b as usize].push(a);
        }
    }
    let mut out = Vec::with_capacity(n);
    for v in 0..n {
        let p = positions[v];
        let moved = if !boundary[v].is_empty() {
            if boundary[v].len() == 2 {
                p * (3.0 / 4.0)
                    + (positions[boundary[v][0] as usize] + positions[boundary[v][1] as usize])
                        * (1.0 / 8.0)
            } else {
                p // an odd boundary: leave it
            }
        } else {
            let ring = &neighbours[v];
            let k = ring.len();
            if k == 0 {
                p
            } else {
                let beta = if k == 3 {
                    3.0 / 16.0
                } else {
                    3.0 / (8.0 * k as f64)
                };
                let sum: DVec3 = ring.iter().map(|&w| positions[w as usize]).sum();
                p * (1.0 - k as f64 * beta) + sum * beta
            }
        };
        out.push((v as u32, moved));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn octahedron() -> RawMesh {
        let mut m = RawMesh::new("octa");
        for p in [
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
        ] {
            m.add_vertex(p);
        }
        for f in [
            [0, 2, 4],
            [2, 1, 4],
            [1, 3, 4],
            [3, 0, 4],
            [2, 0, 5],
            [1, 2, 5],
            [3, 1, 5],
            [0, 3, 5],
        ] {
            m.add_face(&f);
        }
        m
    }

    #[test]
    fn one_pass_quarters_every_triangle() {
        // Octahedron: 6 points, 12 edges, 8 faces → 8×4 = 32 faces, 12 new
        // points, the 8 originals removed.
        let m = octahedron();
        let s = subdivide(
            &m,
            &Values {
                scheme: Scheme::Loop,
                iterations: 1,
            },
        );
        assert_eq!(s.before, 8);
        assert_eq!(s.after, 32);
        assert_eq!(s.edit.added_faces.len(), 32);
        assert_eq!(s.edit.added_points.len(), 12);
        assert_eq!(s.edit.removed.len(), 8);
    }

    #[test]
    fn butterfly_keeps_every_original_point() {
        // Interpolating: no original point moves.
        let m = octahedron();
        let s = subdivide(
            &m,
            &Values {
                scheme: Scheme::Butterfly,
                iterations: 1,
            },
        );
        assert!(s.edit.moved.is_empty(), "{} moved", s.edit.moved.len());
        assert_eq!(s.edit.added_faces.len(), 32);
    }

    #[test]
    fn loop_moves_the_originals() {
        // Approximating: the original points relax.
        let m = octahedron();
        let s = subdivide(
            &m,
            &Values {
                scheme: Scheme::Loop,
                iterations: 1,
            },
        );
        assert!(!s.edit.moved.is_empty(), "Loop relaxes the originals");
    }

    #[test]
    fn two_passes_quarter_twice() {
        let m = octahedron();
        let s = subdivide(
            &m,
            &Values {
                scheme: Scheme::Loop,
                iterations: 2,
            },
        );
        assert_eq!(s.after, 32 * 4);
    }
}
