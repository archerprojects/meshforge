//! MeshForge — Make Planar Faces | v1.0.0 | Thursday 31 December 2026
//!
//! Fixes Non-Flat Faces (production notes §2 item 21, §4.19, §4.20): faces
//! of four or more corners bent more than the Non-Flat Tolerance, found as
//! the Inspector finds them, over the whole mesh or only those whose
//! corners lie inside given boxes (the selected faults' areas). Two ways,
//! chosen in Operation Inputs (Overwatch, Tuesday 3 November 2026):
//!
//! * **Split** (the default): each bent face is cut into triangles along
//!   the diagonals that bend least against each other and the faces round
//!   it (Fill's triangulation, `crate::fill`). No point moves; the surface
//!   keeps its shape; the face becomes triangles. A diagonal the mesh
//!   already has as an edge is never used.
//! * **Flatten:** each corner of a bent face moves toward the face's
//!   best-fit plane (through its middle, square to its area vector), a
//!   point shared by several bent faces to the mean of their pulls,
//!   repeated (at most [`MAX_PASSES`]) until the faces are flat. No point
//!   ends further than the **Planar Distance** from where it was before the
//!   step; a face that cannot flatten within it is left and counted. Quads
//!   stay quads.
//!
//! Points at exactly one place count as one, as the Inspector takes them
//! ([`RawMesh::coincident_groups`]), and move together; edges are found by
//! sorting, not by a map per element (§2 item 9); geometry in `f64`.
//!
//! The result is one [`Edit`] for the undo history.

use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// The Planar Distance offered first, in mm (Overwatch, Tuesday 3 November
/// 2026).
pub const DEFAULT_DISTANCE: f64 = 0.01;
/// Most passes of Flatten.
pub const MAX_PASSES: usize = 100;

/// How bent faces are made flat.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mode {
    /// Cut into triangles; no point moves.
    #[default]
    Split,
    /// Corners moved onto the face's plane, within the Planar Distance.
    Flatten,
}

/// What [`make_planar`] did.
#[derive(Debug, Default)]
pub struct Planar {
    /// The edit.
    pub edit: Edit,
    /// Faces split into triangles.
    pub split: usize,
    /// Places moved by Flatten.
    pub moved: usize,
    /// Bent faces left inside the regions.
    pub left: usize,
}

/// Whether `q` lies inside a box of `regions` (all of space with `None`).
fn inside(q: DVec3, regions: Option<&[(DVec3, DVec3)]>) -> bool {
    regions.is_none_or(|boxes| {
        boxes.iter().any(|(lo, hi)| {
            let slack = DVec3::splat(1e-6 * (1.0 + (*hi - *lo).length()));
            q.cmpge(*lo - slack).all() && q.cmple(*hi + slack).all()
        })
    })
}

/// A face's area vector (normal times twice its area), by a fan from its
/// first corner.
fn area(p: &[DVec3]) -> DVec3 {
    (1..p.len() - 1)
        .map(|i| (p[i] - p[0]).cross(p[i + 1] - p[0]))
        .sum()
}

/// Whether the face with corners `p` is bent more than `cos_limit` allows,
/// as the Inspector tests it: a fan triangle turned from the face's normal.
fn bent(p: &[DVec3], cos_limit: f64) -> bool {
    if p.len() < 4 {
        return false;
    }
    let Some(n) = area(p).try_normalize() else {
        return false;
    };
    (1..p.len() - 1).any(|i| {
        let t = (p[i] - p[0]).cross(p[i + 1] - p[0]);
        t.length() > 0.0 && t.normalize().dot(n) < cos_limit
    })
}

/// Makes `mesh`'s faces bent more than `tolerance` degrees flat by `mode`,
/// Flatten moving no point further than `distance` mm: everywhere with
/// `None`, else only faces whose corners lie inside a box of `regions`.
pub fn make_planar(
    mesh: &RawMesh,
    mode: Mode,
    distance: f64,
    tolerance: f64,
    regions: Option<&[(DVec3, DVec3)]>,
) -> Planar {
    let cos_limit = tolerance.to_radians().cos();
    let (place, places) = mesh.coincident_groups();
    let mut at = vec![0u32; places];
    for (i, &g) in place.iter().enumerate().rev() {
        at[g as usize] = i as u32;
    }
    let pos = |positions: &[[f32; 3]], g: u32| {
        DVec3::from_array(positions[at[g as usize] as usize].map(f64::from))
    };
    let corners =
        |f: usize| -> Vec<u32> { mesh.face(f).iter().map(|&v| place[v as usize]).collect() };
    let live: Vec<usize> = (0..mesh.face_count())
        .filter(|&f| mesh.is_live(f))
        .collect();
    let wanted = |positions: &[[f32; 3]], f: usize| {
        let c = corners(f);
        let p: Vec<DVec3> = c.iter().map(|&g| pos(positions, g)).collect();
        bent(&p, cos_limit) && p.iter().all(|&q| inside(q, regions))
    };
    let faces: Vec<usize> = live
        .iter()
        .copied()
        .filter(|&f| wanted(mesh.positions(), f))
        .collect();
    let mut out = Planar::default();
    match mode {
        Mode::Split => {
            // Every side of every live face, for the faces beyond and the
            // edges the mesh already has.
            let key = |a: u32, b: u32| (u64::from(a.min(b)) << 32) | u64::from(a.max(b));
            let mut sides: Vec<(u64, u32)> = Vec::new();
            for &f in &live {
                let c = corners(f);
                for k in 0..c.len() {
                    sides.push((key(c[k], c[(k + 1) % c.len()]), f as u32));
                }
            }
            sides.sort_unstable();
            let on = |a: u32, b: u32| {
                let k = key(a, b);
                let first = sides.partition_point(|s| s.0 < k);
                sides[first..]
                    .iter()
                    .take_while(move |s| s.0 == k)
                    .map(|s| s.1)
            };
            for f in faces {
                let c = corners(f);
                let n = c.len();
                let p: Vec<DVec3> = c.iter().map(|&g| pos(mesh.positions(), g)).collect();
                let own = area(&p);
                let outside: Vec<DVec3> = (0..n)
                    .map(|i| {
                        on(c[i], c[(i + 1) % n])
                            .find(|&g| g as usize != f)
                            .map_or(own, |g| {
                                let q: Vec<DVec3> = corners(g as usize)
                                    .iter()
                                    .map(|&x| pos(mesh.positions(), x))
                                    .collect();
                                area(&q)
                            })
                    })
                    .collect();
                let exists = |i: usize, k: usize| on(c[i], c[k]).next().is_some();
                match crate::fill::triangulate(&p, &outside, exists) {
                    Some(tris) => {
                        let v = mesh.face(f);
                        out.edit.removed.push(f as u32);
                        out.edit
                            .added_faces
                            .extend(tris.into_iter().map(|t| t.iter().map(|&i| v[i]).collect()));
                        out.split += 1;
                    }
                    None => out.left += 1,
                }
            }
        }
        Mode::Flatten => {
            let original: Vec<DVec3> = (0..places as u32)
                .map(|g| pos(mesh.positions(), g))
                .collect();
            let mut now = original.clone();
            let mut moved = vec![false; places];
            for _ in 0..MAX_PASSES {
                let still: Vec<usize> = faces
                    .iter()
                    .copied()
                    .filter(|&f| {
                        let p: Vec<DVec3> = corners(f).iter().map(|&g| now[g as usize]).collect();
                        bent(&p, cos_limit)
                    })
                    .collect();
                if still.is_empty() {
                    break;
                }
                // Each corner's pull onto its face's plane, summed per place.
                let mut pull = vec![(DVec3::ZERO, 0u32); places];
                for &f in &still {
                    let c = corners(f);
                    let p: Vec<DVec3> = c.iter().map(|&g| now[g as usize]).collect();
                    let Some(n) = area(&p).try_normalize() else {
                        continue;
                    };
                    let middle = p.iter().sum::<DVec3>() / p.len() as f64;
                    for (&g, &q) in c.iter().zip(&p) {
                        let e = &mut pull[g as usize];
                        e.0 -= n * (q - middle).dot(n);
                        e.1 += 1;
                    }
                }
                let mut any = false;
                for (g, (sum, count)) in pull.into_iter().enumerate() {
                    if count == 0 {
                        continue;
                    }
                    let to = now[g] + sum / f64::from(count);
                    // Held within the distance of where it began.
                    let off = to - original[g];
                    let to = if off.length() > distance {
                        original[g] + off.normalize_or_zero() * distance
                    } else {
                        to
                    };
                    if (to - now[g]).length() > 1e-12 {
                        now[g] = to;
                        moved[g] = true;
                        any = true;
                    }
                }
                if !any {
                    break;
                }
            }
            for (i, &g) in place.iter().enumerate() {
                if moved[g as usize] {
                    let q = now[g as usize];
                    let after = [q.x as f32, q.y as f32, q.z as f32];
                    if after != mesh.positions()[i] {
                        out.edit.moved.push((i as u32, mesh.positions()[i], after));
                    }
                }
            }
            out.moved = moved.iter().filter(|&&m| m).count();
            let mut after = mesh.positions().to_vec();
            for &(i, _, a) in &out.edit.moved {
                after[i as usize] = a;
            }
            out.left = faces.iter().filter(|&&f| wanted(&after, f)).count();
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inspect::{Kind, Values, inspect};
    use forge_mesh::history::History;

    fn faults(m: &RawMesh) -> [usize; 5] {
        let r = inspect(m, &Values::default());
        [
            Kind::NonFlatFaces,
            Kind::OpenEdges,
            Kind::OverSharedEdges,
            Kind::NonManifoldPoints,
            Kind::FlippedNormals,
        ]
        .map(|k| r.count(k).1 as usize)
    }

    #[test]
    fn split_cuts_bent_faces_without_moving_a_point() {
        let mut m = forge_mesh::test_meshes::bent_box(20.0, 1.0);
        assert_eq!(faults(&m), [3, 0, 0, 0, 0]);
        let original = m.clone();
        let done = make_planar(&m, Mode::Split, DEFAULT_DISTANCE, 1.0, None);
        assert_eq!((done.split, done.left), (3, 0));
        assert!(done.edit.moved.is_empty());
        let mut h = History::default();
        h.apply(&mut m, done.edit);
        assert_eq!(faults(&m), [0; 5]);
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
    }

    #[test]
    fn flatten_moves_points_only_within_the_distance() {
        let m = forge_mesh::test_meshes::bent_box(20.0, 1.0);
        // Too small a distance: the faces stay bent, no point beyond it.
        let held = make_planar(&m, Mode::Flatten, DEFAULT_DISTANCE, 1.0, None);
        assert_eq!(held.left, 3);
        let furthest = |e: &Edit| {
            e.moved
                .iter()
                .map(|(_, b, a)| {
                    (DVec3::from_array(a.map(f64::from)) - DVec3::from_array(b.map(f64::from)))
                        .length()
                })
                .fold(0.0, f64::max)
        };
        assert!(furthest(&held.edit) <= DEFAULT_DISTANCE + 1e-6);
        // Room enough: the quads come out flat and stay quads.
        let mut flat = m.clone();
        let done = make_planar(&m, Mode::Flatten, 1.0, 1.0, None);
        assert_eq!(done.left, 0, "{done:?}");
        assert!(furthest(&done.edit) <= 1.0 + 1e-6);
        History::default().apply(&mut flat, done.edit);
        assert_eq!(faults(&flat), [0; 5]);
        assert_eq!(flat.live_face_count(), 6);
    }

    #[test]
    fn a_flat_box_is_left_alone() {
        let m = forge_mesh::test_meshes::quad_box(10.0);
        for mode in [Mode::Split, Mode::Flatten] {
            assert!(make_planar(&m, mode, 1.0, 1.0, None).edit.is_empty());
        }
    }
}
