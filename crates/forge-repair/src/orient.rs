//! MeshForge — Orient, Fuse's winding fix | v1.0.0 | Thursday 31 December 2026
//!
//! Turns faces so every piece faces outward (production notes §2 item 21,
//! §4.6), over the whole mesh or only pieces with a face inside given boxes
//! (the selected faults' areas). No point moves.
//!
//! * **Agreement:** within each piece (faces joined through edges of two
//!   faces), faces are turned to agree with their neighbours, from the
//!   largest face out. Of the two ways a piece can agree, the one turning
//!   the smaller area is taken.
//! * **Outside:** a closed piece (no open edge) is then tested by ray
//!   casting ([`facing_inward`]): rays go out from its largest faces along
//!   their normals and every crossing of the mesh is counted, the face a ray
//!   starts from excepted (0.0.28: a slightly bent quad's centre lies off
//!   its own triangles, which its ray would otherwise cross); an odd count
//!   means the face points inward. The vote is by area. A piece found
//!   facing inward is turned as a whole. Every piece is counted in the
//!   crossings, so the walls of an inside cavity stay facing into it.
//!
//! A piece whose faces cannot all agree (one sided, as a Möbius strip) is
//! left as it is and counted. Edges of more than two faces do not join
//! pieces (Split's to fix).
//!
//! Points at exactly one place count as one, as the Inspector takes them
//! ([`RawMesh::coincident_groups`]); edges are found by sorting, not by a
//! map per element (§2 item 9); geometry in `f64`.
//!
//! The result is one [`Edit`] for the undo history: each turned face
//! removed and added again, wound the other way.

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// Most faces of a piece that cast rays to find its outside.
pub const RAY_FACES: usize = 64;
/// Most crossings counted along one ray.
const MAX_CROSSINGS: usize = 10_000;

/// What [`orient`] did.
#[derive(Debug, Default)]
pub struct Oriented {
    /// The edit: turned faces removed and added again.
    pub edit: Edit,
    /// Faces turned.
    pub turned: usize,
    /// Pieces turned as a whole, found inside out.
    pub inside_out: usize,
    /// Pieces left as they are: their faces cannot all agree.
    pub left: usize,
}

/// Whether the faces sampled, each given by its face, centre and area
/// vector (normal times twice the area), face inward by a vote of their
/// areas: a ray out along each face's normal crossing the mesh an odd
/// number of times starts inside. Crossings of the face the ray starts
/// from are not counted. `points`, `triangles` and `bvh` are the whole
/// mesh's display triangles, `tri_face` each triangle's face; `size` is
/// the mesh's size, for the step past each crossing.
pub fn facing_inward(
    points: &[[f32; 3]],
    triangles: &[u32],
    tri_face: &[u32],
    bvh: &TriangleBvh,
    samples: impl Iterator<Item = (u32, DVec3, DVec3)>,
    size: f64,
) -> bool {
    let step = (size * 1e-7).max(1e-9);
    let (mut inward, mut outward) = (0.0, 0.0);
    for (face, centre, area) in samples {
        let Some(n) = area.try_normalize() else {
            continue;
        };
        let mut origin = centre + n * step;
        let mut crossings = 0;
        while crossings < MAX_CROSSINGS {
            let Some(hit) = bvh.ray_cast(points, triangles, origin, n) else {
                break;
            };
            if tri_face[hit.triangle as usize] != face {
                crossings += 1;
            }
            origin = hit.point + n * step;
        }
        if crossings % 2 == 1 {
            inward += area.length();
        } else {
            outward += area.length();
        }
    }
    inward > outward
}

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

/// Whether `q` lies inside a box of `regions` (all of space with `None`).
fn inside(q: DVec3, regions: Option<&[(DVec3, DVec3)]>) -> bool {
    regions.is_none_or(|boxes| {
        boxes.iter().any(|(lo, hi)| {
            let slack = DVec3::splat(1e-6 * (1.0 + (*hi - *lo).length()));
            q.cmpge(*lo - slack).all() && q.cmple(*hi + slack).all()
        })
    })
}

/// Turns `mesh`'s faces so each piece agrees and faces outward: every
/// piece with `None`, else only pieces with a point inside a box of
/// `regions`.
pub fn orient(mesh: &RawMesh, regions: Option<&[(DVec3, DVec3)]>) -> Oriented {
    let (place, places) = mesh.coincident_groups();
    let mut at = vec![0u32; places];
    for (i, &g) in place.iter().enumerate().rev() {
        at[g as usize] = i as u32;
    }
    let pos = |g: u32| {
        let q = mesh.positions()[at[g as usize] as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    let faces = mesh.face_count();
    let live: Vec<u32> = (0..faces as u32)
        .filter(|&f| mesh.is_live(f as usize))
        .collect();
    let corners = |f: u32| -> Vec<u32> {
        mesh.face(f as usize)
            .iter()
            .map(|&v| place[v as usize])
            .collect()
    };
    let mut area = vec![DVec3::ZERO; faces];
    let mut centre = vec![DVec3::ZERO; faces];
    // Every side: its key, whether it runs from the lower place, its face.
    let mut sides: Vec<(u64, bool, u32)> = Vec::new();
    for &f in &live {
        let c = corners(f);
        let p: Vec<DVec3> = c.iter().map(|&g| pos(g)).collect();
        area[f as usize] = (1..p.len() - 1)
            .map(|i| (p[i] - p[0]).cross(p[i + 1] - p[0]))
            .sum();
        centre[f as usize] = p.iter().sum::<DVec3>() / p.len() as f64;
        for k in 0..c.len() {
            let (a, b) = (c[k], c[(k + 1) % c.len()]);
            if a != b {
                let key = (u64::from(a.min(b)) << 32) | u64::from(a.max(b));
                sides.push((key, a < b, f));
            }
        }
    }
    sides.sort_unstable();

    // Pieces, and for each edge of two faces whether the two agree (run it
    // opposite ways).
    let mut sets = Sets((0..faces as u32).collect());
    let mut links: Vec<(u32, u32, bool)> = Vec::new();
    let mut open = vec![false; faces];
    for run in sides.chunk_by(|x, y| x.0 == y.0) {
        match run {
            [one] => open[one.2 as usize] = true,
            [x, y] => {
                sets.join(x.2, y.2);
                links.push((x.2, y.2, x.1 != y.1));
                links.push((y.2, x.2, x.1 != y.1));
            }
            _ => {}
        }
    }
    drop(sides);
    links.sort_unstable();

    // Each piece's faces, largest first.
    let mut by_piece: Vec<(u32, u32)> = live.iter().map(|&f| (sets.find(f), f)).collect();
    by_piece.sort_unstable_by(|a, b| {
        a.0.cmp(&b.0).then(
            area[b.1 as usize]
                .length_squared()
                .total_cmp(&area[a.1 as usize].length_squared()),
        )
    });

    // The display triangles, for the rays.
    let (lo, hi) = mesh.bounds().map_or((DVec3::ZERO, DVec3::ZERO), |(l, h)| {
        (
            DVec3::from_array(l.map(f64::from)),
            DVec3::from_array(h.map(f64::from)),
        )
    });
    let size = (hi - lo).length();
    let points: Vec<[f32; 3]> = at.iter().map(|&i| mesh.positions()[i as usize]).collect();
    let mut triangles = Vec::new();
    let mut tri_face = Vec::new();
    for &f in &live {
        let c = corners(f);
        for i in 1..c.len() - 1 {
            triangles.extend([c[0], c[i], c[i + 1]]);
            tri_face.push(f);
        }
    }
    let mut bvh: Option<TriangleBvh> = None;

    let mut turn = vec![false; faces];
    let mut seen = vec![false; faces];
    let mut out = Oriented::default();
    for piece in by_piece.chunk_by(|a, b| a.0 == b.0) {
        let members: Vec<u32> = piece.iter().map(|p| p.1).collect();
        if !members
            .iter()
            .any(|&f| corners(f).into_iter().any(|g| inside(pos(g), regions)))
        {
            continue;
        }
        // Agreement, outward from the largest face.
        let mut agree = true;
        let mut queue = vec![members[0]];
        seen[members[0] as usize] = true;
        while let Some(f) = queue.pop() {
            let first = links.partition_point(|l| l.0 < f);
            for &(_, g, agrees) in links[first..].iter().take_while(|l| l.0 == f) {
                let want = if agrees {
                    turn[f as usize]
                } else {
                    !turn[f as usize]
                };
                if seen[g as usize] {
                    agree &= turn[g as usize] == want;
                } else {
                    seen[g as usize] = true;
                    turn[g as usize] = want;
                    queue.push(g);
                }
            }
        }
        if !agree {
            for &f in &members {
                turn[f as usize] = false;
            }
            out.left += 1;
            continue;
        }
        let (turned, kept): (f64, f64) = members.iter().fold((0.0, 0.0), |(t, k), &f| {
            let a = area[f as usize].length();
            if turn[f as usize] {
                (t + a, k)
            } else {
                (t, k + a)
            }
        });
        let mut flip_all = turned > kept;
        // The outside of a closed piece, by rays.
        if !members.iter().any(|&f| open[f as usize]) {
            let bvh = bvh.get_or_insert_with(|| TriangleBvh::build(&points, &triangles));
            let samples = members.iter().take(RAY_FACES).map(|&f| {
                let facing = turn[f as usize] != flip_all;
                let a = area[f as usize];
                (f, centre[f as usize], if facing { -a } else { a })
            });
            if facing_inward(&points, &triangles, &tri_face, bvh, samples, size) {
                flip_all = !flip_all;
            }
        }
        for &f in &members {
            turn[f as usize] ^= flip_all;
        }
        if members.iter().all(|&f| turn[f as usize]) {
            out.inside_out += 1;
        }
    }
    for &f in &live {
        if turn[f as usize] {
            out.turned += 1;
            out.edit.removed.push(f);
            let mut c = mesh.face(f as usize).to_vec();
            c.reverse();
            out.edit.added_faces.push(c);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inspect::{Kind, Values, inspect};
    use forge_mesh::history::History;

    fn flipped(m: &RawMesh) -> (usize, u64) {
        inspect(m, &Values::default()).count(Kind::FlippedNormals)
    }

    /// The signed volume of the live faces: positive when they face out.
    fn volume(m: &RawMesh) -> f64 {
        let p = |v: u32| DVec3::from_array(m.positions()[v as usize].map(f64::from));
        (0..m.face_count())
            .filter(|&f| m.is_live(f))
            .map(|f| {
                let c = m.face(f);
                (1..c.len() - 1)
                    .map(|i| p(c[0]).dot(p(c[i]).cross(p(c[i + 1]))) / 6.0)
                    .sum::<f64>()
            })
            .sum()
    }

    #[test]
    fn faces_wound_wrong_and_a_piece_inside_out_are_turned() {
        let mut m = forge_mesh::test_meshes::flipped_boxes(20.0);
        let before = flipped(&m);
        assert!(
            before.0 >= 2,
            "faces wound wrong and the inside-out box: {before:?}"
        );
        let original = m.clone();
        let done = orient(&m, None);
        assert_eq!((done.inside_out, done.left), (1, 0), "{done:?}");
        let mut h = History::default();
        h.apply(&mut m, done.edit);
        assert_eq!(flipped(&m), (0, 0));
        assert!(volume(&m) > 0.0);
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
    }

    #[test]
    fn a_cavity_keeps_facing_into_itself() {
        // A box with a smaller box inside it facing inward: a hollow part.
        let mut m = forge_mesh::test_meshes::quad_box(20.0);
        let inner = forge_mesh::test_meshes::quad_box(10.0);
        let base = m.vertex_count() as u32;
        for p in inner.positions() {
            m.add_vertex([p[0], p[1], p[2] + 5.0]);
        }
        for f in 0..inner.face_count() {
            let mut c: Vec<u32> = inner.face(f).iter().map(|&v| v + base).collect();
            c.reverse();
            m.add_face(&c);
        }
        assert_eq!(flipped(&m), (0, 0));
        let done = orient(&m, None);
        assert!(done.edit.is_empty(), "{done:?}");
    }

    #[test]
    fn a_closed_box_is_left_alone() {
        let m = forge_mesh::test_meshes::quad_box(10.0);
        assert!(orient(&m, None).edit.is_empty());
    }

    #[test]
    fn a_box_of_slightly_bent_quads_is_not_inside_out() {
        // Each quad's centre lies a little off its own two triangles; its
        // ray must not count crossing them.
        for push in [0.2, 1.0, 3.0] {
            let m = forge_mesh::test_meshes::bent_box(20.0, push);
            assert_eq!(flipped(&m), (0, 0), "push {push}");
            assert!(orient(&m, None).edit.is_empty(), "push {push}");
        }
    }
}
