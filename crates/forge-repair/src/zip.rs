//! MeshForge — Zip, Fuse's crack closing | v1.0.0 | Thursday 31 December 2026
//!
//! Closes cracks (production notes §2 item 21, §4.6): two open edges lying
//! within the Zip Distance of each other, over the whole mesh or only
//! inside given boxes (the selected faults' areas). No face is added; holes
//! wider than the distance are left for Fill, which comes next.
//!
//! * **T-vertices:** where a point on a hole lies within the distance of
//!   another open edge, between its ends and further than the distance from
//!   both, the face on that edge is split there, at the point's foot on the
//!   edge: a triangle into two, an n-gon by the new corner. The face's
//!   surface does not move.
//! * **Joining:** points on holes within the distance of one another move
//!   together to their middle, so the two sides of a crack share their
//!   edges. Two points of one face never join.
//!
//! A join is undone, and counted as skipped, where it would make an
//! over-shared edge or a bowtie, or turn a face round. Each pass splits,
//! then joins, on the result of the last (at most [`MAX_PASSES`]), until
//! nothing changes. No point moves further than the distance.
//!
//! Points at exactly one place count as one, as the Inspector takes them
//! ([`RawMesh::coincident_groups`]); open edges and nearby points are found
//! by sorting, not by a map per element (§2 item 9); geometry in `f64`.
//!
//! The result is one [`Edit`] for the undo history: points moved, faces
//! removed, points and faces added.

use forge_geom::DVec3;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

/// The Zip Distance offered first, in mm (Overwatch, Tuesday 3 November
/// 2026): ten times the Weld Distance.
pub const DEFAULT_DISTANCE: f64 = 0.01;
/// Most passes over the mesh.
pub const MAX_PASSES: usize = 8;

/// What [`zip`] did.
#[derive(Debug, Default)]
pub struct Zipped {
    /// The edit: points moved, faces removed, points and faces added.
    pub edit: Edit,
    /// Corners added at T-vertices.
    pub split: usize,
    /// Places joined to another.
    pub joined: usize,
    /// Joins undone, as they would break the mesh.
    pub skipped: usize,
}

/// Closes `mesh`'s cracks narrower than `distance` mm: everywhere with
/// `None`, else only where the points lie inside a box of `regions`.
pub fn zip(mesh: &RawMesh, distance: f64, regions: Option<&[(DVec3, DVec3)]>) -> Zipped {
    let mut work = mesh.clone();
    let mut out = Zipped::default();
    if distance > 0.0 {
        for _ in 0..MAX_PASSES {
            let split = split_pass(&mut work, distance, regions);
            let (joined, skipped) = join_pass(&mut work, distance, regions);
            out.split += split;
            out.joined += joined;
            out.skipped = skipped;
            if split == 0 && joined == 0 {
                break;
            }
        }
    }
    out.edit = difference(mesh, &work);
    out
}

/// The one edit that takes `before` to `after` (an edited copy of it).
fn difference(before: &RawMesh, after: &RawMesh) -> Edit {
    let mut edit = Edit::default();
    for (i, (b, a)) in before.positions().iter().zip(after.positions()).enumerate() {
        if b != a {
            edit.moved.push((i as u32, *b, *a));
        }
    }
    edit.removed = (0..before.face_count())
        .filter(|&f| before.is_live(f) && !after.is_live(f))
        .map(|f| f as u32)
        .collect();
    edit.added_points = after.positions()[before.vertex_count()..].to_vec();
    edit.added_faces = (before.face_count()..after.face_count())
        .filter(|&f| after.is_live(f))
        .map(|f| after.face(f).to_vec())
        .collect();
    edit
}

fn key(a: u32, b: u32) -> u64 {
    (u64::from(a.min(b)) << 32) | u64::from(a.max(b))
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

/// The mesh as one pass sees it: places, their positions, every side of
/// every live face, and the faces at each place.
struct View {
    place: Vec<u32>,
    /// A point at each place.
    at: Vec<u32>,
    /// Every side by its two places (lower first), with its ends in the
    /// face's winding and the face.
    sides: Vec<(u64, u32, u32, u32)>,
    /// Every live face at every place it has.
    around: Vec<(u32, u32)>,
}

impl View {
    fn new(mesh: &RawMesh) -> Self {
        let (place, places) = mesh.coincident_groups();
        let mut at = vec![0u32; places];
        for (i, &g) in place.iter().enumerate().rev() {
            at[g as usize] = i as u32;
        }
        let mut sides = Vec::new();
        let mut around = Vec::new();
        for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
            let c = mesh.face(f);
            for k in 0..c.len() {
                let (a, b) = (place[c[k] as usize], place[c[(k + 1) % c.len()] as usize]);
                if a != b {
                    sides.push((key(a, b), a, b, f as u32));
                }
                around.push((a, f as u32));
            }
        }
        sides.sort_unstable();
        around.sort_unstable();
        around.dedup();
        Self {
            place,
            at,
            sides,
            around,
        }
    }

    fn pos(&self, mesh: &RawMesh, g: u32) -> DVec3 {
        let q = mesh.positions()[self.at[g as usize] as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    }

    /// The open sides: those of one face only.
    fn open(&self) -> Vec<(u32, u32, u32)> {
        self.sides
            .chunk_by(|x, y| x.0 == y.0)
            .filter(|run| run.len() == 1)
            .map(|run| (run[0].1, run[0].2, run[0].3))
            .collect()
    }

    /// The faces on the edge between places `a` and `b`.
    fn on_edge(&self, a: u32, b: u32) -> impl Iterator<Item = u32> + '_ {
        let k = key(a, b);
        let first = self.sides.partition_point(|s| s.0 < k);
        self.sides[first..]
            .iter()
            .take_while(move |s| s.0 == k)
            .map(|s| s.3)
    }

    /// The faces at place `g`.
    fn at_place(&self, g: u32) -> impl Iterator<Item = u32> + '_ {
        let first = self.around.partition_point(|e| e.0 < g);
        self.around[first..]
            .iter()
            .take_while(move |e| e.0 == g)
            .map(|e| e.1)
    }

    fn places(&self, mesh: &RawMesh, f: u32) -> Vec<u32> {
        mesh.face(f as usize)
            .iter()
            .map(|&v| self.place[v as usize])
            .collect()
    }
}

/// The places on holes inside the regions, sorted by x.
fn hole_points(
    mesh: &RawMesh,
    view: &View,
    open: &[(u32, u32, u32)],
    regions: Option<&[(DVec3, DVec3)]>,
) -> Vec<(f64, u32)> {
    let mut points: Vec<(f64, u32)> = open
        .iter()
        .flat_map(|s| [s.0, s.1])
        .map(|g| (view.pos(mesh, g).x, g))
        .filter(|&(_, g)| inside(view.pos(mesh, g), regions))
        .collect();
    points.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
    points.dedup_by_key(|p| p.1);
    points
}

/// One pass of splitting faces at T-vertices, every T-vertex along an edge
/// at once, so the points across join at one height. Returns how many
/// corners were added.
fn split_pass(mesh: &mut RawMesh, distance: f64, regions: Option<&[(DVec3, DVec3)]>) -> usize {
    let view = View::new(mesh);
    let open = view.open();
    let points = hole_points(mesh, &view, &open, regions);
    let mut touched = vec![false; mesh.face_count()];
    // Each split side: its face, its ends, and the feet along it in order.
    let mut splits: Vec<(u32, u32, u32, Vec<DVec3>)> = Vec::new();
    for &(u, v, f) in &open {
        // A triangle splits along one side per pass; an n-gon along all.
        if touched[f as usize] && mesh.face(f as usize).len() == 3 {
            continue;
        }
        let (pu, pv) = (view.pos(mesh, u), view.pos(mesh, v));
        let along = pv - pu;
        let length2 = along.length_squared();
        if length2 == 0.0 {
            continue;
        }
        let first = points.partition_point(|p| p.0 < pu.x.min(pv.x) - distance);
        let mut feet: Vec<(f64, DVec3)> = Vec::new();
        for &(x, g) in &points[first..] {
            if x > pu.x.max(pv.x) + distance {
                break;
            }
            if g == u || g == v {
                continue;
            }
            let q = view.pos(mesh, g);
            let s = (q - pu).dot(along) / length2;
            let foot = pu + along * s;
            if s > 0.0
                && s < 1.0
                && (q - foot).length() <= distance
                && (q - pu).length() > distance
                && (q - pv).length() > distance
            {
                feet.push((s, foot));
            }
        }
        feet.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        // Feet within the distance of the one before are one.
        feet.dedup_by(|b, a| (b.1 - a.1).length() <= distance);
        if !feet.is_empty() {
            touched[f as usize] = true;
            splits.push((f, u, v, feet.into_iter().map(|f| f.1).collect()));
        }
    }
    splits.sort_unstable_by_key(|s| s.0);
    let mut added = 0;
    for run in splits.chunk_by(|x, y| x.0 == y.0) {
        let f = run[0].0;
        let c = mesh.face(f as usize).to_vec();
        let n = c.len();
        let side = |u: u32, v: u32| {
            (0..n).find(|&k| {
                view.place[c[k] as usize] == u && view.place[c[(k + 1) % n] as usize] == v
            })
        };
        // The new corners after each corner they follow.
        let mut after: Vec<Vec<u32>> = vec![Vec::new(); n];
        for (_, u, v, feet) in run {
            let Some(k) = side(*u, *v) else {
                continue;
            };
            after[k] = feet
                .iter()
                .map(|q| mesh.add_vertex([q.x as f32, q.y as f32, q.z as f32]))
                .collect();
            added += feet.len();
        }
        mesh.set_removed(f as usize, true);
        if n == 3 {
            // A fan from the corner across the split side.
            let k = (0..3).find(|&k| !after[k].is_empty()).unwrap_or(0);
            let w = c[(k + 2) % 3];
            let mut line = vec![c[k]];
            line.extend(&after[k]);
            line.push(c[(k + 1) % 3]);
            for pair in line.windows(2) {
                mesh.add_face(&[pair[0], pair[1], w]);
            }
        } else {
            let mut corners = Vec::with_capacity(n + added);
            for k in 0..n {
                corners.push(c[k]);
                corners.extend(&after[k]);
            }
            mesh.add_face(&corners);
        }
    }
    added
}

/// One pass of joining hole points within the distance. Returns how many
/// places moved, and how many groups were left as they would break the
/// mesh.
fn join_pass(
    mesh: &mut RawMesh,
    distance: f64,
    regions: Option<&[(DVec3, DVec3)]>,
) -> (usize, usize) {
    let view = View::new(mesh);
    let open = view.open();
    let points = hole_points(mesh, &view, &open, regions);
    let places = view.at.len() as u32;
    let mut sets = Sets((0..places).collect());
    let share_face = |a: u32, b: u32| view.at_place(a).any(|f| view.places(mesh, f).contains(&b));
    for (n, &(x, a)) in points.iter().enumerate() {
        let pa = view.pos(mesh, a);
        for &(y, b) in &points[n + 1..] {
            if y - x > distance {
                break;
            }
            if (view.pos(mesh, b) - pa).length() <= distance && !share_face(a, b) {
                sets.join(a, b);
            }
        }
    }
    // The groups, by their root.
    let mut groups: Vec<(u32, u32)> = points.iter().map(|&(_, g)| (sets.find(g), g)).collect();
    groups.sort_unstable();
    let groups: Vec<Vec<u32>> = groups
        .chunk_by(|x, y| x.0 == y.0)
        .filter(|run| run.len() > 1)
        .map(|run| run.iter().map(|r| r.1).collect())
        .collect();

    // Each group's move, kept only if no face of it has two corners in the
    // group or turns round.
    let mut moves: Vec<(Vec<u32>, DVec3)> = Vec::new();
    let mut skipped = 0;
    for group in groups {
        let middle = group.iter().map(|&g| view.pos(mesh, g)).sum::<DVec3>() / group.len() as f64;
        let faces: Vec<u32> = group.iter().flat_map(|&g| view.at_place(g)).collect();
        let keeps = faces.iter().all(|&f| {
            let c = view.places(mesh, f);
            let mine = c.iter().filter(|g| group.contains(g)).count();
            let normal = |moved: bool| {
                let p: Vec<DVec3> = c
                    .iter()
                    .map(|&g| {
                        if moved && group.contains(&g) {
                            middle
                        } else {
                            view.pos(mesh, g)
                        }
                    })
                    .collect();
                (1..p.len() - 1)
                    .map(|i| (p[i] - p[0]).cross(p[i + 1] - p[0]))
                    .sum::<DVec3>()
            };
            mine == 1 && normal(false).dot(normal(true)) > 0.0
        });
        if keeps {
            moves.push((group, middle));
        } else {
            skipped += 1;
        }
    }

    // Move, then take back any group whose place is left with an
    // over-shared edge or a bowtie, until none is.
    let old: Vec<[f32; 3]> = mesh.positions().to_vec();
    let set = |mesh: &mut RawMesh, group: &[u32], to: Option<DVec3>| {
        for (i, &g) in view.place.iter().enumerate() {
            if group.contains(&g) {
                let p = to.map_or(old[i], |m| [m.x as f32, m.y as f32, m.z as f32]);
                mesh.set_position(i, p);
            }
        }
    };
    for (group, middle) in &moves {
        set(mesh, group, Some(*middle));
    }
    let mut live = vec![true; moves.len()];
    for _ in 0..4 {
        let after = View::new(mesh);
        let mut bad: Vec<usize> = Vec::new();
        for (k, (group, _)) in moves.iter().enumerate() {
            if !live[k] {
                continue;
            }
            let g = after.place[view.at[group[0] as usize] as usize];
            if broken(mesh, &after, g) {
                bad.push(k);
            }
        }
        if bad.is_empty() {
            break;
        }
        for k in bad {
            live[k] = false;
            skipped += 1;
            set(mesh, &moves[k].0, None);
        }
    }
    let joined = moves
        .iter()
        .zip(&live)
        .filter(|(_, l)| **l)
        .map(|(m, _)| m.0.len())
        .sum();
    (joined, skipped)
}

/// Whether place `g` has an edge of more than two faces, or its faces fall
/// into more than one fan (a bowtie).
fn broken(mesh: &RawMesh, view: &View, g: u32) -> bool {
    let faces: Vec<u32> = view.at_place(g).collect();
    let mut sets = Sets((0..faces.len() as u32).collect());
    for (i, &f) in faces.iter().enumerate() {
        for x in view.places(mesh, f) {
            if x == g {
                continue;
            }
            let on: Vec<u32> = view.on_edge(g, x).collect();
            if on.len() > 2 {
                return true;
            }
            if on.len() == 2 {
                let other = if on[0] == f { on[1] } else { on[0] };
                if let Some(j) = faces.iter().position(|&h| h == other) {
                    sets.join(i as u32, j as u32);
                }
            }
        }
    }
    let roots = (0..faces.len() as u32)
        .map(|i| sets.find(i))
        .collect::<std::collections::BTreeSet<_>>();
    roots.len() > 1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::inspect::{Kind, Values, inspect};
    use forge_mesh::history::History;

    fn faults(m: &RawMesh) -> [usize; 4] {
        let r = inspect(m, &Values::default());
        [
            Kind::OpenEdges,
            Kind::OverSharedEdges,
            Kind::NonManifoldPoints,
            Kind::FlippedNormals,
        ]
        .map(|k| r.count(k).0)
    }

    #[test]
    fn a_crack_with_t_vertices_closes() {
        let mut m = forge_mesh::test_meshes::cracked_box(20.0, 0.005);
        assert!(faults(&m)[0] > 0, "the crack is open");
        let original = m.clone();
        let done = zip(&m, DEFAULT_DISTANCE, None);
        assert!(done.split > 0 && done.joined > 0, "{done:?}");
        assert_eq!(done.skipped, 0);
        let mut h = History::default();
        h.apply(&mut m, done.edit);
        assert_eq!(faults(&m), [0, 0, 0, 0]);
        assert!(h.undo(&mut m));
        assert_eq!(m, original);
    }

    #[test]
    fn a_crack_wider_than_the_distance_stays() {
        let m = forge_mesh::test_meshes::cracked_box(20.0, 0.05);
        let done = zip(&m, DEFAULT_DISTANCE, None);
        assert!(done.edit.is_empty());
        assert_eq!((done.split, done.joined), (0, 0));
    }

    #[test]
    fn only_points_inside_the_regions_join() {
        let m = forge_mesh::test_meshes::cracked_box(20.0, 0.005);
        let far = (DVec3::splat(100.0), DVec3::splat(101.0));
        assert!(zip(&m, DEFAULT_DISTANCE, Some(&[far])).edit.is_empty());
    }

    #[test]
    fn a_closed_box_is_left_alone() {
        let m = forge_mesh::test_meshes::quad_box(10.0);
        assert!(zip(&m, DEFAULT_DISTANCE, None).edit.is_empty());
    }
}
