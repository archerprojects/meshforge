//! MeshForge — Remesh: Edge Length, Tolerance and Count rows, triangles | v1.0.0 | Thursday 31 December 2026
//!
//! Remeshes the faces a table gives a length (production notes §4.21) to
//! even triangles of about that length, as Botsch and Kobbelt's isotropic
//! remeshing ("A Remeshing Approach to Multiresolution Modeling", 2004):
//! repeated rounds of
//!
//! 1. **split** every edge longer than 4/3 of its length;
//! 2. **collapse** every edge shorter than 4/5 of it, unless that makes an
//!    edge longer than 4/3, folds a face or breaks the surface;
//! 3. **flip** edges toward six edges at every point;
//! 4. **relax** each point toward the middle of its neighbours, along the
//!    surface, then **project** it back onto the original surface.
//!
//! An edge's length is the smaller of its two points' (each point's is the
//! smallest of its faces' rows), so rows of different lengths meet without
//! a gap.
//!
//! **The mesh is preserved** (Overwatch, Tuesday 10 November 2026): kept
//! faces and their points never move. Where a remeshed area meets kept
//! faces its border points stay; its border edges may be split, and the
//! kept faces there take the new points (a kept triangle is cut into
//! triangles between them; a larger kept face takes them as corners).
//!
//! **Feature lines:** with a Feature Angle set (0: none), an edge whose two
//! faces meet at more than that angle is a crease. Creases are split along
//! themselves and shortened along themselves; their points slide along the
//! original crease to spread evenly, never off it (0.0.48); a point where a
//! crease ends or creases meet stays. Joined creases shorter in all than
//! the Minimum Crease (mm; 0: every crease held) are not held: a scan's
//! texture leaves such specks (Overwatch, Friday 13 November 2026).
//!
//! **Narrow walls** (0.0.48): where a crease runs alongside another closer
//! than two of its lengths (a wall or a cut between two rims), its points
//! take a length fitting two faces across the gap, never under a quarter
//! of their row's length.
//!
//! **Tolerance and Count rows** (0.0.50): each point's length comes from
//! the curvature ([`crate::sizing`], Dunyach et al. 2013), graded, and
//! taken again where a point moves; relaxation weights each triangle's
//! middle by its area and length (their eq. 6). The result is measured both
//! ways, new faces against the original and the original's points against
//! the new surface (detail lost); where a Tolerance row is over by its
//! measure, the lengths there are shortened by how far over and the area
//! runs again from the original, up to [`FIX_PASSES`] times, keeping the
//! best run (Overwatch, Friday 13 November 2026). A narrow wall's hold
//! passes only along its crease when an edge is split, never onto the
//! faces off it.
//!
//! Edges the mesh uses other than twice (open or over-shared) are counted
//! ([`Remeshed::open_edges`]): Remesh runs on a repaired mesh, and warns
//! otherwise.
//!
//! Points at one place are one point here (`RawMesh::coincident_groups`).
//! The result is one [`Edit`]: the remeshed faces (and kept faces split at
//! a seam) removed, the new ones added.

use std::collections::{HashMap, HashSet};

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

pub use crate::sizing::{Bounds, Target};
use crate::sizing::{Curvature, TRIANGLE_AREA, field};

/// Rounds of split, collapse, flip and relax.
pub const ROUNDS: usize = 6;
/// No row: the face is kept.
pub const KEEP: u32 = u32::MAX;
/// Most runs again where a Tolerance row is over (Overwatch, Friday 13
/// November 2026).
pub const FIX_PASSES: usize = 3;

/// How a Tolerance row is met (§4.21).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Measure {
    /// No point further than the tolerance.
    #[default]
    Worst,
    /// The mean distance within it.
    Average,
}

/// Remesh's values beside the rows.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Options {
    /// Degrees; 0 holds no crease.
    pub feature_angle: f64,
    /// mm; 0 holds every crease.
    pub min_crease: f64,
    /// The Shortest and Longest Edge, for Tolerance and Count rows.
    pub bounds: Bounds,
    /// How Tolerance rows are met.
    pub measure: Measure,
}

/// One row's figures after a remesh.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RowFigures {
    /// Faces made.
    pub faces: usize,
    /// The furthest a new face's middle lies from the original surface, mm.
    pub worst: f64,
    /// The mean of those distances, mm.
    pub average: f64,
    /// The furthest an original point lies from the new surface, mm: detail
    /// lost.
    pub back_worst: f64,
    /// The mean of those distances, mm.
    pub back_average: f64,
    /// Edge lengths reached, mm.
    pub shortest: f64,
    /// The median edge length, mm.
    pub median: f64,
    /// The longest edge, mm.
    pub longest: f64,
    /// The tolerance a Tolerance or Count row ran at, mm (a Count row's is
    /// found to land on its count); 0 for the others.
    pub tolerance: f64,
}

/// What Remesh made.
#[derive(Debug, Clone, Default)]
pub struct Remeshed {
    /// The change, as one undo step.
    pub edit: Edit,
    /// Each row's figures, in the rows' order.
    pub rows: Vec<RowFigures>,
    /// Edges of the mesh used other than twice: unrepaired faults, carried
    /// through.
    pub open_edges: usize,
    /// Runs made: more than 1 when a Tolerance row was over and was run
    /// again (at most 1 + [`FIX_PASSES`]); the best is kept.
    pub passes: usize,
    /// When a Tolerance row is still over: its distance by the measure (the
    /// worst or the mean), mm.
    pub over: Option<f64>,
}

/// About how many faces the rows would make: each face's area over the
/// area of an equilateral triangle of its length (an adaptive row's, the
/// mean of its points').
pub fn estimate(mesh: &RawMesh, targets: &[Target], face_row: &[u32], options: Options) -> u64 {
    if targets.iter().any(|t| t.adaptive()) {
        return Setup::new(mesh, targets, face_row, options).map_or(0, |s| s.estimate());
    }
    let p = mesh.positions();
    let at = |v: u32| DVec3::from_array(p[v as usize].map(f64::from));
    let mut total = 0.0;
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let Some(Target::Length(length)) = face_row
            .get(f)
            .and_then(|&r| targets.get(r as usize))
            .copied()
            .filter(|t| t.is_set())
        else {
            continue;
        };
        let c = mesh.face(f);
        let area: f64 = (1..c.len() - 1)
            .map(|i| {
                0.5 * (at(c[i]) - at(c[0]))
                    .cross(at(c[i + 1]) - at(c[0]))
                    .length()
            })
            .sum();
        total += area / (TRIANGLE_AREA * length * length);
    }
    total.round() as u64
}

/// The working surface.
struct Work {
    pos: Vec<DVec3>,
    /// Each working point's place in the mesh, if it is one of its points.
    place: Vec<Option<u32>>,
    /// Points that never move or go.
    locked: Vec<bool>,
    /// Each point's length, mm.
    length: Vec<f64>,
    /// The length a narrow wall holds each point to, mm (endless when
    /// none): kept when an adaptive length is taken again.
    narrow: Vec<f64>,
    /// The least each point's length may shrink to in a narrow wall: a
    /// quarter of its row's, mm.
    floor: Vec<f64>,
    tris: Vec<[u32; 3]>,
    row: Vec<u32>,
    alive: Vec<bool>,
    /// Each point's triangles (some may be dead).
    around: Vec<Vec<u32>>,
    /// Crease edges, lower point first.
    creases: HashSet<[u32; 2]>,
    /// Border edges, lower point first: the original edge (places, as the
    /// remeshed face runs) they lie on.
    border: HashMap<[u32; 2], [u32; 2]>,
}

fn key(a: u32, b: u32) -> [u32; 2] {
    if a < b { [a, b] } else { [b, a] }
}

impl Work {
    fn add_point(&mut self, p: DVec3, length: f64, locked: bool) -> u32 {
        self.pos.push(p);
        self.place.push(None);
        self.locked.push(locked);
        self.length.push(length);
        self.narrow.push(f64::INFINITY);
        self.floor.push(length / 4.0);
        self.around.push(Vec::new());
        (self.pos.len() - 1) as u32
    }

    fn add_tri(&mut self, t: [u32; 3], row: u32) -> u32 {
        let i = self.tris.len() as u32;
        self.tris.push(t);
        self.row.push(row);
        self.alive.push(true);
        for v in t {
            self.around[v as usize].push(i);
        }
        i
    }

    fn kill(&mut self, t: u32) {
        self.alive[t as usize] = false;
        for v in self.tris[t as usize] {
            self.around[v as usize].retain(|&x| x != t);
        }
    }

    fn normal(&self, t: [u32; 3]) -> DVec3 {
        let [a, b, c] = t.map(|v| self.pos[v as usize]);
        (b - a).cross(c - a)
    }

    /// The live triangles on edge `a`–`b`.
    fn on_edge(&self, a: u32, b: u32) -> Vec<u32> {
        self.around[a as usize]
            .iter()
            .copied()
            .filter(|&t| self.alive[t as usize] && self.tris[t as usize].contains(&b))
            .collect()
    }

    fn neighbours(&self, v: u32) -> Vec<u32> {
        let mut n: Vec<u32> = self.around[v as usize]
            .iter()
            .flat_map(|&t| self.tris[t as usize])
            .filter(|&w| w != v)
            .collect();
        n.sort_unstable();
        n.dedup();
        n
    }

    fn edge_length(&self, a: u32, b: u32) -> f64 {
        self.length[a as usize].min(self.length[b as usize])
    }

    fn len(&self, a: u32, b: u32) -> f64 {
        (self.pos[a as usize] - self.pos[b as usize]).length()
    }

    /// Every live edge, lower point first.
    fn edges(&self) -> Vec<[u32; 2]> {
        let mut e: Vec<[u32; 2]> = (0..self.tris.len())
            .filter(|&t| self.alive[t])
            .flat_map(|t| {
                let [a, b, c] = self.tris[t];
                [key(a, b), key(b, c), key(c, a)]
            })
            .collect();
        e.sort_unstable();
        e.dedup();
        e
    }

    /// The crease edges at `v`.
    fn crease_count(&self, v: u32) -> usize {
        self.neighbours(v)
            .iter()
            .filter(|&&w| self.creases.contains(&key(v, w)))
            .count()
    }

    fn split(&mut self, a: u32, b: u32) {
        let ts = self.on_edge(a, b);
        if ts.is_empty() {
            return;
        }
        let k = key(a, b);
        let parent = self.border.get(&k).copied();
        let crease = self.creases.contains(&k);
        let mid = 0.5 * (self.pos[a as usize] + self.pos[b as usize]);
        let m = self.add_point(mid, self.edge_length(a, b), parent.is_some());
        self.floor[m as usize] = self.floor[a as usize].min(self.floor[b as usize]);
        // A narrow wall holds the crease beside it, not the faces off it.
        if crease {
            self.narrow[m as usize] = self.narrow[a as usize].min(self.narrow[b as usize]);
        }
        for t in ts {
            let tri = self.tris[t as usize];
            let row = self.row[t as usize];
            // The triangle as x → y → z with x–y the edge.
            let i = (0..3)
                .find(|&i| key(tri[i], tri[(i + 1) % 3]) == k)
                .unwrap_or(0);
            let (x, y, z) = (tri[i], tri[(i + 1) % 3], tri[(i + 2) % 3]);
            self.kill(t);
            self.add_tri([x, m, z], row);
            self.add_tri([m, y, z], row);
        }
        if let Some(p) = parent {
            self.border.remove(&k);
            self.border.insert(key(a, m), p);
            self.border.insert(key(m, b), p);
        }
        if crease {
            self.creases.remove(&k);
            self.creases.insert(key(a, m));
            self.creases.insert(key(m, b));
        }
    }

    /// Collapses `v` into `u`, if allowed; returns whether it did.
    fn collapse(&mut self, v: u32, u: u32) -> bool {
        if self.locked[v as usize] {
            return false;
        }
        let k = key(u, v);
        if self.border.contains_key(&k) {
            return false;
        }
        let v_creases = self.crease_count(v);
        if v_creases > 0 && (!self.creases.contains(&k) || v_creases != 2) {
            return false;
        }
        let on = self.on_edge(u, v);
        if on.len() != 2 {
            return false;
        }
        // The link condition: u and v share only the two opposite points.
        let opposite: Vec<u32> = on
            .iter()
            .flat_map(|&t| self.tris[t as usize])
            .filter(|&w| w != u && w != v)
            .collect();
        let nu = self.neighbours(u);
        let common = self
            .neighbours(v)
            .into_iter()
            .filter(|w| nu.binary_search(w).is_ok())
            .count();
        if common != 2 || opposite.len() != 2 || opposite[0] == opposite[1] {
            return false;
        }
        let high = 4.0 / 3.0;
        let pu = self.pos[u as usize];
        let rest: Vec<u32> = self.around[v as usize]
            .iter()
            .copied()
            .filter(|&t| self.alive[t as usize] && !on.contains(&t))
            .collect();
        for &t in &rest {
            let tri = self.tris[t as usize];
            let moved = tri.map(|w| if w == v { u } else { w });
            let before = self.normal(tri);
            let after = self.normal(moved);
            if after.length_squared() == 0.0
                || before.dot(after) <= 0.2 * before.length() * after.length()
            {
                return false;
            }
            for w in tri {
                if w != v && (self.pos[w as usize] - pu).length() > high * self.edge_length(u, w) {
                    return false;
                }
            }
        }
        // The other crease at v carries on from u.
        let v_crease_other: Vec<u32> = self
            .neighbours(v)
            .into_iter()
            .filter(|&w| w != u && self.creases.contains(&key(v, w)))
            .collect();
        for t in on {
            self.kill(t);
        }
        for t in rest {
            let tri = self.tris[t as usize];
            self.around[v as usize].retain(|&x| x != t);
            self.tris[t as usize] = tri.map(|w| if w == v { u } else { w });
            self.around[u as usize].push(t);
        }
        self.creases.remove(&k);
        for w in v_crease_other {
            self.creases.remove(&key(v, w));
            self.creases.insert(key(u, w));
        }
        self.around[v as usize].clear();
        true
    }

    fn valence_target(&self, v: u32) -> i64 {
        if self.locked[v as usize] { 4 } else { 6 }
    }

    /// Flips edge `a`–`b` if that brings its four points nearer their
    /// targets; returns whether it did.
    fn flip(&mut self, a: u32, b: u32) -> bool {
        let k = key(a, b);
        if self.border.contains_key(&k) || self.creases.contains(&k) {
            return false;
        }
        let on = self.on_edge(a, b);
        if on.len() != 2 {
            return false;
        }
        let (t1, t2) = (on[0], on[1]);
        let tri1 = self.tris[t1 as usize];
        let i = (0..3)
            .find(|&i| key(tri1[i], tri1[(i + 1) % 3]) == k)
            .unwrap_or(0);
        let (x, y, c) = (tri1[i], tri1[(i + 1) % 3], tri1[(i + 2) % 3]);
        let Some(&d) = self.tris[t2 as usize].iter().find(|&&w| w != x && w != y) else {
            return false;
        };
        if c == d || self.neighbours(c).contains(&d) {
            return false;
        }
        let val = |v: u32| self.neighbours(v).len() as i64;
        let dev = |v: u32, n: i64| (n - self.valence_target(v)).pow(2);
        let before = dev(x, val(x)) + dev(y, val(y)) + dev(c, val(c)) + dev(d, val(d));
        let after =
            dev(x, val(x) - 1) + dev(y, val(y) - 1) + dev(c, val(c) + 1) + dev(d, val(d) + 1);
        if after >= before {
            return false;
        }
        // x → y → c and y → x → d: the new pair is x → d → c and d → y → c.
        let (n1, n2) = ([x, d, c], [d, y, c]);
        let old = self.normal(tri1) + self.normal(self.tris[t2 as usize]);
        for n in [n1, n2] {
            let m = self.normal(n);
            if m.length_squared() == 0.0 || m.dot(old) <= 0.2 * m.length() * old.length() {
                return false;
            }
        }
        let (r1, r2) = (self.row[t1 as usize], self.row[t2 as usize]);
        self.kill(t1);
        self.kill(t2);
        self.add_tri(n1, r1);
        self.add_tri(n2, r2);
        true
    }
}

/// Remeshes `mesh`'s faces whose row (`face_row`, by face index; [`KEEP`]
/// for none) is set in `targets`. `Err` when there is nothing to remesh.
///
/// With Tolerance rows the result is measured both ways; where a row is
/// over its tolerance (by [`Options::measure`]), the lengths there are
/// shortened and the area is run again from the original, up to
/// [`FIX_PASSES`] times; the run least over is kept.
pub fn remesh(
    mesh: &RawMesh,
    targets: &[Target],
    face_row: &[u32],
    options: Options,
) -> Result<Remeshed, &'static str> {
    let setup = Setup::new(mesh, targets, face_row, options)?;
    let mut field = setup.field();
    let reach = setup.reach(&field);
    let w = setup.run(&field, reach);
    let mut measured = setup.measure(&w, reach);
    let mut passes = 1;
    // The best run so far: the least over, by the measure.
    let mut best_over = setup.over(&measured);
    let mut best = (w, measured.figures.clone());
    while passes <= FIX_PASSES {
        let Some(next) = setup.shortened(&field, &measured) else {
            break;
        };
        field = next;
        let w = setup.run(&field, reach);
        measured = setup.measure(&w, reach);
        passes += 1;
        let o = setup.over(&measured);
        if o.zip(best_over).is_some_and(|(o, b)| o.0 < b.0) {
            best_over = o;
            best = (w, measured.figures.clone());
        }
    }
    let (w, mut rows) = best;
    for (f, &t) in rows.iter_mut().zip(&setup.tols) {
        f.tolerance = t;
    }
    let over = best_over.filter(|o| o.0 > 1.0).map(|o| o.1);
    Ok(Remeshed {
        edit: setup.finish(&w),
        rows,
        open_edges: setup.open_edges,
        passes,
        over,
    })
}

/// A remesh's measures: the figures, and where it is off.
struct Measured {
    figures: Vec<RowFigures>,
    /// Each new face's row, the original triangle nearest its middle, and
    /// the distance, mm.
    faces: Vec<(u32, u32, f64)>,
    /// Each original place's row and its distance from the new surface,
    /// mm.
    places: Vec<(u32, u32, f64)>,
}

/// What a remesh works from: the area, its places and the original
/// surface.
struct Setup<'a> {
    mesh: &'a RawMesh,
    targets: &'a [Target],
    options: Options,
    /// Each face's row; [`KEEP`] when dead or its row is not set.
    rows: Vec<u32>,
    /// The remeshed faces.
    region: Vec<usize>,
    place_of: Vec<u32>,
    /// Each place's first point.
    first: Vec<u32>,
    /// Places on a kept face.
    kept_point: Vec<bool>,
    /// Edge uses by places: all live faces, and the remeshed ones.
    uses: HashMap<[u32; 2], (u32, u32)>,
    open_edges: usize,
    /// The remeshed faces as triangles, by point, by place, and their rows.
    original: Vec<u32>,
    original_places: Vec<[u32; 3]>,
    original_row: Vec<u32>,
    /// The original surface, to project onto.
    bvh: TriangleBvh,
    /// Present when a row is Tolerance or Count.
    curvature: Option<Curvature>,
    /// Each row's tolerance (Tolerance and Count rows; else 0), mm.
    tols: Vec<f64>,
    /// Places on an adaptive row's triangles: those grading may lower.
    adaptive: Vec<bool>,
}

impl<'a> Setup<'a> {
    fn new(
        mesh: &'a RawMesh,
        targets: &'a [Target],
        face_row: &[u32],
        options: Options,
    ) -> Result<Self, &'static str> {
        let rows: Vec<u32> = (0..mesh.face_count())
            .map(|f| {
                face_row
                    .get(f)
                    .copied()
                    .filter(|&r| {
                        mesh.is_live(f) && targets.get(r as usize).is_some_and(|t| t.is_set())
                    })
                    .unwrap_or(KEEP)
            })
            .collect();
        let region: Vec<usize> = (0..mesh.face_count())
            .filter(|&f| rows[f] != KEEP)
            .collect();
        if region.is_empty() {
            return Err("Nothing To Remesh: Every Row Is Keep");
        }
        let p = mesh.positions();
        let (place_of, places) = mesh.coincident_groups();
        let mut first = vec![u32::MAX; places];
        for (v, &pl) in place_of.iter().enumerate() {
            if first[pl as usize] == u32::MAX {
                first[pl as usize] = v as u32;
            }
        }
        let mut uses: HashMap<[u32; 2], (u32, u32)> = HashMap::new();
        let mut kept_point = vec![false; places];
        for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
            let c: Vec<u32> = mesh.face(f).iter().map(|&v| place_of[v as usize]).collect();
            let mine = rows[f] != KEEP;
            for i in 0..c.len() {
                let e = uses.entry(key(c[i], c[(i + 1) % c.len()])).or_default();
                e.0 += 1;
                e.1 += u32::from(mine);
                if !mine {
                    kept_point[c[i] as usize] = true;
                }
            }
        }
        let open_edges = uses.values().filter(|&&(all, _)| all != 2).count();
        let mut original: Vec<u32> = Vec::new();
        let mut original_places: Vec<[u32; 3]> = Vec::new();
        let mut original_row: Vec<u32> = Vec::new();
        for &f in &region {
            let c = mesh.face(f);
            for i in 1..c.len() - 1 {
                let t = [c[0], c[i], c[i + 1]];
                original.extend_from_slice(&t);
                original_places.push(t.map(|v| place_of[v as usize]));
                original_row.push(rows[f]);
            }
        }
        let bvh = TriangleBvh::build(p, &original);
        let curvature = targets.iter().any(|t| t.adaptive()).then(|| {
            let pos: Vec<DVec3> = first
                .iter()
                .map(|&v| {
                    if v == u32::MAX {
                        DVec3::ZERO
                    } else {
                        DVec3::from_array(p[v as usize].map(f64::from))
                    }
                })
                .collect();
            Curvature::of(
                &pos,
                &original_places,
                options.feature_angle,
                options.bounds,
            )
        });
        let tols: Vec<f64> = targets
            .iter()
            .enumerate()
            .map(|(r, &t)| match (t, &curvature) {
                (Target::Tolerance(e), _) if e > 0.0 => e,
                (Target::Count(n), Some(c)) if n > 0 => {
                    c.solve_count(&original_places, &original_row, r as u32, n)
                }
                _ => 0.0,
            })
            .collect();
        let adaptive =
            crate::sizing::adaptive_places(first.len(), &original_places, &original_row, targets);
        Ok(Self {
            mesh,
            targets,
            options,
            rows,
            region,
            place_of,
            first,
            kept_point,
            uses,
            open_edges,
            original,
            original_places,
            original_row,
            bvh,
            curvature,
            tols,
            adaptive,
        })
    }

    fn at(&self, v: u32) -> DVec3 {
        DVec3::from_array(self.mesh.positions()[v as usize].map(f64::from))
    }

    /// Each place's length, mm.
    fn field(&self) -> Vec<f64> {
        field(
            self.first.len(),
            &self.original_places,
            &self.original_row,
            self.targets,
            &self.tols,
            self.curvature.as_ref(),
        )
    }

    /// How far to look for the original surface: four of the longest
    /// lengths.
    fn reach(&self, field: &[f64]) -> f64 {
        4.0 * field
            .iter()
            .copied()
            .filter(|l| l.is_finite())
            .fold(0.0, f64::max)
    }

    /// About how many faces the rows would make.
    fn estimate(&self) -> u64 {
        let f = self.field();
        let mut total = 0.0;
        for (t, tri) in self.original_places.iter().enumerate() {
            let [a, b, c] = [0, 1, 2].map(|k| self.at(self.original[3 * t + k]));
            let area = 0.5 * (b - a).cross(c - a).length();
            let l = match self.targets[self.original_row[t] as usize] {
                Target::Length(l) => l,
                _ => tri.iter().map(|&v| f[v as usize]).sum::<f64>() / 3.0,
            };
            total += area / (TRIANGLE_AREA * l * l);
        }
        total.round() as u64
    }

    /// The working surface, remeshed to the lengths `field` gives.
    fn run(&self, field: &[f64], reach: f64) -> Work {
        let (mesh, place_of) = (self.mesh, &self.place_of);
        let p = mesh.positions();
        let adaptive = self.curvature.is_some();
        let interior = |a: u32, b: u32| {
            self.uses
                .get(&key(a, b))
                .is_some_and(|&(all, mine)| all == 2 && mine == 2)
        };
        let mut w = Work {
            pos: Vec::new(),
            place: Vec::new(),
            locked: Vec::new(),
            length: Vec::new(),
            narrow: Vec::new(),
            floor: Vec::new(),
            tris: Vec::new(),
            row: Vec::new(),
            alive: Vec::new(),
            around: Vec::new(),
            creases: HashSet::new(),
            border: HashMap::new(),
        };
        let mut work_of: HashMap<u32, u32> = HashMap::new();
        for &f in &self.region {
            let row = self.rows[f];
            let c: Vec<u32> = mesh.face(f).iter().map(|&v| place_of[v as usize]).collect();
            let ids: Vec<u32> = c
                .iter()
                .map(|&pl| {
                    *work_of.entry(pl).or_insert_with(|| {
                        let i = w.add_point(
                            self.at(self.first[pl as usize]),
                            field[pl as usize],
                            self.kept_point[pl as usize],
                        );
                        w.place[i as usize] = Some(pl);
                        i
                    })
                })
                .collect();
            for i in 0..c.len() {
                let (a, b) = (c[i], c[(i + 1) % c.len()]);
                if !interior(a, b) {
                    let (ia, ib) = (ids[i], ids[(i + 1) % c.len()]);
                    w.locked[ia as usize] = true;
                    w.locked[ib as usize] = true;
                    w.border.insert(key(ia, ib), [a, b]);
                }
            }
            for i in 1..c.len() - 1 {
                w.add_tri([ids[0], ids[i], ids[i + 1]], row);
            }
        }
        // Fan diagonals inside a face are not borders, nor creases.
        let feature_angle = self.options.feature_angle;
        if feature_angle > 0.0 {
            let limit = feature_angle.to_radians().cos();
            for [a, b] in w.edges() {
                if w.border.contains_key(&[a, b]) {
                    continue;
                }
                let on = w.on_edge(a, b);
                if on.len() == 2 {
                    let (n1, n2) = (
                        w.normal(w.tris[on[0] as usize]),
                        w.normal(w.tris[on[1] as usize]),
                    );
                    if n1.length_squared() > 0.0
                        && n2.length_squared() > 0.0
                        && n1.normalize().dot(n2.normalize()) < limit
                    {
                        w.creases.insert([a, b]);
                    }
                }
            }
            if self.options.min_crease > 0.0 {
                drop_short_creases(&mut w, self.options.min_crease);
            }
            // Where a crease ends or creases meet, the point stays.
            for v in 0..w.pos.len() as u32 {
                let n = w.crease_count(v);
                if n != 0 && n != 2 {
                    w.locked[v as usize] = true;
                }
            }
        }
        // The original creases, to slide along.
        let lines = Lines::of(&w, median_length(&w));
        let original = &self.original;
        let bvh = &self.bvh;
        for _ in 0..ROUNDS {
            // Split, until none is too long.
            for _ in 0..8 {
                let long: Vec<[u32; 2]> = w
                    .edges()
                    .into_iter()
                    .filter(|&[a, b]| w.len(a, b) > 4.0 / 3.0 * w.edge_length(a, b))
                    .collect();
                if long.is_empty() {
                    break;
                }
                for [a, b] in long {
                    w.split(a, b);
                }
            }
            if !w.creases.is_empty() {
                narrow_walls(&mut w);
            }
            // Collapse, until none goes.
            for _ in 0..8 {
                let mut gone = 0;
                for [a, b] in w.edges() {
                    if w.around[a as usize].is_empty() || w.around[b as usize].is_empty() {
                        continue;
                    }
                    if w.on_edge(a, b).is_empty() || w.len(a, b) >= 0.8 * w.edge_length(a, b) {
                        continue;
                    }
                    if w.collapse(b, a) || w.collapse(a, b) {
                        gone += 1;
                    }
                }
                if gone == 0 {
                    break;
                }
            }
            // Flip.
            for [a, b] in w.edges() {
                w.flip(a, b);
            }
            let grid = PointGrid::of(&w, median_length(&w));
            // Relax along the surface, then back onto it; crease points
            // along their crease.
            for v in 0..w.pos.len() as u32 {
                if w.locked[v as usize] || w.around[v as usize].is_empty() {
                    continue;
                }
                let along: Vec<u32> = w
                    .neighbours(v)
                    .into_iter()
                    .filter(|&u| w.creases.contains(&key(u, v)))
                    .collect();
                if !along.is_empty() {
                    if along.len() == 2 {
                        let middle = 0.5 * (w.pos[along[0] as usize] + w.pos[along[1] as usize]);
                        if let Some(q) = lines.nearest(middle, w.length[v as usize]) {
                            w.slide(v, q, &grid);
                        }
                    }
                    continue;
                }
                let centre = if adaptive {
                    // Dunyach et al.'s eq. 6: the triangles' middles,
                    // weighted by area and length.
                    let (mut sum, mut weight) = (DVec3::ZERO, 0.0);
                    for &t in &w.around[v as usize] {
                        let tri = w.tris[t as usize];
                        let [a, b, c] = tri.map(|u| w.pos[u as usize]);
                        let l = tri.iter().map(|&u| w.length[u as usize]).sum::<f64>() / 3.0;
                        let k = 0.5 * (b - a).cross(c - a).length() * l;
                        if k.is_finite() {
                            sum += (a + b + c) / 3.0 * k;
                            weight += k;
                        }
                    }
                    if weight <= 0.0 {
                        continue;
                    }
                    sum / weight
                } else {
                    let n = w.neighbours(v);
                    if n.is_empty() {
                        continue;
                    }
                    n.iter().map(|&u| w.pos[u as usize]).sum::<DVec3>() / n.len() as f64
                };
                let normal: DVec3 = w.around[v as usize]
                    .iter()
                    .map(|&t| w.normal(w.tris[t as usize]))
                    .sum();
                let Some(normal) = normal.try_normalize() else {
                    continue;
                };
                let here = w.pos[v as usize];
                let shift = centre - here;
                let moved = here + shift - normal * normal.dot(shift);
                match bvh.nearest(p, original, moved, reach) {
                    Some(n) => {
                        w.pos[v as usize] = n.point;
                        if adaptive {
                            // The length where the point now stands.
                            let t = n.triangle as usize;
                            let l: f64 = (0..3)
                                .map(|k| {
                                    n.shares[k]
                                        * field[place_of[original[3 * t + k] as usize] as usize]
                                })
                                .sum();
                            if l.is_finite() && l > 0.0 {
                                w.length[v as usize] = l.min(w.narrow[v as usize]);
                            }
                        }
                    }
                    None => w.pos[v as usize] = moved,
                }
            }
        }
        w
    }

    /// The working surface measured both ways against the original, by
    /// row.
    fn measure(&self, w: &Work, reach: f64) -> Measured {
        let p = self.mesh.positions();
        let rows = self.targets.len();
        let mut figures = vec![RowFigures::default(); rows];
        let mut lengths: Vec<Vec<f64>> = vec![Vec::new(); rows];
        let mut there: Vec<Vec<f64>> = vec![Vec::new(); rows];
        let mut back: Vec<Vec<f64>> = vec![Vec::new(); rows];
        let mut faces = Vec::new();
        let mut new_tris: Vec<u32> = Vec::new();
        for t in 0..w.tris.len() {
            if !w.alive[t] {
                continue;
            }
            let tri = w.tris[t];
            new_tris.extend_from_slice(&tri);
            let row = w.row[t];
            let [a, b, c] = tri.map(|v| w.pos[v as usize]);
            let middle = (a + b + c) / 3.0;
            let (d, near) = self
                .bvh
                .nearest(p, &self.original, middle, reach)
                .map_or((reach, u32::MAX), |n| (n.distance, n.triangle));
            if let (Some(f), Some(l), Some(r)) = (
                figures.get_mut(row as usize),
                lengths.get_mut(row as usize),
                there.get_mut(row as usize),
            ) {
                f.faces += 1;
                l.extend([(a - b).length(), (b - c).length(), (c - a).length()]);
                r.push(d);
                if near != u32::MAX {
                    faces.push((row, near, d));
                }
            }
        }
        // The original's points against the new surface: detail lost.
        let new_points: Vec<[f32; 3]> = w
            .pos
            .iter()
            .map(|q| [q.x as f32, q.y as f32, q.z as f32])
            .collect();
        let new_bvh = TriangleBvh::build(&new_points, &new_tris);
        let mut seen = vec![false; self.first.len()];
        let mut places = Vec::new();
        for (t, tri) in self.original_places.iter().enumerate() {
            let row = self.original_row[t];
            for (k, &pl) in tri.iter().enumerate() {
                if std::mem::replace(&mut seen[pl as usize], true) {
                    continue;
                }
                let q = self.at(self.original[3 * t + k]);
                let d = new_bvh
                    .nearest(&new_points, &new_tris, q, reach)
                    .map_or(reach, |n| n.distance);
                if let Some(b) = back.get_mut(row as usize) {
                    b.push(d);
                }
                places.push((pl, row, d));
            }
        }
        for (r, f) in figures.iter_mut().enumerate() {
            let l = &mut lengths[r];
            if !l.is_empty() {
                l.sort_by(f64::total_cmp);
                f.shortest = l[0];
                f.median = l[l.len() / 2];
                f.longest = l[l.len() - 1];
            }
            let (worst, mean) = spread(&there[r]);
            f.worst = worst;
            f.average = mean;
            let (worst, mean) = spread(&back[r]);
            f.back_worst = worst;
            f.back_average = mean;
        }
        Measured {
            figures,
            faces,
            places,
        }
    }

    /// The lengths for another run, where a Tolerance row is over: by
    /// Worst, each place off by `d` (and its neighbours) cut by
    /// 0.9·√(tolerance / d), held between 0.1 and 0.9 (the distance goes
    /// with the length squared); by Average, the row's lengths cut by
    /// 0.9·√(tolerance / mean). Graded again. `None` when every row is
    /// within, or nothing can shorten further.
    fn shortened(&self, field: &[f64], m: &Measured) -> Option<Vec<f64>> {
        let c = self.curvature.as_ref()?;
        let mut by: HashMap<u32, f64> = HashMap::new();
        let mut mark = |pl: u32, k: f64| {
            let x = by.entry(pl).or_insert(1.0);
            *x = x.min(k);
        };
        for (r, &t) in self.targets.iter().enumerate() {
            let Target::Tolerance(e) = t else { continue };
            if e <= 0.0 {
                continue;
            }
            let f = m.figures[r];
            let r = r as u32;
            let scale = |d: f64| (0.9 * (e / d).sqrt()).clamp(0.1, 0.9);
            match self.options.measure {
                Measure::Worst => {
                    if f.worst <= e && f.back_worst <= e {
                        continue;
                    }
                    let mut here: HashMap<u32, f64> = HashMap::new();
                    let mut put = |pl: u32, k: f64| {
                        let x = here.entry(pl).or_insert(1.0);
                        *x = x.min(k);
                    };
                    for &(row, tri, d) in &m.faces {
                        if row == r && d > e {
                            for pl in self.original_places[tri as usize] {
                                put(pl, scale(d));
                            }
                        }
                    }
                    for &(pl, row, d) in &m.places {
                        if row == r && d > e {
                            put(pl, scale(d));
                        }
                    }
                    for (&pl, &k) in &here {
                        mark(pl, k);
                        for &q in c.neighbours(pl) {
                            mark(q, k);
                        }
                    }
                }
                Measure::Average => {
                    let mean = f.average.max(f.back_average);
                    if mean <= e {
                        continue;
                    }
                    let k = scale(mean);
                    for (t, tri) in self.original_places.iter().enumerate() {
                        if self.original_row[t] == r {
                            for &pl in tri {
                                mark(pl, k);
                            }
                        }
                    }
                }
            }
        }
        let mut next = field.to_vec();
        let mut changed = false;
        for (pl, k) in by {
            let x = &mut next[pl as usize];
            if x.is_finite() {
                let y = (*x * k).max(c.shortest).min(*x);
                changed |= y < *x;
                *x = y;
            }
        }
        if !changed {
            return None;
        }
        c.grade(&mut next, |p| self.adaptive[p as usize]);
        Some(next)
    }

    /// How far over its tolerance the furthest-over Tolerance row is, by
    /// the measure: its distance over its tolerance (1 or less: within),
    /// and that distance, mm.
    fn over(&self, m: &Measured) -> Option<(f64, f64)> {
        let mut out: Option<(f64, f64)> = None;
        for (r, &t) in self.targets.iter().enumerate() {
            let Target::Tolerance(e) = t else { continue };
            if e <= 0.0 {
                continue;
            }
            let f = m.figures[r];
            let d = match self.options.measure {
                Measure::Worst => f.worst.max(f.back_worst),
                Measure::Average => f.average.max(f.back_average),
            };
            if out.is_none_or(|(o, _)| d / e > o) {
                out = Some((d / e, d));
            }
        }
        out
    }

    /// The edit: remeshed faces out, new ones in; kept faces at a split
    /// seam take the new points.
    fn finish(&self, w: &Work) -> Edit {
        let (mesh, place_of, first) = (self.mesh, &self.place_of, &self.first);
        let mut edit = Edit {
            removed: self.region.iter().map(|&f| f as u32).collect(),
            ..Edit::default()
        };
        let base = mesh.vertex_count() as u32;
        let mut out_of = vec![u32::MAX; w.pos.len()];
        for (v, out) in out_of.iter_mut().enumerate() {
            if w.around[v].is_empty() {
                continue;
            }
            *out = match w.place[v] {
                Some(pl) if w.locked[v] => first[pl as usize],
                _ => {
                    let q = w.pos[v];
                    edit.added_points.push([q.x as f32, q.y as f32, q.z as f32]);
                    base + edit.added_points.len() as u32 - 1
                }
            };
        }
        let mut on_border: HashMap<[u32; 2], Vec<(f64, u32)>> = HashMap::new();
        for (&[a, b], &parent) in &w.border {
            for v in [a, b] {
                if w.place[v as usize].is_none() && !w.around[v as usize].is_empty() {
                    let (pa, pb) = (
                        self.at(first[parent[0] as usize]),
                        self.at(first[parent[1] as usize]),
                    );
                    let t = (w.pos[v as usize] - pa).dot(pb - pa)
                        / (pb - pa).length_squared().max(1e-300);
                    let list = on_border.entry(key(parent[0], parent[1])).or_default();
                    if !list.iter().any(|&(_, x)| x == out_of[v as usize]) {
                        // Measured from the lower place.
                        let t = if parent[0] < parent[1] { t } else { 1.0 - t };
                        list.push((t, out_of[v as usize]));
                    }
                }
            }
        }
        if !on_border.is_empty() {
            for list in on_border.values_mut() {
                list.sort_by(|x, y| x.0.total_cmp(&y.0));
            }
            let new_point = |i: u32| -> DVec3 {
                if i >= base {
                    DVec3::from_array(edit.added_points[(i - base) as usize].map(f64::from))
                } else {
                    self.at(i)
                }
            };
            let mut kept_edits: Vec<(u32, Vec<Vec<u32>>)> = Vec::new();
            for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f) && self.rows[f] == KEEP) {
                let c = mesh.face(f);
                let mut corners: Vec<u32> = Vec::new();
                let mut grew = false;
                for i in 0..c.len() {
                    let (a, b) = (c[i], c[(i + 1) % c.len()]);
                    corners.push(a);
                    let (pa, pb) = (place_of[a as usize], place_of[b as usize]);
                    if let Some(list) = on_border.get(&key(pa, pb)) {
                        grew = true;
                        if pa < pb {
                            corners.extend(list.iter().map(|x| x.1));
                        } else {
                            corners.extend(list.iter().rev().map(|x| x.1));
                        }
                    }
                }
                if !grew {
                    continue;
                }
                let faces = if c.len() == 3 {
                    clip_ears(&corners, &new_point)
                } else {
                    vec![corners]
                };
                kept_edits.push((f as u32, faces));
            }
            for (f, faces) in kept_edits {
                edit.removed.push(f);
                edit.added_faces.extend(faces);
            }
        }
        for t in 0..w.tris.len() {
            if w.alive[t] {
                edit.added_faces
                    .push(w.tris[t].iter().map(|&v| out_of[v as usize]).collect());
            }
        }
        edit
    }
}

/// The largest and the mean of `d`; zeros when empty.
fn spread(d: &[f64]) -> (f64, f64) {
    if d.is_empty() {
        return (0.0, 0.0);
    }
    (
        d.iter().copied().fold(0.0, f64::max),
        d.iter().sum::<f64>() / d.len() as f64,
    )
}

impl Work {
    /// Moves `v` to `q` unless that folds one of its triangles or brings it
    /// within a fifth of its length of a neighbour (two points on one spot
    /// make an edge of no length).
    fn slide(&mut self, v: u32, q: DVec3, grid: &PointGrid) {
        let close = 0.2 * self.length[v as usize];
        // Any point near, not only a neighbour: where two sheets of a fold
        // lie on each other, their points meet on one crease (0.0.49).
        if self
            .neighbours(v)
            .into_iter()
            .chain(grid.near(q, close))
            .any(|u| {
                u != v
                    && !self.around[u as usize].is_empty()
                    && (self.pos[u as usize] - q).length() < close
            })
        {
            return;
        }
        let before: Vec<DVec3> = self.around[v as usize]
            .iter()
            .map(|&t| self.normal(self.tris[t as usize]))
            .collect();
        let here = self.pos[v as usize];
        self.pos[v as usize] = q;
        let folds = self.around[v as usize].iter().zip(&before).any(|(&t, b)| {
            let a = self.normal(self.tris[t as usize]);
            a.dot(*b) <= 0.2 * a.length() * b.length()
        });
        if folds {
            self.pos[v as usize] = here;
        }
    }
}

/// The working points by place, found through a grid, as they stood when
/// it was made.
struct PointGrid {
    size: f64,
    cells: HashMap<[i64; 3], Vec<u32>>,
}

impl PointGrid {
    fn of(w: &Work, size: f64) -> Self {
        let size = size.max(1e-6);
        let mut cells: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
        for v in 0..w.pos.len() {
            if !w.around[v].is_empty() {
                let c = (w.pos[v] / size).floor().as_i64vec3().to_array();
                cells.entry(c).or_default().push(v as u32);
            }
        }
        Self { size, cells }
    }

    /// The points in the cells round `q`, out to `radius`.
    fn near(&self, q: DVec3, radius: f64) -> Vec<u32> {
        let c = (q / self.size).floor().as_i64vec3();
        let k = shells(radius, self.size);
        let mut out = Vec::new();
        for dx in -k..=k {
            for dy in -k..=k {
                for dz in -k..=k {
                    if let Some(list) = self.cells.get(&[c.x + dx, c.y + dy, c.z + dz]) {
                        out.extend_from_slice(list);
                    }
                }
            }
        }
        out
    }
}

/// How many cells of `size` reach `radius`: at least 1, at most 8.
fn shells(radius: f64, size: f64) -> i64 {
    if radius.is_finite() && size > 0.0 {
        ((radius / size).ceil() as i64).clamp(1, 8)
    } else {
        1
    }
}

/// The median length of the live points (endless ones left out), mm: the
/// grids' cell size.
fn median_length(w: &Work) -> f64 {
    let mut l: Vec<f64> = (0..w.pos.len())
        .filter(|&v| !w.around[v].is_empty() && w.length[v].is_finite())
        .map(|v| w.length[v])
        .collect();
    if l.is_empty() {
        return 1.0;
    }
    let m = l.len() / 2;
    *l.select_nth_unstable_by(m, f64::total_cmp).1
}

/// Lets go of joined creases shorter in all than `min_length` mm.
fn drop_short_creases(w: &mut Work, min_length: f64) {
    let mut up: Vec<u32> = (0..w.pos.len() as u32).collect();
    fn top(up: &mut [u32], mut i: u32) -> u32 {
        while up[i as usize] != i {
            up[i as usize] = up[up[i as usize] as usize];
            i = up[i as usize];
        }
        i
    }
    for &[a, b] in &w.creases {
        let (ra, rb) = (top(&mut up, a), top(&mut up, b));
        if ra != rb {
            up[ra.max(rb) as usize] = ra.min(rb);
        }
    }
    let mut total: HashMap<u32, f64> = HashMap::new();
    for &[a, b] in &w.creases {
        *total.entry(top(&mut up, a)).or_default() += w.len(a, b);
    }
    let short: Vec<[u32; 2]> = w
        .creases
        .iter()
        .copied()
        .filter(|&[a, _]| total[&top(&mut up, a)] < min_length)
        .collect();
    for e in short {
        w.creases.remove(&e);
    }
}

/// Each crease point's two crease neighbours, if it has exactly two.
fn crease_pair(w: &Work, v: u32) -> Option<[u32; 2]> {
    let n: Vec<u32> = w
        .neighbours(v)
        .into_iter()
        .filter(|&u| w.creases.contains(&key(u, v)))
        .collect();
    (n.len() == 2).then(|| [n[0], n[1]])
}

/// Shortens the lengths of crease points facing another crease across a
/// gap under two of their lengths: two faces across, at least a quarter of
/// the length.
fn narrow_walls(w: &mut Work) {
    let points: Vec<(u32, DVec3)> = (0..w.pos.len() as u32)
        .filter_map(|v| {
            let [a, b] = crease_pair(w, v)?;
            let t = (w.pos[b as usize] - w.pos[a as usize]).try_normalize()?;
            Some((v, t))
        })
        .collect();
    let mut lengths: Vec<f64> = points
        .iter()
        .map(|&(v, _)| w.length[v as usize])
        .filter(|l| l.is_finite())
        .collect();
    if lengths.is_empty() {
        return;
    }
    let m = lengths.len() / 2;
    let median = *lengths.select_nth_unstable_by(m, f64::total_cmp).1;
    if median <= 0.0 {
        return;
    }
    let size = 2.0 * median;
    let cell = |p: DVec3| (p / size).floor().as_i64vec3().to_array();
    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, &(v, _)) in points.iter().enumerate() {
        grid.entry(cell(w.pos[v as usize])).or_default().push(i);
    }
    let mut shorter: Vec<(u32, f64)> = Vec::new();
    for &(v, tv) in &points {
        let p = w.pos[v as usize];
        let reach = 2.0 * w.length[v as usize];
        let c = cell(p);
        let k = shells(reach, size);
        let near = w.neighbours(v);
        let mut gap = f64::INFINITY;
        for dx in -k..=k {
            for dy in -k..=k {
                for dz in -k..=k {
                    let Some(list) = grid.get(&[c[0] + dx, c[1] + dy, c[2] + dz]) else {
                        continue;
                    };
                    for &j in list {
                        let (u, tu) = points[j];
                        if u == v || near.contains(&u) {
                            continue;
                        }
                        let d = w.pos[u as usize] - p;
                        let l = d.length();
                        if l >= reach || l >= gap || l == 0.0 {
                            continue;
                        }
                        let dir = d / l;
                        // Across the wall, not along a crease.
                        if dir.dot(tv).abs() < 0.5 && dir.dot(tu).abs() < 0.5 {
                            gap = l;
                        }
                    }
                }
            }
        }
        if gap.is_finite() {
            shorter.push((v, (gap / 2.0).max(w.floor[v as usize])));
        }
    }
    for (v, l) in shorter {
        let length = &mut w.length[v as usize];
        *length = length.min(l);
        let narrow = &mut w.narrow[v as usize];
        *narrow = narrow.min(l);
    }
}

/// The original creases, found through a grid, to slide crease points
/// along.
struct Lines {
    segments: Vec<[DVec3; 2]>,
    grid: HashMap<[i64; 3], Vec<u32>>,
    size: f64,
}

impl Lines {
    fn of(w: &Work, size: f64) -> Self {
        let size = size.max(1e-6);
        let segments: Vec<[DVec3; 2]> = w
            .creases
            .iter()
            .map(|&[a, b]| [w.pos[a as usize], w.pos[b as usize]])
            .collect();
        let mut grid: HashMap<[i64; 3], Vec<u32>> = HashMap::new();
        for (i, [a, b]) in segments.iter().enumerate() {
            let (lo, hi) = (a.min(*b), a.max(*b));
            let (lo, hi) = (
                (lo / size).floor().as_i64vec3(),
                (hi / size).floor().as_i64vec3(),
            );
            for x in lo.x..=hi.x {
                for y in lo.y..=hi.y {
                    for z in lo.z..=hi.z {
                        grid.entry([x, y, z]).or_default().push(i as u32);
                    }
                }
            }
        }
        Self {
            segments,
            grid,
            size,
        }
    }

    /// The nearest point of an original crease to `p`, in the cells out to
    /// `radius`.
    fn nearest(&self, p: DVec3, radius: f64) -> Option<DVec3> {
        let c = (p / self.size).floor().as_i64vec3();
        let k = shells(radius, self.size);
        let mut best: Option<(f64, DVec3)> = None;
        for dx in -k..=k {
            for dy in -k..=k {
                for dz in -k..=k {
                    let Some(list) = self.grid.get(&[c.x + dx, c.y + dy, c.z + dz]) else {
                        continue;
                    };
                    for &i in list {
                        let [a, b] = self.segments[i as usize];
                        let ab = b - a;
                        // Short of the ends: a point there may still stand
                        // on the very spot, and two points on one spot make
                        // an edge of no length.
                        let t =
                            ((p - a).dot(ab) / ab.length_squared().max(1e-300)).clamp(0.02, 0.98);
                        let q = a + ab * t;
                        let d = (q - p).length_squared();
                        if best.is_none_or(|(e, _)| d < e) {
                            best = Some((d, q));
                        }
                    }
                }
            }
        }
        best.map(|(_, q)| q)
    }
}

/// A kept triangle with points added along its sides, cut into triangles
/// by clipping corners that are not in line with their neighbours.
fn clip_ears(corners: &[u32], at: &dyn Fn(u32) -> DVec3) -> Vec<Vec<u32>> {
    let mut left: Vec<u32> = corners.to_vec();
    let mut out = Vec::new();
    let normal = {
        let p: Vec<DVec3> = left.iter().map(|&v| at(v)).collect();
        (0..p.len()).fold(DVec3::ZERO, |s, i| s + p[i].cross(p[(i + 1) % p.len()]))
    };
    while left.len() > 3 {
        let n = left.len();
        let best = (0..n).max_by(|&i, &j| {
            let area = |i: usize| {
                let (a, b, c) = (
                    at(left[(i + n - 1) % n]),
                    at(left[i]),
                    at(left[(i + 1) % n]),
                );
                (b - a).cross(c - b).dot(normal)
            };
            area(i).total_cmp(&area(j))
        });
        let Some(i) = best else { break };
        out.push(vec![left[(i + n - 1) % n], left[i], left[(i + 1) % n]]);
        left.remove(i);
    }
    out.push(left);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::history::History;

    /// A sphere of `radius` from a subdivided octahedron, `level` times.
    fn sphere(radius: f64, level: usize) -> RawMesh {
        let mut tris: Vec<[DVec3; 3]> = Vec::new();
        let v = [
            DVec3::X,
            DVec3::NEG_X,
            DVec3::Y,
            DVec3::NEG_Y,
            DVec3::Z,
            DVec3::NEG_Z,
        ];
        for (a, b, c) in [
            (0, 2, 4),
            (2, 1, 4),
            (1, 3, 4),
            (3, 0, 4),
            (2, 0, 5),
            (1, 2, 5),
            (3, 1, 5),
            (0, 3, 5),
        ] {
            tris.push([v[a], v[b], v[c]]);
        }
        for _ in 0..level {
            tris = tris
                .into_iter()
                .flat_map(|[a, b, c]| {
                    let (ab, bc, ca) = (
                        (a + b).normalize(),
                        (b + c).normalize(),
                        (c + a).normalize(),
                    );
                    [[a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca]]
                })
                .collect();
        }
        let mut m = RawMesh::new("sphere");
        for t in tris {
            let ids: Vec<u32> = t
                .iter()
                .map(|p| m.add_vertex((*p * radius).to_array().map(|x| x as f32)))
                .collect();
            m.add_face(&ids);
        }
        m
    }

    fn opts(feature_angle: f64, min_crease: f64) -> Options {
        Options {
            feature_angle,
            min_crease,
            ..Options::default()
        }
    }

    fn applied(mesh: &RawMesh, done: &Remeshed) -> RawMesh {
        let mut m = mesh.clone();
        History::default().apply(&mut m, done.edit.clone());
        m
    }

    /// Edges used other than twice, points at one place taken as one.
    fn open_edges(m: &RawMesh) -> usize {
        let (place, _) = m.coincident_groups();
        let mut uses: HashMap<[u32; 2], u32> = HashMap::new();
        for f in (0..m.face_count()).filter(|&f| m.is_live(f)) {
            let c = m.face(f);
            for i in 0..c.len() {
                *uses
                    .entry(key(
                        place[c[i] as usize],
                        place[c[(i + 1) % c.len()] as usize],
                    ))
                    .or_default() += 1;
            }
        }
        uses.values().filter(|&&n| n != 2).count()
    }

    #[test]
    fn a_sphere_comes_out_even_and_on_its_surface() {
        let m = sphere(5.0, 5);
        let rows = vec![0u32; m.face_count()];
        let done = remesh(&m, &[Target::Length(1.0)], &rows, opts(0.0, 0.0)).expect("remeshed");
        let f = done.rows[0];
        assert!((f.median - 1.0).abs() < 0.1, "median {}", f.median);
        // A flat face's middle sags inside the curve: (L/√3)² / 2r, about
        // 0.06 mm for edges of 4/3 mm on a 5 mm sphere.
        assert!(f.worst < 0.08, "worst {}", f.worst);
        let out = applied(&m, &done);
        assert_eq!(open_edges(&out), 0);
        for v in out.packed_points() {
            let r = DVec3::from_array(out.positions()[v as usize].map(f64::from)).length();
            assert!((r - 5.0).abs() < 0.05, "radius {r}");
        }
    }

    #[test]
    fn kept_faces_stay_and_the_seam_closes() {
        let m = sphere(5.0, 5);
        let p = m.positions();
        // The top half is kept.
        let rows: Vec<u32> = (0..m.face_count())
            .map(|f| {
                let top = m.face(f).iter().all(|&v| p[v as usize][2] >= 0.0);
                if top { KEEP } else { 0 }
            })
            .collect();
        let done = remesh(&m, &[Target::Length(0.6)], &rows, opts(0.0, 0.0)).expect("remeshed");
        let out = applied(&m, &done);
        assert_eq!(open_edges(&out), 0);
        for (f, &r) in rows.iter().enumerate() {
            if r == KEEP && out.is_live(f) {
                for &v in m.face(f) {
                    assert_eq!(out.positions()[v as usize], p[v as usize]);
                }
            }
        }
        // Every point of the kept half is still where it was.
        let kept: HashSet<[u32; 3]> = (0..m.face_count())
            .filter(|&f| rows[f] == KEEP)
            .flat_map(|f| m.face(f).iter().map(|&v| p[v as usize].map(f32::to_bits)))
            .collect();
        let now: HashSet<[u32; 3]> = out
            .packed_points()
            .iter()
            .map(|&v| out.positions()[v as usize].map(f32::to_bits))
            .collect();
        assert!(kept.is_subset(&now));
    }

    #[test]
    fn a_cubes_edges_stay_sharp_with_a_feature_angle() {
        let m = forge_mesh::test_meshes::quad_box(10.0);
        let rows = vec![0u32; m.face_count()];
        let done = remesh(&m, &[Target::Length(1.0)], &rows, opts(30.0, 0.0)).expect("remeshed");
        let out = applied(&m, &done);
        assert_eq!(open_edges(&out), 0);
        // Points along the box's edges lie on the new surface.
        let tris = out.triangles();
        let bvh = TriangleBvh::build(out.positions(), &tris);
        let (lo, hi) = m.bounds().expect("a box");
        let (lo, hi) = (
            DVec3::from_array(lo.map(f64::from)),
            DVec3::from_array(hi.map(f64::from)),
        );
        for i in 0..=20 {
            let s = f64::from(i) / 20.0;
            let p = DVec3::new(lo.x + s * (hi.x - lo.x), hi.y, hi.z);
            let d = bvh
                .nearest(out.positions(), &tris, p, 1.0)
                .map_or(1.0, |n| n.distance);
            assert!(d < 1e-4, "{d} off at {p}");
        }
        assert!(done.rows[0].faces > 500);
    }

    #[test]
    fn the_estimate_counts_faces_of_the_length() {
        let m = sphere(5.0, 4);
        let rows = vec![0u32; m.face_count()];
        let e = estimate(&m, &[Target::Length(1.0)], &rows, Options::default()) as f64;
        // About 4π·25 / 0.433 = 725.
        assert!((e - 725.0).abs() < 60.0, "{e}");
        // A row with no length counts nothing (it was counted as endless).
        assert_eq!(
            estimate(&m, &[Target::Length(0.0)], &rows, Options::default()),
            0
        );
        assert_eq!(
            remesh(
                &m,
                &[Target::Length(1.0)],
                &vec![KEEP; m.face_count()],
                opts(0.0, 0.0)
            )
            .err(),
            Some("Nothing To Remesh: Every Row Is Keep")
        );
    }

    /// A box from `lo` to `hi` of six quads facing out.
    fn bar(lo: [f32; 3], hi: [f32; 3]) -> RawMesh {
        let mut m = RawMesh::new("bar");
        for z in [lo[2], hi[2]] {
            for (x, y) in [
                (lo[0], lo[1]),
                (hi[0], lo[1]),
                (hi[0], hi[1]),
                (lo[0], hi[1]),
            ] {
                m.add_vertex([x, y, z]);
            }
        }
        for f in [
            [0, 3, 2, 1],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ] {
            m.add_face(&f);
        }
        m
    }

    #[test]
    fn rim_points_spread_evenly() {
        let m = forge_mesh::test_meshes::quad_box(10.0);
        let rows = vec![0u32; m.face_count()];
        let done = remesh(&m, &[Target::Length(1.0)], &rows, opts(30.0, 0.0)).expect("remeshed");
        let out = applied(&m, &done);
        // Points along the top front rim, y = -5, z = 10.
        let mut xs: Vec<f32> = out
            .packed_points()
            .iter()
            .map(|&v| out.positions()[v as usize])
            .filter(|q| (q[1] + 5.0).abs() < 1e-4 && (q[2] - 10.0).abs() < 1e-4)
            .map(|q| q[0])
            .collect();
        xs.sort_by(f32::total_cmp);
        xs.dedup();
        let gaps: Vec<f32> = xs.windows(2).map(|g| g[1] - g[0]).collect();
        let (lo, hi) = gaps
            .iter()
            .fold((f32::MAX, 0.0f32), |(l, h), &g| (l.min(g), h.max(g)));
        assert!(gaps.len() >= 7, "{xs:?}");
        assert!(hi < 1.6 * lo, "gaps {lo} to {hi}");
    }

    #[test]
    fn a_speck_shorter_than_the_minimum_is_not_held() {
        // A flat sheet of 0.5 mm squares with one point raised to a peak.
        let mut m = RawMesh::new("speck");
        let n = 20;
        for j in 0..=n {
            for i in 0..=n {
                let z = if i == n / 2 && j == n / 2 { 0.6 } else { 0.0 };
                m.add_vertex([i as f32 * 0.5, j as f32 * 0.5, z]);
            }
        }
        let id = |i: usize, j: usize| (j * (n + 1) + i) as u32;
        for j in 0..n {
            for i in 0..n {
                m.add_face(&[id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
                m.add_face(&[id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        let rows = vec![0u32; m.face_count()];
        let top = |min_crease: f64| {
            let done = remesh(&m, &[Target::Length(1.0)], &rows, opts(30.0, min_crease))
                .expect("remeshed");
            let out = applied(&m, &done);
            out.packed_points()
                .iter()
                .map(|&v| out.positions()[v as usize][2])
                .fold(0.0f32, f32::max)
        };
        // Held, the peak stays; let go, it is remeshed like the rest.
        assert!((top(0.0) - 0.6).abs() < 1e-6);
        assert!(top(10.0) < 0.6);
    }

    #[test]
    fn a_narrow_wall_gets_two_faces_across() {
        // A bar 0.6 mm square: each long side is a wall between two rims.
        let m = bar([0.0, 0.0, 0.0], [10.0, 0.6, 0.6]);
        let rows = vec![0u32; m.face_count()];
        let done = remesh(&m, &[Target::Length(1.0)], &rows, opts(30.0, 0.0)).expect("remeshed");
        let out = applied(&m, &done);
        assert_eq!(open_edges(&out), 0);
        // The top's edges come out near half its width, not the 1 mm asked.
        let p = out.positions();
        let mut lengths: Vec<f32> = (0..out.face_count())
            .filter(|&f| out.is_live(f))
            .flat_map(|f| {
                let c = out.face(f);
                (0..c.len()).map(move |i| (c[i], c[(i + 1) % c.len()]))
            })
            .filter(|&(a, b)| p[a as usize][2] > 0.5999 && p[b as usize][2] > 0.5999)
            .map(|(a, b)| {
                let (a, b) = (p[a as usize], p[b as usize]);
                ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
            })
            .collect();
        lengths.sort_by(f32::total_cmp);
        let median = lengths[lengths.len() / 2];
        assert!(median < 0.5, "median {median} across the top");
    }

    #[test]
    fn an_unrepaired_mesh_is_counted() {
        let mut m = bar([0.0; 3], [10.0, 10.0, 10.0]);
        m.set_removed(1, true);
        let rows = vec![0u32; m.face_count()];
        let done = remesh(&m, &[Target::Length(2.0)], &rows, opts(0.0, 0.0)).expect("remeshed");
        assert_eq!(done.open_edges, 4);
    }

    #[test]
    fn a_narrow_hold_stays_on_its_crease() {
        // A square of two triangles, its bottom edge 0–1 a crease held to
        // 0.1 mm by a narrow wall.
        let mut w = Work {
            pos: Vec::new(),
            place: Vec::new(),
            locked: Vec::new(),
            length: Vec::new(),
            narrow: Vec::new(),
            floor: Vec::new(),
            tris: Vec::new(),
            row: Vec::new(),
            alive: Vec::new(),
            around: Vec::new(),
            creases: HashSet::new(),
            border: HashMap::new(),
        };
        for (x, y) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
            w.add_point(DVec3::new(x, y, 0.0), 1.0, false);
        }
        w.add_tri([0, 1, 2], 0);
        w.add_tri([0, 2, 3], 0);
        w.creases.insert(key(0, 1));
        w.narrow[0] = 0.1;
        w.narrow[1] = 0.1;
        // Off the crease: the diagonal's middle takes no hold.
        w.split(0, 2);
        assert!(w.narrow[4].is_infinite());
        // Along it: the middle keeps the hold.
        w.split(0, 1);
        assert_eq!(w.narrow[5], 0.1);
    }

    #[test]
    fn a_tolerance_row_comes_within_it() {
        let m = sphere(5.0, 5);
        let rows = vec![0u32; m.face_count()];
        let done = remesh(&m, &[Target::Tolerance(0.01)], &rows, opts(0.0, 0.0)).expect("remeshed");
        let f = done.rows[0];
        eprintln!("{f:?}, passes {}", done.passes);
        assert!(f.worst <= 0.01 && f.back_worst <= 0.01, "{f:?}");
        assert!(done.over.is_none() && done.passes <= 1 + FIX_PASSES);
        assert_eq!(open_edges(&applied(&m, &done)), 0);
        // Fewer faces than the input's 8,192 at that distance.
        assert!(f.faces < m.face_count(), "{f:?}");
    }

    #[test]
    fn a_bump_gets_smaller_faces_than_the_flat() {
        // A sheet of 0.1 mm squares, 10 mm across, with a bump of radius 1.
        let mut m = RawMesh::new("bump");
        let n = 100;
        for j in 0..=n {
            for i in 0..=n {
                let (x, y) = (i as f64 * 0.1 - 5.0, j as f64 * 0.1 - 5.0);
                let r2 = x * x + y * y;
                let z = if r2 < 1.0 {
                    0.5 * (1.0 - r2).powi(2)
                } else {
                    0.0
                };
                m.add_vertex([x as f32, y as f32, z as f32]);
            }
        }
        let id = |i: usize, j: usize| (j * (n + 1) + i) as u32;
        for j in 0..n {
            for i in 0..n {
                m.add_face(&[id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
                m.add_face(&[id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        let rows = vec![0u32; m.face_count()];
        let options = Options {
            bounds: Bounds {
                shortest: 0.05,
                longest: 2.0,
            },
            ..Options::default()
        };
        let done = remesh(&m, &[Target::Tolerance(0.005)], &rows, options).expect("remeshed");
        let out = applied(&m, &done);
        let p = out.positions();
        // Mean edge on the bump against away from it.
        let (mut bump, mut flat) = ((0.0, 0), (0.0, 0));
        for f in (0..out.face_count()).filter(|&f| out.is_live(f)) {
            let c = out.face(f);
            for i in 0..c.len() {
                let (a, b) = (p[c[i] as usize], p[c[(i + 1) % c.len()] as usize]);
                let l =
                    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
                let r = (a[0] * a[0] + a[1] * a[1]).sqrt();
                if r < 0.8 {
                    bump = (bump.0 + l, bump.1 + 1);
                } else if r > 2.5 && a[0].abs() < 4.0 && a[1].abs() < 4.0 {
                    flat = (flat.0 + l, flat.1 + 1);
                }
            }
        }
        let (bump, flat) = (bump.0 / bump.1 as f32, flat.0 / flat.1 as f32);
        assert!(bump * 3.0 < flat, "bump {bump}, flat {flat}");
    }

    #[test]
    fn a_count_row_lands_near_its_count() {
        let m = sphere(5.0, 5);
        let rows = vec![0u32; m.face_count()];
        let done = remesh(&m, &[Target::Count(2000)], &rows, opts(0.0, 0.0)).expect("remeshed");
        let f = done.rows[0];
        assert!((f.faces as f64 - 2000.0).abs() < 300.0, "{f:?}");
        assert!(f.tolerance > 0.0);
        assert_eq!(done.passes, 1);
    }

    #[test]
    fn lost_detail_is_measured_from_the_original() {
        // The speck's peak, let go, is remeshed away: the new faces lie on
        // the original, but the peak lies off the new surface.
        let mut m = RawMesh::new("speck");
        let n = 20;
        for j in 0..=n {
            for i in 0..=n {
                let z = if i == n / 2 && j == n / 2 { 0.6 } else { 0.0 };
                m.add_vertex([i as f32 * 0.5, j as f32 * 0.5, z]);
            }
        }
        let id = |i: usize, j: usize| (j * (n + 1) + i) as u32;
        for j in 0..n {
            for i in 0..n {
                m.add_face(&[id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
                m.add_face(&[id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
            }
        }
        let rows = vec![0u32; m.face_count()];
        let done = remesh(&m, &[Target::Length(2.0)], &rows, opts(30.0, 10.0)).expect("remeshed");
        let f = done.rows[0];
        assert!(f.back_worst > 0.1 && f.back_worst > 2.0 * f.worst, "{f:?}");
    }
}
