//! MeshForge — local thin-wall refinement | v1.0.0 | Thursday 31 December 2026
//!
//! Bisect marked lattice edges in a common order in every incident tetrahedron.
//! Neighbours see the same face triangulation, even where only one edge splits.
//! Coordinates below are integer half-steps. Unaffected edges use the usual
//! dual contourer. Transition rings share its original vertices.

use super::{OFF_END, Surface, TetKey, corners, in_ring, round_edge, tet_point};
use crate::convert::{Field, field};
use crate::grid::Grid;
use forge_geom::{DVec3, bvh::TriangleBvh};
use forge_mesh::raw::RawMesh;
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// Supply forge_analyse::thickness::thickness_at from the application layer.
/// Both crates depend only on mesh and geometry.
pub type Measure = fn(&[[f32; 3]], &[u32], &TriangleBvh, DVec3, DVec3) -> Option<(f64, DVec3)>;

#[derive(Debug)]
/// Wall warnings and the surface reconstructed from the same source.
pub struct Report {
    /// Original live face IDs and their smallest detected wall widths in mm.
    pub thin_faces: BTreeMap<u32, f64>,
    /// Number of coarse cells selected for midpoint sampling.
    pub refined_cells: usize,
    /// No surface can remain when every wall falls between samples.
    pub mesh: Option<RawMesh>,
}

type P = [i64; 3];
type Edge = [P; 2];
type Tet = [P; 4];
type Ring = Vec<(usize, Edge)>;
fn twice(p: P) -> P {
    p.map(|x| x * 2)
}
fn coarse(p: P) -> bool {
    p.iter().all(|x| x % 2 == 0)
}
fn half(p: P) -> P {
    p.map(|x| x / 2)
}
fn mid(a: P, b: P) -> P {
    [0, 1, 2].map(|i| (a[i] + b[i]) / 2)
}
fn edge(a: P, b: P) -> Edge {
    [a.min(b), a.max(b)]
}
fn vector(a: P, b: P) -> DVec3 {
    DVec3::from_array([0, 1, 2].map(|k| (b[k] - a[k]) as f64))
}
const LIMIT: &str = "Thin-wall refinement too large. Increase voxel size.";

/// Measure both directions to tolerate globally reversed scans. Reject rays
/// across air using the winding at the chord midpoint. This is a sampled
/// warning, not a guarantee for walls below the refined spacing.
pub fn remesh(mesh: &RawMesh, voxel: f64, measure: Measure) -> Result<Report, &'static str> {
    run(mesh, voxel, measure, None)
}

/// Immutable diagnostic views. The optional baseline uses the same field
/// without refinement. Pass zero precedes relaxation. IDs below coarse_vertices
/// are original dual vertices, the remainder are local additions.
pub enum Stage<'a> {
    /// Fully relaxed, uniform extraction. The grid may have no surface.
    Uniform(Result<&'a RawMesh, &'static str>),
    /// Face indices stay fixed across these snapshots.
    Adaptive {
        /// Completed relaxation passes.
        pass: usize,
        /// First vertex index reserved for refined vertices.
        coarse_vertices: usize,
        /// Current surface before any further relaxation.
        mesh: &'a RawMesh,
    },
}

/// Run a single conversion with an extra uniform extraction for comparison.
pub fn remesh_traced(
    mesh: &RawMesh,
    voxel: f64,
    measure: Measure,
    mut observe: impl FnMut(Stage<'_>),
) -> Result<Report, &'static str> {
    run(mesh, voxel, measure, Some(&mut observe))
}

fn run(
    mesh: &RawMesh,
    voxel: f64,
    measure: Measure,
    mut observe: Option<&mut dyn FnMut(Stage<'_>)>,
) -> Result<Report, &'static str> {
    let f = field(mesh, voxel)?;
    let points = mesh.positions();
    let mut thin_faces = BTreeMap::new();
    let mut cells = BTreeSet::new();
    for (id, tri) in mesh.display_triangles() {
        let [a, b, c] = tri.map(|i| DVec3::from_array(points[i as usize].map(f64::from)));
        let Some(normal) = (b - a).cross(c - a).try_normalize() else {
            continue;
        };
        let n = (a.distance(b).max(a.distance(c)).max(b.distance(c)) / voxel)
            .ceil()
            .max(1.) as usize;
        if n > 4096 {
            return Err(LIMIT);
        }
        let u = (b - a) / n as f64;
        let v = (c - a) / n as f64;
        for i in 0..n {
            for j in 0..n - i {
                let base = a + u * i as f64 + v * j as f64;
                for k in 1..=if i + j + 1 < n { 2 } else { 1 } {
                    let p = base + (u + v) * (k as f64 / 3.);
                    for dir in [normal, -normal] {
                        let Some((d, q)) = measure(points, &f.triangles, &f.bvh, p, dir) else {
                            continue;
                        };
                        if d <= 0.
                            || d >= voxel
                            || !f.winding.inside_either_orientation((p + q) * 0.5)
                        {
                            continue;
                        }
                        thin_faces
                            .entry(id as u32)
                            .and_modify(|x: &mut f64| *x = x.min(d))
                            .or_insert(d);
                        for point in [p, q] {
                            cells.insert(f.grid.sample_below(point));
                        }
                        if cells.len() > 250_000 {
                            return Err(LIMIT);
                        }
                    }
                }
            }
        }
    }
    let refined_cells = cells.len();
    let local = if cells.is_empty() {
        None
    } else {
        Some(Local::build(&f, points, cells)?)
    };
    let grid = f.grid;
    drop((f.triangles, f.bvh, f.winding));
    if let Some(callback) = &mut observe {
        callback(Stage::Uniform(
            super::surface(&grid).as_ref().map_err(|e| *e),
        ));
    }
    let mesh = super::extract(&grid, local, &mut |pass, coarse_vertices, mesh| {
        if let Some(callback) = &mut observe {
            callback(Stage::Adaptive {
                pass,
                coarse_vertices,
                mesh,
            });
        }
    })?;
    Ok(Report {
        thin_faces,
        refined_cells,
        mesh,
    })
}

pub(super) struct Local {
    split: HashMap<P, f64>,
    parents: BTreeSet<TetKey>,
    rings: BTreeMap<Edge, Ring>,
    vertices: Vec<DVec3>,
    centres: Vec<DVec3>,
}

impl Local {
    fn value(&self, g: &Grid, p: P) -> f64 {
        if coarse(p) {
            f64::from(g.value(half(p)))
        } else {
            self.split[&p]
        }
    }
    pub(super) fn handles(&self, a: P, b: P) -> bool {
        self.split.contains_key(&mid(twice(a), twice(b)))
            || self.rings.contains_key(&[twice(a), twice(b)])
    }
    fn build(f: &Field, points: &[[f32; 3]], cells: BTreeSet<P>) -> Result<Self, &'static str> {
        let mut s = Self {
            split: HashMap::new(),
            parents: BTreeSet::new(),
            rings: BTreeMap::new(),
            vertices: Vec::new(),
            centres: Vec::new(),
        };
        let g = &f.grid;
        for cell in cells {
            // Each non-corner of the 3x3x3 stencil is the midpoint of
            // exactly one ascending Freudenthal edge.
            for i in 0..27 {
                let offset = [i % 3, (i / 3) % 3, i / 9];
                let m = [0, 1, 2].map(|k| 2 * cell[k] + offset[k]);
                if coarse(m) || s.split.contains_key(&m) {
                    continue;
                }
                let p = g.position(m) * 0.5;
                let d = f
                    .bvh
                    .nearest(points, &f.triangles, p, g.band())
                    .map_or(g.band(), |h| h.distance);
                let d = if f.winding.inside_either_orientation(p) {
                    -d
                } else {
                    d
                };
                s.split.insert(m, d);
                let bits = (0..3).fold(0, |v, k| v | (((m[k] & 1) as u8) << k));
                let key = (m.map(|x| x.div_euclid(2)), bits);
                s.parents
                    .extend(round_edge(key).into_iter().map(|(t, _)| t));
                if s.parents.len() > 1_000_000 {
                    return Err(LIMIT);
                }
            }
        }
        for t in s.parents.iter().copied().collect::<Vec<_>>() {
            let original = corners(t).map(twice);
            let mut children = vec![original];
            // Longest edges first. Ties use the same lexicographic order on both sides.
            for span in (1..4).rev() {
                for i in 0..4 - span {
                    let (a, b) = (original[i], original[i + span]);
                    let m = mid(a, b);
                    if !s.split.contains_key(&m) {
                        continue;
                    }
                    for j in 0..children.len() {
                        let mut next = children[j];
                        if next.contains(&a) && next.contains(&b) {
                            children[j][i] = m;
                            next[i + span] = m;
                            children.push(next);
                        }
                    }
                }
            }
            for child in children {
                s.add_child(g, child)?;
            }
        }
        Ok(s)
    }

    fn add_child(&mut self, g: &Grid, t: Tet) -> Result<(), &'static str> {
        let v = t.map(|p| self.value(g, p));
        let id = self.vertices.len();
        let mut sum = DVec3::ZERO;
        let mut count = 0;
        for i in 0..4 {
            for j in i + 1..4 {
                if (v[i] < 0.) == (v[j] < 0.) {
                    continue;
                }
                let mut rest = [t[0]; 2];
                let mut k = 0;
                for (idx, p) in t.iter().enumerate() {
                    if idx != i && idx != j {
                        rest[k] = *p;
                        k += 1;
                    }
                }
                let frac = (v[i] / (v[i] - v[j])).clamp(OFF_END, 1. - OFF_END);
                sum += g.position(t[i]).lerp(g.position(t[j]), frac) * 0.5;
                count += 1;
                self.rings
                    .entry(edge(t[i], t[j]))
                    .or_default()
                    .push((id, rest));
            }
        }
        if count > 0 {
            // Use the contourer's interior crossing centroid on irregular tetrahedra.
            self.vertices.push(sum / count as f64);
            // t uses half steps. Its barycentre is strictly internal even
            // when its surface intersections bunch up along one edge.
            self.centres
                .push(t.into_iter().map(|p| g.position(p)).sum::<DVec3>() / 8.);
            if self.vertices.len() > 2_000_000 {
                return Err(LIMIT);
            }
        }
        Ok(())
    }

    pub(super) fn finish(mut self, g: &Grid, s: &mut Surface) -> Result<Vec<DVec3>, &'static str> {
        // Complete the transition rings with untouched coarse tetrahedra.
        let fine = self.vertices.len();
        for (&[a, b], ring) in &mut self.rings {
            if !coarse(a) || !coarse(b) {
                continue;
            }
            let (u, v) = (half(a), half(b));
            let bits = (0..3).fold(0, |m, k| m | (((v[k] - u[k]) as u8) << k));
            for (t, rest) in round_edge((u, bits)) {
                if self.parents.contains(&t) {
                    continue;
                }
                let id = if let Some(&id) = s.points.get(&t) {
                    id
                } else {
                    s.add_point(t, tet_point(g, t).ok_or("Missing transition vertex.")?)
                };
                ring.push((fine + id as usize, rest.map(twice)));
            }
        }
        let base = s.mesh.vertex_count();
        if base + fine >= u32::MAX as usize {
            return Err(LIMIT);
        }
        for p in self.vertices.drain(..) {
            s.mesh.add_vertex(p.as_vec3().to_array());
            s.around.push(Vec::new());
        }
        for ([a, b], parts) in std::mem::take(&mut self.rings) {
            let n = parts.len();
            let ring = in_ring(parts);
            if n < 3 || ring.len() != n || !ring[n - 1].1.contains(&ring[0].1[0]) {
                return Err("Incomplete thin-wall transition.");
            }
            let ids = ring
                .iter()
                .map(|&(id, _)| {
                    if id < fine {
                        (base + id) as u32
                    } else {
                        (id - fine) as u32
                    }
                })
                .collect();
            let centres: Vec<_> = ring
                .iter()
                .map(|&(_, [c, d])| (vector(a, b) + vector(a, c) + vector(a, d)) * 0.25)
                .collect();
            let out = if self.value(g, a) < 0. {
                vector(a, b)
            } else {
                vector(b, a)
            };
            s.polygon(ids, &centres, out)?;
        }
        Ok(self.centres)
    }
}
