//! MeshForge — sampled surface distances | v1.0.0 | Thursday 31 December 2026
use anyhow::{Context, Result, ensure};
use forge_geom::{
    DVec3,
    bvh::{Nearest, TriangleBvh},
};
use forge_mesh::raw::RawMesh;
#[derive(Debug, PartialEq)]
pub(super) struct Stats {
    pub max: f64,
    pub mean: f64,
}
/// IDs refer to the original polygon, even when a sibling fan triangle was degenerate.
#[derive(Clone, Copy, Debug)]
pub(super) struct Peak {
    pub face: usize,
    pub triangle: [u32; 3],
    pub sample: DVec3,
    pub hit: Nearest,
}
#[derive(Default)]
pub(super) struct Peaks {
    pub area: Option<Peak>,
    pub vertex: Option<Peak>,
}
impl Peaks {
    pub fn best(&self) -> Result<Peak> {
        let a = self.area.context("missing area peak")?;
        let v = self.vertex.context("missing vertex peak")?;
        Ok(if v.hit.distance > a.hit.distance {
            v
        } else {
            a
        })
    }
}

fn update(best: &mut Option<Peak>, candidate: Peak) {
    if best.is_none_or(|b| candidate.hit.distance > b.hit.distance) {
        *best = Some(candidate);
    }
}
pub(super) struct Surface<'a> {
    faces: Vec<usize>,
    p: &'a [[f32; 3]],
    indices: Vec<u32>,
    bvh: TriangleBvh,
}
fn point(p: &[[f32; 3]], i: u32) -> DVec3 {
    DVec3::from_array(p[i as usize].map(f64::from))
}
fn area(p: &[[f32; 3]], f: &[u32]) -> f64 {
    let a = point(p, f[0]);
    (point(p, f[1]) - a).cross(point(p, f[2]) - a).length()
}
impl<'a> Surface<'a> {
    // The polygon boundary excludes any internal triangulation diagonal.
    pub fn boundary_distance(&self, mesh: &RawMesh, peak: Peak) -> f64 {
        let f = mesh.face(peak.face);
        f.iter()
            .zip(f.iter().cycle().skip(1))
            .map(|(&a, &b)| {
                super::segment_distance(peak.sample, point(self.p, a), point(self.p, b))
            })
            .fold(f64::INFINITY, f64::min)
    }

    pub fn new(mesh: &'a RawMesh) -> Result<Self> {
        Self::filtered(mesh, |_| true)
    }

    // Retain original face IDs for leave-one-patch-out queries.
    pub fn filtered(mesh: &'a RawMesh, keep: impl Fn(usize) -> bool) -> Result<Self> {
        let p = mesh.positions();
        ensure!(
            p.iter().flatten().all(|x| x.is_finite()),
            "nonfinite coordinate"
        );
        let mut indices = Vec::new();
        let mut faces = Vec::new();
        for id in (0..mesh.face_count()).filter(|&i| mesh.is_live(i) && keep(i)) {
            let corners = mesh.face(id);
            for pair in corners[1..].windows(2) {
                let f = &[corners[0], pair[0], pair[1]];
                ensure!(
                    f.iter().all(|&i| (i as usize) < p.len()),
                    "bad corner index"
                );
                if area(p, f) > 0. {
                    faces.push(id);
                    indices.extend_from_slice(f)
                }
            }
        }
        ensure!(!indices.is_empty(), "no positive-area triangles");
        let bvh = TriangleBvh::build(p, &indices);
        Ok(Self {
            p,
            indices,
            bvh,
            faces,
        })
    }
    pub fn to(&self, target: &Surface<'_>, samples: usize) -> Result<Stats> {
        self.measure(target, samples, None)
    }

    pub fn nearest(&self, q: DVec3) -> Result<Nearest> {
        let hit = self
            .bvh
            .nearest(self.p, &self.indices, q, f64::INFINITY)
            .context("nearest surface query missed")?;
        ensure!(hit.distance.is_finite(), "invalid distance");
        Ok(hit)
    }

    pub fn face_id(&self, t: u32) -> usize {
        self.faces[t as usize]
    }

    pub fn measure(
        &self,
        target: &Surface<'_>,
        samples: usize,
        mut peaks: Option<&mut Peaks>,
    ) -> Result<Stats> {
        ensure!(samples > 0, "zero samples");
        // Stratify cumulative area, then sample uniformly within the selected triangle.
        // Fixed SplitMix64 stream independent of platform and test order.
        let mut seed = 0u64;
        let mut uniform = || {
            seed = seed.wrapping_add(0x9e3779b97f4a7c15);
            let mut x = seed;
            x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
            x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
            ((x ^ (x >> 31)) >> 11) as f64 / (1u64 << 53) as f64
        };
        let total: f64 = self
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .map(|f| area(self.p, f))
            .sum();
        let mut end = 0.;
        let mut max = 0f64;
        let mut sum = 0.;
        let mut k = 0;
        for (t, f) in self.indices.as_chunks::<3>().0.iter().enumerate() {
            end += area(self.p, f);
            while k < samples && (k as f64 + 0.5) * total / (samples as f64) <= end {
                let u = uniform().sqrt();
                let v = uniform();
                let [a, b, c] = [0, 1, 2].map(|j| point(self.p, f[j]));
                let sample = a * (1. - u) + b * (u * (1. - v)) + c * (u * v);
                let hit = target.nearest(sample)?;
                let d = hit.distance;
                if let Some(p) = peaks.as_deref_mut() {
                    update(
                        &mut p.area,
                        Peak {
                            face: self.faces[t],
                            triangle: *f,
                            sample,
                            hit,
                        },
                    );
                }
                sum += d;
                max = max.max(d);
                k += 1;
            }
        }
        ensure!(k == samples, "incomplete sample");
        // STL repeats vertices at each incident face. Visit each position once for
        // maxima only, so local tessellation density cannot bias the area mean.
        let mut vertices = self.indices.clone();
        vertices.sort_unstable_by_key(|&i| self.p[i as usize].map(f32::to_bits));
        vertices.dedup_by_key(|i| self.p[*i as usize].map(f32::to_bits));
        for i in vertices {
            let sample = point(self.p, i);
            let hit = target.nearest(sample)?;
            if let Some(p) = peaks.as_deref_mut()
                && p.vertex.is_none_or(|v| hit.distance > v.hit.distance)
            {
                // Resolve the representative incident face only once, after the scan.
                p.vertex = Some(Peak {
                    face: 0,
                    triangle: [i; 3],
                    sample,
                    hit,
                });
            }
            max = max.max(hit.distance);
        }
        if let Some(v) = peaks.and_then(|p| p.vertex.as_mut()) {
            let t = self
                .indices
                .iter()
                .position(|&id| id == v.triangle[0])
                .context("missing vertex")?
                / 3;
            v.face = self.faces[t];
            v.triangle = self.indices.as_chunks::<3>().0[t];
        }
        Ok(Stats {
            max,
            mean: sum / samples as f64,
        })
    }
}

impl Surface<'_> {
    /// Bound the directed maximum independently of sample density. Distance
    /// to a surface is 1-Lipschitz. From each corner the entire subtriangle
    /// lies within the longer incident edge. Bisect the longest edge until
    /// no subtriangle can improve the measured maximum by more than tol.
    pub fn refine(&self, target: &Surface<'_>, mut best: Peak, tol: f64) -> Result<Peak> {
        ensure!(tol.is_finite() && tol > 0., "invalid refinement tolerance");
        let mut distances = vec![f64::NAN; self.p.len()];
        let mut stack = Vec::new();
        for (t, &tri) in self.indices.as_chunks::<3>().0.iter().enumerate() {
            let xyz = tri.map(|i| point(self.p, i));
            for (&id, &q) in tri.iter().zip(&xyz) {
                let d = &mut distances[id as usize];
                if d.is_nan() {
                    *d = target.nearest(q)?.distance;
                }
            }
            stack.push((xyz, tri.map(|i| distances[i as usize])));
            while let Some((v, d)) = stack.pop() {
                let lengths = [0, 1, 2].map(|i| v[i].distance(v[(i + 1) % 3]));
                if (0..3)
                    .any(|i| d[i] + lengths[i].max(lengths[(i + 2) % 3]) <= best.hit.distance + tol)
                {
                    continue;
                }
                let mut a = 0;
                for i in 1..3 {
                    if lengths[i] > lengths[a] {
                        a = i;
                    }
                }
                let b = (a + 1) % 3;
                let mid = (v[a] + v[b]) * 0.5;
                ensure!(
                    mid != v[a] && mid != v[b],
                    "refinement exhausted floating point precision"
                );
                let hit = target.nearest(mid)?;
                if hit.distance > best.hit.distance {
                    best = Peak {
                        face: self.faces[t],
                        triangle: tri,
                        sample: mid,
                        hit,
                    };
                }
                for i in [a, b] {
                    let mut child = v;
                    child[i] = mid;
                    let mut ds = d;
                    ds[i] = hit.distance;
                    stack.push((child, ds));
                }
            }
        }
        Ok(best)
    }
}
