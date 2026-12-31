//! MeshForge — Screened Poisson reconstruction | v1.0.0 | Thursday 31 December 2026
//!
//! Uniform-grid discretization of the screened gradient fit. The unknown is
//! the offset from +0.5 (exterior). Minimize the squared differences between
//! forward differences and the splatted oriented field, plus squared values
//! of the trilinear interpolant at the original samples. Padding fixes the
//! exterior and makes the linear system positive definite.

use crate::{
    extract,
    grid::{BRICK, BRICK_SAMPLES, Grid},
};
use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;

const TOO_BIG: &str = "Poisson Grid Too Large · Increase Cell Size";
const MAX_NODES: usize = 2_097_152;
const MAX_POINTS: usize = 2_000_000;

struct Sample {
    base: usize,
    weights: [f64; 8],
    strength: f64,
}

struct System {
    dims: [usize; 3],
    offsets: [usize; 8],
    samples: Vec<Sample>,
    diag: Vec<f64>,
    rhs: Vec<f64>,
}

impl System {
    fn build(mesh: &RawMesh, h: f64, base: [i64; 3], dims: [usize; 3]) -> Self {
        let [nx, ny, nz] = dims;
        let plane = nx * ny;
        let count = plane * nz;
        let offsets =
            std::array::from_fn(|k: usize| (k & 1) + ((k >> 1) & 1) * nx + (k >> 2) * plane);
        let mut samples = Vec::with_capacity(mesh.vertex_count());
        let mut field = vec![DVec3::ZERO; count];
        let mut mass = vec![0.; count];
        for (point, normal) in mesh.positions().iter().zip(mesh.point_normals()) {
            let p = DVec3::from_array(point.map(f64::from)) / h;
            let [x, y, z] = std::array::from_fn(|k| (p[k].floor() as i64 - base[k]) as usize);
            let i = x + y * nx + z * plane;
            let t = p - p.floor();
            let n = DVec3::from_array(normal.map(f64::from));
            let weights = std::array::from_fn(|k: usize| {
                let mut w = 1.;
                for a in 0..3 {
                    w *= if k & (1 << a) == 0 { 1. - t[a] } else { t[a] };
                }
                let j = i + offsets[k];
                field[j] += n * w;
                mass[j] += w;
                w
            });
            samples.push(Sample {
                base: i,
                weights,
                strength: 0.,
            });
        }
        // Normalize dense patches without amplifying nearly empty cells.
        for (v, &m) in field.iter_mut().zip(&mass) {
            *v /= m.max(1.);
        }
        let mut diag = vec![6.; count];
        let mut rhs = vec![0.; count];
        for z in 1..nz - 1 {
            for y in 1..ny - 1 {
                let row = z * plane + y * nx;
                for i in row + 1..row + nx - 1 {
                    rhs[i] = 0.5
                        * (field[i - 1].x - field[i + 1].x + field[i - nx].y - field[i + nx].y
                            + field[i - plane].z
                            - field[i + plane].z);
                }
            }
        }
        for sample in &mut samples {
            let density: f64 = offsets
                .iter()
                .zip(sample.weights)
                .map(|(&o, w)| mass[sample.base + o] * w)
                .sum();
            sample.strength = 2. / density.max(1.);
            for (&o, w) in offsets.iter().zip(sample.weights) {
                diag[sample.base + o] += sample.strength * w * w;
                rhs[sample.base + o] -= 0.5 * sample.strength * w;
            }
        }
        Self {
            dims,
            offsets,
            samples,
            diag,
            rhs,
        }
    }

    // Apply the seven-point Laplacian and Sᵀ W S without storing sparse rows.
    // Both the input and output have zero boundary entries.
    fn multiply(&self, x: &[f64], out: &mut [f64]) {
        let [nx, ny, nz] = self.dims;
        let plane = nx * ny;
        for z in 1..nz - 1 {
            for y in 1..ny - 1 {
                let row = z * plane + y * nx;
                for i in row + 1..row + nx - 1 {
                    out[i] = 6. * x[i]
                        - x[i - 1]
                        - x[i + 1]
                        - x[i - nx]
                        - x[i + nx]
                        - x[i - plane]
                        - x[i + plane];
                }
            }
        }
        for sample in &self.samples {
            let value: f64 = self
                .offsets
                .iter()
                .zip(sample.weights)
                .map(|(&o, w)| x[sample.base + o] * w)
                .sum();
            for (&o, w) in self.offsets.iter().zip(sample.weights) {
                out[sample.base + o] += sample.strength * w * value;
            }
        }
    }

    // Adapted from forge-remesh quad/flow_extract::solve_symmetric. Keep
    // the matrix-free stencil local and fail explicitly on nonconvergence.
    fn solve(&self) -> Result<Vec<f64>, &'static str> {
        let mut r = self.rhs.clone();
        let mut x = vec![0.; r.len()];
        let mut ap = x.clone();
        let mut p: Vec<f64> = r.iter().zip(&self.diag).map(|(v, d)| v / d).collect();
        let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(u, v)| u * v).sum::<f64>();
        let mut rz = dot(&r, &p);
        let limit = rz * 1e-12;
        for _ in 0..512 {
            self.multiply(&p, &mut ap);
            let denom = dot(&p, &ap);
            if !denom.is_finite() || denom <= 0. {
                break;
            }
            let alpha = rz / denom;
            let mut next = 0.;
            for i in 0..r.len() {
                x[i] += alpha * p[i];
                r[i] -= alpha * ap[i];
                next += r[i] * r[i] / self.diag[i];
            }
            if next <= limit {
                return Ok(x);
            }
            let beta = next / rz;
            for i in 0..r.len() {
                p[i] = r[i] / self.diag[i] + beta * p[i];
            }
            rz = next;
        }
        Err("Poisson Solve Did Not Converge · Increase Cell Size")
    }
}

/// Reconstruct one oriented cloud, in millimetres, as a closed triangle surface.
pub fn reconstruct(mesh: &RawMesh, h: f64) -> Result<RawMesh, &'static str> {
    if mesh.face_count() != 0
        || mesh.vertex_count() < 4
        || mesh.object_count() != 1
        || mesh.object_locked(0)
        || !mesh.object_visible(0)
    {
        return Err("Open One Visible Unlocked Cloud With At Least Four Points");
    }
    if mesh.point_normals().len() != mesh.vertex_count() {
        return Err("Apply Estimate Normals First");
    }
    if mesh.vertex_count() > MAX_POINTS {
        return Err("Simplify Points To Two Million Samples Or Fewer");
    }
    if !h.is_finite() || h <= 0. || mesh.positions().iter().flatten().any(|x| !x.is_finite()) {
        return Err("Invalid Cell Size Or Sample");
    }
    let (lo, hi) = mesh.bounds().ok_or("No Points")?;
    let lo = DVec3::from_array(lo.map(f64::from));
    let hi = DVec3::from_array(hi.map(f64::from));
    if (lo.abs().max(hi.abs()) / h).max_element() > 8_000_000. {
        return Err(TOO_BIG);
    }
    if (hi - lo).max_element() < 3. * h {
        return Err("Cloud Too Small · Reduce Cell Size");
    }
    let base = (lo / h).floor().to_array().map(|x| x as i64 - 5);
    let dims = std::array::from_fn(|k| ((hi[k] / h).ceil() as i64 - base[k] + 6) as usize);
    dims.iter()
        .try_fold(1usize, |n, &d| n.checked_mul(d).filter(|&v| v <= MAX_NODES))
        .ok_or(TOO_BIG)?;
    let values = System::build(mesh, h, base, dims).solve()?;
    let mut grid = Grid::new(h, lo, hi)?;
    let (start, end) = grid.brick_range();
    for z in start[2]..end[2] {
        for y in start[1]..end[1] {
            for x in start[0]..end[0] {
                let b = [x, y, z];
                let mut brick = [grid.band() as f32; BRICK_SAMPLES];
                for (i, v) in brick.iter_mut().enumerate() {
                    let local = [i % BRICK, i / BRICK % BRICK, i / (BRICK * BRICK)];
                    let q: [usize; 3] = std::array::from_fn(|k| {
                        (b[k] * BRICK as i64 + local[k] as i64 - base[k]) as usize
                    });
                    if (0..3).all(|k| q[k] < dims[k]) {
                        let j = q[0] + dims[0] * (q[1] + dims[1] * q[2]);
                        *v = ((values[j] + 0.5) * h) as f32;
                    }
                }
                grid.set_brick(b, &brick)?;
            }
        }
    }
    let mut surface = extract::surface(&grid)?;
    surface.name = mesh.name.clone();
    Ok(surface)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn poisson_refuses_missing_normals_locked_cloud_and_oversized_grid() {
        let mut cloud = RawMesh::new("scan");
        for p in [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.], [-1., 0., 0.]] {
            cloud.add_vertex(p);
        }
        assert_eq!(
            reconstruct(&cloud, 0.2).unwrap_err(),
            "Apply Estimate Normals First"
        );
        assert!(cloud.set_point_normals(cloud.positions().to_vec()));
        assert_eq!(reconstruct(&cloud, 0.0001).unwrap_err(), TOO_BIG);
        assert!(reconstruct(&cloud, f64::NAN).is_err());
        cloud.set_object_locked(0, true);
        assert!(reconstruct(&cloud, 0.2).is_err());
    }
}
