//! MeshForge — grid Alpha Wrap | v1.0.0 | Thursday 31 December 2026
//!
//! Sample the space of ball centres with clearance alpha + offset.
//! Only centres reachable from outside can carve the solid. The union
//! of their alpha balls approximates the exterior to grid precision.
//! This is a sampled rolling-ball wrap, without a Delaunay triangulation.
//! Triangle orientation and connectivity are immaterial.

use crate::tetra::{self, Grid};
use forge_geom::{DVec3, bvh::TriangleBvh};
use forge_mesh::raw::RawMesh;
use std::collections::VecDeque;

const TOO_BIG: &str = "Wrap Grid Too Large · Increase Offset Or Adjust Radius";
const MAX_SAMPLES: usize = 8_000_000;

// Squared Euclidean distance transform along one axis. The lower envelope
// of parabolas (x - site)^2 + cost gives one linear pass per line.
fn transform(values: &mut [f32], n: usize, stride: usize) {
    let mut hull: Vec<(f64, f64, f64)> = Vec::with_capacity(n);
    for block in values.chunks_exact_mut(n * stride) {
        for start in 0..stride {
            hull.clear();
            for i in 0..n {
                let cost = f64::from(block[start + i * stride]);
                if !cost.is_finite() {
                    continue;
                }
                let x = i as f64;
                let mut left = f64::NEG_INFINITY;
                while let Some(&(y, prev, edge)) = hull.last() {
                    left = (x + y + (cost - prev) / (x - y)) * 0.5;
                    if left > edge {
                        break;
                    }
                    hull.pop();
                }
                hull.push((x, cost, left));
            }
            if hull.is_empty() {
                continue;
            }
            let mut k = 0;
            for i in 0..n {
                while k + 1 < hull.len() && hull[k + 1].2 <= i as f64 {
                    k += 1;
                }
                let (x, cost, _) = hull[k];
                block[start + i * stride] = ((i as f64 - x).powi(2) + cost) as f32;
            }
        }
    }
}

fn exterior(grid: &Grid, mut blocked: Vec<bool>) -> Vec<f32> {
    let [nx, ny, nz] = grid.n;
    let plane = nx * ny;
    let mut distance = vec![f32::INFINITY; blocked.len()];
    // Padding puts all six boundary planes in the same free component.
    let mut queue = VecDeque::from([0usize]);
    blocked[0] = true;
    while let Some(i) = queue.pop_front() {
        distance[i] = 0.;
        let mut visit = |j| {
            if !std::mem::replace(&mut blocked[j], true) {
                queue.push_back(j);
            }
        };
        if i % nx > 0 {
            visit(i - 1);
        }
        if i % nx + 1 < nx {
            visit(i + 1);
        }
        if i / nx % ny > 0 {
            visit(i - nx);
        }
        if i / nx % ny + 1 < ny {
            visit(i + nx);
        }
        if i >= plane {
            visit(i - plane);
        }
        if i + plane < distance.len() {
            visit(i + plane);
        }
    }
    transform(&mut distance, nx, 1);
    transform(&mut distance, ny, nx);
    transform(&mut distance, nz, plane);
    distance
}

/// Wrap live triangles. Both controls are positive millimetres. The
/// spacing is at most half the smaller control. Enclosed voids disappear.
pub fn wrap(mesh: &RawMesh, alpha: f64, offset: f64) -> Result<RawMesh, &'static str> {
    if !alpha.is_finite() || !offset.is_finite() || alpha <= 0. || offset <= 0. {
        return Err("Enter A Positive Radius And Offset");
    }
    let points = mesh.positions();
    let mut tris = Vec::new();
    let mut lo = DVec3::INFINITY;
    let mut hi = -lo;
    for (_, tri) in mesh.display_triangles() {
        let [a, b, c] = tri.map(|i| DVec3::from_array(points[i as usize].map(f64::from)));
        if !a.is_finite() || !b.is_finite() || !c.is_finite() {
            return Err("Invalid Mesh Coordinate");
        }
        if (b - a).cross(c - a) == DVec3::ZERO {
            continue;
        }
        lo = lo.min(a).min(b).min(c);
        hi = hi.max(a).max(b).max(c);
        tris.extend(tri);
    }
    if tris.is_empty() {
        return Err("No Usable Triangles");
    }
    let step = offset.min(alpha) * 0.5;
    let reach = alpha + offset;
    let pad = reach + 2.5 * step;
    let extent = ((hi - lo) + DVec3::splat(2. * pad)) / step;
    if !extent.is_finite() || extent.max_element() > MAX_SAMPLES as f64 {
        return Err(TOO_BIG);
    }
    if (hi.abs().max(lo.abs()).max_element() + pad) / step > 100_000. || pad > f32::MAX as f64 / 4.
    {
        return Err("Centre Mesh Or Increase Wrap Spacing");
    }
    let n = extent.ceil().to_array().map(|x| x as usize + 1);
    let count = n
        .iter()
        .try_fold(1usize, |v, &d| {
            v.checked_mul(d).filter(|&s| s <= MAX_SAMPLES)
        })
        .ok_or(TOO_BIG)?;
    let grid = Grid {
        origin: lo - DVec3::splat(pad),
        step,
        n,
    };
    let mut blocked = vec![false; count];
    let bvh = TriangleBvh::build(points, &tris);
    let workers = std::thread::available_parallelism()
        .map_or(1, usize::from)
        .min(16);
    let rows = (n[1] * n[2]).div_ceil(workers);
    std::thread::scope(|scope| {
        let (grid, bvh, tris) = (&grid, &bvh, &tris);
        for (batch, chunk) in blocked.chunks_mut(rows * n[0]).enumerate() {
            scope.spawn(move || {
                for (r, row) in chunk.chunks_mut(n[0]).enumerate() {
                    let j = batch * rows + r;
                    // Distance is 1-Lipschitz. Skip consecutive samples
                    // certified on the same side of the clearance limit.
                    let mut i = 0;
                    while i < row.len() {
                        let p = grid.position(i, j % n[1], j / n[1]);
                        let limit = reach + 6. * step;
                        let d = bvh
                            .nearest(points, tris, p, limit)
                            .map_or(limit, |hit| hit.distance);
                        // Recheck the endpoint when it can lie exactly on the limit.
                        let run = ((d - reach).abs() / step).ceil() as usize;
                        let end = (i + run.max(1)).min(row.len());
                        row[i..end].fill(d <= reach);
                        i = end;
                    }
                }
            });
        }
    });
    drop(bvh);
    let mut values = exterior(&grid, blocked);
    // Half a cell compensates for sampling free centres only on the
    // exterior side of the clearance threshold.
    for v in &mut values {
        *v = (alpha / step + 0.5) as f32 - v.sqrt();
    }
    let (vertices, faces) = tetra::surface(&grid, &values);
    if faces.is_empty() {
        return Err("No Wrap Surface");
    }
    let mut result = RawMesh::new(&mesh.name);
    for p in vertices {
        result.add_vertex(p.as_vec3().to_array());
    }
    for f in faces {
        if !result.add_face(&f) {
            return Err("Invalid Wrap Triangle");
        }
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances_match_nearest_exterior_centre() {
        let grid = Grid {
            origin: DVec3::ZERO,
            step: 1.,
            n: [9, 8, 7],
        };
        let mut blocked = vec![true; 9 * 8 * 7];
        let seeds = [
            [0, 0, 0],
            [1, 0, 0],
            [1, 1, 0],
            [1, 1, 1],
            [1, 1, 2],
            [2, 1, 2],
        ];
        for [x, y, z] in seeds {
            blocked[grid.index(x, y, z)] = false;
        }
        // An unreachable free sample is an internal void.
        blocked[grid.index(6, 6, 5)] = false;
        let d = exterior(&grid, blocked);
        for z in 0..7 {
            for y in 0..8 {
                for x in 0..9 {
                    let p = grid.position(x, y, z);
                    let nearest = seeds
                        .iter()
                        .map(|&[a, b, c]| p.distance_squared(grid.position(a, b, c)))
                        .fold(f64::INFINITY, f64::min);
                    assert_eq!(d[grid.index(x, y, z)], nearest as f32);
                }
            }
        }
    }
}
