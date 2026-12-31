//! MeshForge — mesh to voxel volume | v1.0.0 | Thursday 31 December 2026
//!
//! Adapted from SculptWerks 2c9798e, crates/werks-volume/src/convert.rs.
//! Unsigned distances come from the triangle BVH. Signed winding contributions
//! cancel at cavities before the global orientation is ignored. Holes and
//! inconsistent face orientations can make inside/outside ambiguous.
//! Process a bounded batch of bricks at a time using scoped workers as in Hollow.

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_geom::winding::Winding;
use forge_mesh::raw::RawMesh;

use crate::grid::{BRICK, BRICK_SAMPLES, BrickKey, Grid};

/// What a brick became.
enum Made {
    Side(bool),
    Values(Box<[f32; BRICK_SAMPLES]>),
}

/// Convert live nondegenerate triangles to a signed distance grid in mm.
/// Only the volume is returned. The original mesh remains untouched.
pub fn from_mesh(mesh: &RawMesh, voxel: f64) -> Result<Grid, &'static str> {
    Ok(field(mesh, voxel)?.grid)
}

/// Keep the same source queries for local midpoint sampling.
pub(crate) struct Field {
    pub grid: Grid,
    pub triangles: Vec<u32>,
    pub bvh: TriangleBvh,
    pub winding: Winding,
}

pub(crate) fn field(mesh: &RawMesh, voxel: f64) -> Result<Field, &'static str> {
    if !voxel.is_finite() || voxel <= 0. {
        return Err("Invalid voxel size.");
    }
    let points = mesh.positions();
    let mut triangles = Vec::new();
    let mut lo = DVec3::INFINITY;
    let mut hi = DVec3::NEG_INFINITY;
    for (_, tri) in mesh.display_triangles() {
        let [a, b, c] = tri.map(|i| DVec3::from_array(points[i as usize].map(f64::from)));
        if !a.is_finite() || !b.is_finite() || !c.is_finite() {
            return Err("Nonfinite surface coordinate.");
        }
        if (b - a).cross(c - a) == DVec3::ZERO {
            continue;
        }
        lo = lo.min(a).min(b).min(c);
        hi = hi.max(a).max(b).max(c);
        triangles.extend(tri);
    }
    if triangles.is_empty() {
        return Err("No live triangles with positive area.");
    }
    let mut grid = Grid::new(voxel, lo, hi)?;
    let bvh = TriangleBvh::build(points, &triangles);
    let winding = Winding::build(points, &triangles);
    let band = grid.band();
    let (first, end) = grid.brick_range();
    let half = BRICK as f64 * voxel * 0.5;
    let reach = half * 3f64.sqrt() + band;
    let workers = std::thread::available_parallelism().map_or(1, usize::from);
    let keys = (first[2]..end[2]).flat_map(|z| {
        (first[1]..end[1]).flat_map(move |y| (first[0]..end[0]).map(move |x| [x, y, z]))
    });
    let mut keys = keys.peekable();
    // At most 8 MiB of pending sample arrays, independent of grid dimensions.
    const BATCH: usize = 4096;
    let mut batch: Vec<(BrickKey, Made)> = Vec::with_capacity(BATCH);
    while keys.peek().is_some() {
        batch.extend(keys.by_ref().take(BATCH).map(|b| (b, Made::Side(false))));
        let g = &grid;
        let make = |b: BrickKey| {
            let corner = b.map(|x| x * BRICK as i64);
            let centre = g.position(corner) + DVec3::splat(half - voxel * 0.5);
            if bvh.nearest(points, &triangles, centre, reach).is_none() {
                return Made::Side(winding.inside_either_orientation(centre));
            }
            let mut vals = Box::new([0.0f32; BRICK_SAMPLES]);
            for z in 0..BRICK {
                for y in 0..BRICK {
                    for x in 0..BRICK {
                        let s = [
                            corner[0] + x as i64,
                            corner[1] + y as i64,
                            corner[2] + z as i64,
                        ];
                        let p = g.position(s);
                        let d = bvh
                            .nearest(points, &triangles, p, band)
                            .map_or(band, |n| n.distance);
                        let sign = if winding.inside_either_orientation(p) {
                            -1.0
                        } else {
                            1.0
                        };
                        vals[x + BRICK * (y + BRICK * z)] = (d * sign) as f32;
                    }
                }
            }
            Made::Values(vals)
        };

        let chunk = batch.len().div_ceil(workers);
        std::thread::scope(|scope| {
            for part in batch.chunks_mut(chunk) {
                let make = &make;
                scope.spawn(move || {
                    for (key, value) in part {
                        *value = make(*key);
                    }
                });
            }
        });
        for (b, m) in batch.drain(..) {
            match m {
                Made::Side(inside) => grid.set_side(b, inside)?,
                Made::Values(vals) => grid.set_brick(b, &vals)?,
            }
        }
    }
    Ok(Field {
        grid,
        triangles,
        bvh,
        winding,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shell(mesh: &mut RawMesh, r: f32, reverse: bool, open: bool) {
        let base = mesh.vertex_count() as u32;
        for i in 0..8u32 {
            mesh.add_vertex([0, 1, 2].map(|k| if i & (1u32 << k) != 0 { r } else { -r }));
        }
        for mut f in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            if open && f[0] == 4 {
                continue;
            }
            if reverse {
                f.reverse();
            }
            assert!(mesh.add_face(&f.map(|v| base + v)));
        }
    }

    #[test]
    fn millimetres_and_sign_survive_reversal() {
        for reversed in [false, true] {
            let mut m = RawMesh::new("box");
            shell(&mut m, 3.25, reversed, false);
            m.add_vertex([1e25; 3]); // A loose vertex must not enlarge the volume.
            let g = from_mesh(&m, 0.5).unwrap();
            assert_eq!(g.value([0; 3]), -1.5);
            assert_eq!(g.value([-6, 0, 0]), -0.25);
            assert_eq!(g.value([7, 0, 0]), 0.25);
            assert_eq!(g.sample(DVec3::X * 3.25), 0.);
            assert_eq!(g.sample(-DVec3::X * 3.25), 0.);
            assert_eq!(g.value([100; 3]), 1.5);
        }
    }

    #[test]
    fn opposite_inner_surface_keeps_the_cavity_empty() {
        let mut m = RawMesh::new("cavity");
        shell(&mut m, 7.5, false, false);
        shell(&mut m, 3.5, true, false);
        let g = from_mesh(&m, 1.).unwrap();
        assert_eq!(g.value([0; 3]), 3.);
        assert_eq!(g.value([3, 0, 0]), 0.5);
        assert_eq!(g.value([4, 0, 0]), -0.5);
        assert!(!g.inside([8, 0, 0]));
    }

    #[test]
    fn missing_cap_preserves_deep_interior() {
        let mut m = RawMesh::new("open");
        shell(&mut m, 4.5, false, true);
        let g = from_mesh(&m, 1.).unwrap();
        assert!(g.inside([0, 0, -2]));
        assert!(!g.inside([0, 0, -6]));
    }

    #[test]
    fn rejects_empty_degenerate_and_invalid_inputs() {
        let mut m = RawMesh::new("empty");
        assert!(from_mesh(&m, 1.).is_err());
        for x in [0., 1., 2.] {
            m.add_vertex([x, 0., 0.]);
        }
        assert!(m.add_face(&[0, 1, 2]));
        assert!(from_mesh(&m, 1.).is_err());
        shell(&mut m, 2., false, false);
        assert!(from_mesh(&m, 0.).is_err());
        assert!(from_mesh(&m, 1e-20).is_err());
        assert!(from_mesh(&m, 1.).unwrap().inside([0; 3]));
    }
}
