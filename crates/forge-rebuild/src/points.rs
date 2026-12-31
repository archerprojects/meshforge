//! MeshForge — Point cloud filters and normal estimation | v1.0.0 | Thursday 31 December 2026
//!
//! Adapted from SculptWerks werks-boolean/weld.rs and SketchSmith
//! smith-model/grid.rs. One original sample per occupied grid cell.
//! The first sample wins, so changing hash order cannot change the result.

use forge_geom::{DMat3, DVec3};
use forge_mesh::raw::RawMesh;
use std::collections::{HashMap, HashSet};

fn validate(source: &RawMesh, size: f64) -> Result<(), &'static str> {
    if source.face_count() != 0 || source.vertex_count() == 0 || source.object_count() != 1 {
        return Err("Open A Single Point Cloud Without Faces");
    }
    if source.object_locked(0) || !source.object_visible(0) {
        return Err("Select A Visible, Unlocked Cloud");
    }
    if !size.is_finite() || size <= 0. {
        return Err("Use A Positive Cell Size");
    }
    Ok(())
}

fn cell(p: [f32; 3], size: f64) -> Result<[i64; 3], &'static str> {
    let key = p.map(|x| (f64::from(x) / size).floor());
    if key
        .iter()
        .any(|x| !x.is_finite() || x.abs() >= i64::MAX as f64)
    {
        return Err("Point Outside Grid Range");
    }
    Ok(key.map(|x| x as i64))
}

/// Thin a single unmeshed cloud in millimetres, preserving sample order.
pub fn simplify(source: &RawMesh, size: f64) -> Result<RawMesh, &'static str> {
    validate(source, size)?;
    let mut cells = HashSet::new();
    filter(source, |_, p| Ok(cells.insert(cell(p, size)?)))
}

/// Radius filter on the original cloud. Count other samples, including
/// coincident ones, once each. Never cascade deletions within one pass.
pub fn remove_outliers(
    source: &RawMesh,
    radius: f64,
    minimum: usize,
) -> Result<RawMesh, &'static str> {
    validate(source, radius)?;
    if minimum == 0 {
        return Err("Choose At Least One Neighbour");
    }
    let grid = RadiusGrid::new(source, radius)?;
    let out = filter(source, |i, _| {
        Ok(grid.neighbours(i).take(minimum).count() >= minimum)
    })?;
    if out.vertex_count() == 0 {
        return Err("All Points Would Be Removed · Increase Radius Or Reduce Minimum");
    }
    Ok(out)
}

// SketchSmith VertexGrid's 27-cell search, shared with Remove Outliers.
// Preserve sample order in buckets and never iterate the hash table.
struct RadiusGrid<'a> {
    source: &'a RawMesh,
    radius: f64,
    buckets: HashMap<[i64; 3], Vec<usize>>,
}
impl<'a> RadiusGrid<'a> {
    fn new(source: &'a RawMesh, radius: f64) -> Result<Self, &'static str> {
        let mut buckets: HashMap<_, Vec<usize>> = HashMap::new();
        for (i, &p) in source.positions().iter().enumerate() {
            buckets.entry(cell(p, radius)?).or_default().push(i);
        }
        Ok(Self {
            source,
            radius,
            buckets,
        })
    }
    fn pos(&self, i: usize) -> DVec3 {
        DVec3::from_array(self.source.positions()[i].map(f64::from))
    }
    fn neighbours(&self, i: usize) -> impl Iterator<Item = usize> + '_ {
        let [x, y, z] = cell(self.source.positions()[i], self.radius).expect("validated grid");
        let origin = self.pos(i);
        let r2 = self.radius * self.radius;
        (0..27)
            .filter_map(move |k| {
                self.buckets
                    .get(&[x + k / 9 - 1, y + k / 3 % 3 - 1, z + k % 3 - 1])
            })
            .flatten()
            .copied()
            .filter(move |&j| i != j && origin.distance_squared(self.pos(j)) <= r2)
    }
}

/// Fit tangent planes by local PCA. Propagate signs over compatible planes,
/// then choose the outward sign per component. Open sheets have no inherent
/// outside, so use the dominant axis of the seed when radial evidence is weak.
pub fn estimate_normals(source: &RawMesh, radius: f64) -> Result<(RawMesh, usize), &'static str> {
    validate(source, radius)?;
    let grid = RadiusGrid::new(source, radius)?;
    let mut normals = Vec::with_capacity(source.vertex_count());
    let mut budget = source.vertex_count().saturating_mul(1024).max(100_000);
    for i in 0..source.vertex_count() {
        let origin = grid.pos(i);
        let mut mean = DVec3::ZERO;
        let mut cov = DMat3::ZERO;
        let mut count = 1.;
        for j in grid.neighbours(i) {
            budget = budget
                .checked_sub(1)
                .ok_or("Too Many Neighbours · Reduce Radius Or Simplify Points")?;
            count += 1.;
            let delta = (grid.pos(j) - origin) / radius - mean;
            mean += delta / count;
            let d = delta * ((count - 1.) / count);
            cov += DMat3::from_cols(d * delta.x, d * delta.y, d * delta.z);
        }
        if count < 3. {
            return Err("Too Few Neighbours · Increase Radius Or Remove Outliers");
        }
        let spread = cov.x_axis.x + cov.y_axis.y + cov.z_axis.z;
        if !spread.is_finite() || spread <= 0. {
            return Err("Coincident Samples · Increase Radius");
        }
        let axes = forge_mesh::align::eigen(cov * (1. / spread));
        if axes[1].0 - axes[2].0 < 1e-7 {
            return Err("Ambiguous Plane · Adjust Radius Or Remove Outliers");
        }
        normals.push(axes[2].1.normalize());
    }
    let mut seen = vec![false; normals.len()];
    let mut component = Vec::new();
    let mut components = 0;
    for seed in 0..normals.len() {
        if seen[seed] {
            continue;
        }
        components += 1;
        component.clear();
        component.push(seed);
        seen[seed] = true;
        let mut head = 0;
        let mut centre = DVec3::ZERO;
        while head < component.len() {
            let i = component[head];
            head += 1;
            centre += grid.pos(i);
            for j in grid.neighbours(i) {
                if seen[j] {
                    continue;
                }
                let dot = normals[i].dot(normals[j]);
                if dot.abs() < 0.5 {
                    continue;
                }
                if dot < 0. {
                    normals[j] = -normals[j];
                }
                seen[j] = true;
                component.push(j);
            }
        }
        centre /= component.len() as f64;
        let score: f64 = component
            .iter()
            .map(|&i| normals[i].dot(grid.pos(i) - centre))
            .sum();
        let n = normals[seed];
        let flip = if score.abs() < 1e-7 * radius * component.len() as f64 {
            n[n.abs().max_position()] < 0.
        } else {
            score < 0.
        };
        if flip {
            for &i in &component {
                normals[i] = -normals[i];
            }
        }
    }
    let mut out = source.clone();
    if !out.set_point_normals(
        normals
            .into_iter()
            .map(|n| n.as_vec3().to_array())
            .collect(),
    ) {
        return Err("Invalid Point Normals");
    }
    Ok((out, components))
}

fn filter(
    source: &RawMesh,
    mut keep: impl FnMut(usize, [f32; 3]) -> Result<bool, &'static str>,
) -> Result<RawMesh, &'static str> {
    let mut out = source.clone();
    out.truncate_points(0);
    let mut normals = Vec::new();
    for (i, &p) in source.positions().iter().enumerate() {
        if !keep(i, p)? {
            continue;
        }
        if let Some(n) = source.point_normals().get(i) {
            normals.push(*n);
        }
        let j = out.add_vertex_with_density(p, source.density(i as u32)) as usize;
        out.set_point_selected(j, source.is_point_selected(i));
        for (g, group) in source.vertex_groups().iter().enumerate() {
            out.set_weight(g, j, group.weight(i));
        }
    }
    if !normals.is_empty() {
        out.set_point_normals(normals);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::history::{Edit, History};

    #[test]
    fn normals_fit_disconnected_tilted_planes_and_survive_filters() {
        let mut m = RawMesh::new("planes");
        for z in [0., 50.] {
            for x in 0..5 {
                for y in 0..5 {
                    m.add_vertex([x as f32, y as f32, z + x as f32 * 0.5]);
                }
            }
        }
        m.add_vertex([0., 0., 0.]);
        let (out, parts) = estimate_normals(&m, 2.).unwrap();
        assert_eq!(parts, 2);
        assert_eq!(out.positions(), m.positions());
        assert!(m.point_normals().is_empty());
        let expected = DVec3::new(-0.5, 0., 1.).normalize();
        for n in out.point_normals() {
            assert!(DVec3::from_array(n.map(f64::from)).dot(expected) > 0.9999);
        }
        let reduced = simplify(&out, 0.5).unwrap();
        assert_eq!(reduced.point_normals().len(), 50);
        let mut filtered = remove_outliers(&reduced, 2., 2).unwrap();
        assert_eq!(filtered.point_normals(), reduced.point_normals());
        filtered.set_position(0, [1., 2., 3.]);
        assert!(filtered.point_normals().is_empty());
    }

    #[test]
    fn normals_orient_a_sphere_outwards() {
        let mut m = RawMesh::new("sphere");
        for i in 0..512 {
            let z = 1. - (2. * i as f64 + 1.) / 512.;
            let r = (1. - z * z).sqrt();
            let (s, c) = (i as f64 * 2.399963229728653).sin_cos();
            m.add_vertex(DVec3::new(r * c, r * s, z).as_vec3().to_array());
        }
        let (out, parts) = estimate_normals(&m, 0.32).unwrap();
        assert_eq!(parts, 1);
        for (p, n) in out.positions().iter().zip(out.point_normals()) {
            assert!(
                DVec3::from_array(p.map(f64::from)).dot(DVec3::from_array(n.map(f64::from))) > 0.99
            );
        }
    }

    #[test]
    fn normals_reject_sparse_degenerate_and_locked_inputs() {
        let mut m = RawMesh::new("line");
        for x in [0., 1., 2.] {
            m.add_vertex([x, 0., 0.]);
        }
        assert!(estimate_normals(&m, 4.).is_err());
        m.add_vertex([0., 1., 0.]);
        assert!(estimate_normals(&m, 0.1).is_err());
        assert!(estimate_normals(&m, 4.).is_ok());
        m.set_object_locked(0, true);
        assert!(estimate_normals(&m, 4.).is_err());
        m.set_object_locked(0, false);
        m.add_face(&[0, 1, 3]);
        assert!(estimate_normals(&m, 4.).is_err());
    }
    #[test]
    fn radius_is_inclusive_and_filtering_is_simultaneous() {
        let mut m = RawMesh::new("scan");
        for x in [-1., 0., 1., 10.] {
            m.add_vertex([x, 0., 0.]);
        }
        assert_eq!(
            remove_outliers(&m, 1., 2).unwrap().positions(),
            &[[0., 0., 0.]]
        );
        assert!(remove_outliers(&m, 0.5, 1).is_err());
        assert!(remove_outliers(&m, 1., 0).is_err());
        assert_eq!(m.vertex_count(), 4);
    }

    #[test]
    fn reduction_preserves_order_attributes_and_history() {
        let mut m = RawMesh::new("scan");
        for x in [-0.1, 0., 0.2, 1.] {
            m.add_vertex([x, 0., 0.]);
        }
        m.set_point_selected(3, true);
        m.insert_vertex_group(0, "sample".into());
        m.set_weight(0, 3, Some(0.9));
        let original = m.clone();
        let result = simplify(&m, 1.).unwrap();
        assert_eq!(
            result.positions(),
            &[[-0.1, 0., 0.], [0., 0., 0.], [1., 0., 0.]]
        );
        assert!(result.is_point_selected(2));
        assert_eq!(result.vertex_groups()[0].weight(2), Some(0.9));
        let mut history = History::default();
        history.apply(
            &mut m,
            Edit {
                cloud: Some(Box::new(result.clone())),
                ..Default::default()
            },
        );
        assert_eq!(m, result);
        assert!(history.undo(&mut m));
        assert_eq!(m, original);
        assert!(history.redo(&mut m));
        assert_eq!(m, result);
    }

    #[test]
    fn rejects_faces_locks_and_invalid_sizes() {
        let mut m = RawMesh::new("points");
        for x in [0., 1., 2.] {
            m.add_vertex([x, 0., 0.]);
        }
        assert!(simplify(&m, 0.).is_err());
        m.set_object_locked(0, true);
        assert!(simplify(&m, 1.).is_err());
        m.set_object_locked(0, false);
        m.add_face(&[0, 1, 2]);
        assert!(simplify(&m, 1.).is_err());
    }
}
