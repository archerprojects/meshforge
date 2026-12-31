//! MeshForge — meshes on the GPU | v1.0.0 | Thursday 31 December 2026
//!
//! A mesh resident on the GPU: its points and display triangles are
//! uploaded once and drawn every frame without being rebuilt (production
//! notes §2 item 9). Points are made relative to the render origin in `f64`
//! before they become `f32`, as the axes are.
//!
//! For the shader-drawn display (edges, smooth shading, X-Ray, selection,
//! groups) four more arrays go up with it, read by the vertex shader from
//! storage buffers:
//!
//! * **Smooth normals**, one per point: the area-weighted sum of the faces
//!   around it, in `f64`. Points at exactly the same place share one
//!   normal, so a mesh whose triangles keep their own points (an STL before
//!   Weld) still shades smooth. Coincident points come from
//!   [`RawMesh::coincident_groups`]. Display only: the mesh is not changed.
//! * **Real edges**, three bits per display triangle: which of its edges
//!   are edges of the face it came from, so the diagonals that fan a quad or
//!   n-gon into triangles are never drawn. Ten triangles per `u32`.
//! * **Selection**, one bit per display triangle
//!   (`forge_mesh::selection::triangle_bits`), and **weights**, one per
//!   point, of the vertex group shown (−1 where a point is not in it),
//!   written again whenever either changes ([`GpuMesh::write_marks`])
//!   without uploading the rest. With the selection go the selected points,
//!   one bit per point, and the selected edges, three bits per display
//!   triangle as the real edges are (`forge_mesh::selection`).
//! * **Object state**, two bits per display triangle
//!   (`forge_mesh::selection::triangle_object_state`): the active object `0`,
//!   another visible object `1`, a hidden object `2`, rewritten with the
//!   selection. The fragment shader discards a hidden object's triangles and
//!   dims a non-active one's, so the Objects box's eye and lock read on the
//!   canvas.
//!
//! Partial updates for edits arrive with editing.

use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;
use forge_mesh::selection::{triangle_bits, triangle_edge_bits, triangle_object_state};
use wgpu::util::DeviceExt;

/// Display triangles whose edge bits share one `u32`.
pub const EDGE_BITS_PER_WORD: usize = 10;

/// A mesh uploaded for drawing.
pub struct GpuMesh {
    /// Points, three `f32` each, relative to the render origin; a vertex and
    /// a storage buffer.
    pub(crate) vertices: wgpu::Buffer,
    /// Display triangles, three `u32` indices each; an index and a storage
    /// buffer.
    pub(crate) indices: wgpu::Buffer,
    /// Number of indices.
    pub(crate) index_count: u32,
    /// The shader-drawn display's extra arrays, when uploaded.
    pub(crate) full: Option<FullDisplay>,
    /// Each uploaded point's index in the mesh it came from, when the mesh
    /// was packed before uploading (`RawMesh::packed_points`).
    pub(crate) from: Option<Vec<u32>>,
    /// The other way: each mesh point's uploaded index, `u32::MAX` for a
    /// point not uploaded; when packed.
    pub(crate) to: Option<Vec<u32>>,
}

/// The arrays only the shader-drawn display reads.
pub(crate) struct FullDisplay {
    /// Smooth normals, three `f32` per point.
    pub(crate) normals: wgpu::Buffer,
    /// Real-edge bits per display triangle.
    pub(crate) edges: wgpu::Buffer,
    /// Selection bits per display triangle.
    pub(crate) select: wgpu::Buffer,
    /// The shown vertex group's weight per point, −1 for none.
    pub(crate) weights: wgpu::Buffer,
    /// Selected points, one bit per point.
    pub(crate) points: wgpu::Buffer,
    /// Selected edges, three bits per display triangle.
    pub(crate) edge_select: wgpu::Buffer,
    /// Each display triangle's object state, two bits each: active `0`,
    /// another visible object `1`, hidden `2`.
    pub(crate) object_state: wgpu::Buffer,
}

impl GpuMesh {
    /// Uploads `mesh`, its points relative to `origin`. With `full`, the
    /// smooth normals and edge bits go up too, unless a buffer would pass
    /// `max_binding` bytes. Returns `None` for a mesh with nothing to draw.
    pub fn upload(
        device: &wgpu::Device,
        mesh: &RawMesh,
        origin: DVec3,
        full: bool,
        max_binding: u64,
    ) -> Option<Self> {
        let mut triangles = mesh.triangles();
        if triangles.is_empty() {
            return None;
        }
        let points: Vec<[f32; 3]> = mesh
            .positions()
            .iter()
            .map(|p| {
                let p = DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
                (p - origin).as_vec3().to_array()
            })
            .collect();
        let fits = |bytes: usize| bytes as u64 <= max_binding;
        let full = full && fits(points.len() * 12) && fits(triangles.len() * 4);
        // The basic renderer has no per-face fragment mask.
        if !full {
            triangles.clear();
            for (f, tri) in mesh.display_triangles() {
                if mesh.face_visible(f) {
                    triangles.extend(tri);
                }
            }
            if triangles.is_empty() {
                return None;
            }
        }
        let storage = if full {
            wgpu::BufferUsages::STORAGE
        } else {
            wgpu::BufferUsages::empty()
        };
        let vertices = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mesh points"),
            contents: bytemuck::cast_slice(&points),
            usage: wgpu::BufferUsages::VERTEX | storage,
        });
        let indices = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
            label: Some("mesh triangles"),
            contents: bytemuck::cast_slice(&triangles),
            usage: wgpu::BufferUsages::INDEX | storage,
        });
        let full = full.then(|| {
            let make = |label, words: &[u32]| {
                device.create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some(label),
                    contents: bytemuck::cast_slice(words),
                    usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
                })
            };
            let normals: Vec<u32> = smooth_normals(mesh)
                .iter()
                .flatten()
                .map(|v| v.to_bits())
                .collect();
            FullDisplay {
                normals: make("mesh normals", &normals),
                edges: make("mesh edges", &edge_bits(mesh)),
                select: make("mesh selection", &triangle_bits(mesh)),
                weights: make(
                    "mesh weights",
                    &vec![(-1.0f32).to_bits(); mesh.vertex_count()],
                ),
                points: make("mesh point selection", &point_bits(mesh, None)),
                edge_select: make("mesh edge selection", &triangle_edge_bits(mesh)),
                object_state: make("mesh object state", &triangle_object_state(mesh)),
            }
        });
        Some(Self {
            vertices,
            indices,
            index_count: triangles.len() as u32,
            full,
            from: None,
            to: None,
        })
    }

    /// Writes `mesh`'s selection and object state, and the weights of its
    /// vertex group `group` (none with `None`), over the uploaded ones; or, with `map`,
    /// one value per mesh point in the weights' place, drawn in the weight
    /// colours (the Thickness map, SD-MF-008). `mesh` must have
    /// the same live faces and points as the mesh uploaded came from; does
    /// nothing for the plain display, which shows neither.
    pub fn write_marks(
        &self,
        queue: &wgpu::Queue,
        mesh: &RawMesh,
        group: Option<usize>,
        zero: ZeroWeights,
        map: Option<&[f32]>,
    ) {
        let Some(f) = &self.full else { return };
        queue.write_buffer(&f.select, 0, bytemuck::cast_slice(&triangle_bits(mesh)));
        queue.write_buffer(
            &f.object_state,
            0,
            bytemuck::cast_slice(&triangle_object_state(mesh)),
        );
        let g = group.and_then(|g| mesh.vertex_groups().get(g));
        // A point with no weight: −1 is drawn black (Blender's Zero
        // Weights), 0 blue.
        let group_weight = |p: u32| match g.and_then(|g| g.weight(p as usize)) {
            Some(w) => w,
            None => match zero {
                ZeroWeights::None => 0.0,
                ZeroWeights::Active => -1.0,
                ZeroWeights::All => {
                    if mesh
                        .vertex_groups()
                        .iter()
                        .any(|o| o.weight(p as usize).is_some())
                    {
                        0.0
                    } else {
                        -1.0
                    }
                }
            },
        };
        let weight = |p: u32| match map {
            Some(m) => m.get(p as usize).copied().unwrap_or(-1.0),
            None => group_weight(p),
        };
        let weights: Vec<f32> = match &self.from {
            Some(from) => from.iter().map(|&p| weight(p)).collect(),
            None => (0..mesh.vertex_count() as u32).map(weight).collect(),
        };
        queue.write_buffer(&f.weights, 0, bytemuck::cast_slice(&weights));
        let points = point_bits(mesh, self.from.as_deref());
        queue.write_buffer(&f.points, 0, bytemuck::cast_slice(&points));
        let edges = triangle_edge_bits(mesh);
        queue.write_buffer(&f.edge_select, 0, bytemuck::cast_slice(&edges));
    }

    /// Mesh point `p`'s uploaded index, if it was uploaded.
    pub(crate) fn uploaded(&self, p: u32) -> Option<u32> {
        match &self.to {
            Some(to) => to.get(p as usize).copied().filter(|&i| i != u32::MAX),
            None => Some(p),
        }
    }
}

/// Blender's Zero Weights for the weights overlay: which points with no
/// weight are drawn black.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum ZeroWeights {
    /// None: every point coloured, no weight as 0 (blue).
    #[default]
    None,
    /// Points with no weight in the active group.
    Active,
    /// Points with no weight in any group.
    All,
}

/// The selected points as bits, one per uploaded point (point `i` is bit
/// `i % 32` of word `i / 32`); `from` gives each uploaded point's mesh
/// index when the mesh was packed. At least one word.
pub fn point_bits(mesh: &RawMesh, from: Option<&[u32]>) -> Vec<u32> {
    let count = from.map_or(mesh.vertex_count(), <[u32]>::len);
    let mut words = vec![0u32; count.div_ceil(32).max(1)];
    for i in 0..count {
        let p = from.map_or(i, |f| f[i] as usize);
        if mesh.is_point_selected(p) {
            words[i / 32] |= 1 << (i % 32);
        }
    }
    words
}

/// One smooth normal per point of `mesh`, unit length (zero where no face
/// with area meets the point): the area-weighted face normals summed in
/// `f64` over every point at the same place.
pub fn smooth_normals(mesh: &RawMesh) -> Vec<[f32; 3]> {
    let p = mesh.positions();
    let (group, places) = mesh.coincident_groups();
    let mut sum = vec![[0.0f64; 3]; places];
    let at = |i: u32| {
        let q = p[i as usize];
        DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
    };
    for f in 0..mesh.face_count() {
        let c = mesh.face(f);
        // A fan's triangle normals sum to twice the face's area vector.
        let mut n = DVec3::ZERO;
        for i in 1..c.len() - 1 {
            n += (at(c[i]) - at(c[0])).cross(at(c[i + 1]) - at(c[0]));
        }
        for &v in c {
            let s = &mut sum[group[v as usize] as usize];
            s[0] += n.x;
            s[1] += n.y;
            s[2] += n.z;
        }
    }
    group
        .iter()
        .map(|&g| {
            let n = DVec3::from_array(sum[g as usize]);
            let len = n.length();
            if len > 0.0 {
                (n / len).as_vec3().to_array()
            } else {
                [0.0; 3]
            }
        })
        .collect()
}

/// The real-edge bits of `mesh`'s display triangles, in the order of
/// [`RawMesh::triangles`]: triangle `t` holds bits `3 (t % 10)` on in word
/// `t / 10`. Bit `k` says the edge opposite corner `k` is an edge of the
/// face. A face's fan triangle `i` (corners `c0, ci, ci+1`) always has its
/// outer edge; the edge back to `c0` only on the last triangle, and the
/// edge from `c0` only on the first.
pub fn edge_bits(mesh: &RawMesh) -> Vec<u32> {
    let mut words = vec![0u32; mesh.triangle_count().div_ceil(EDGE_BITS_PER_WORD)];
    let mut t = 0;
    for f in 0..mesh.face_count() {
        let n = mesh.face(f).len();
        for i in 1..n - 1 {
            let bits = 1 | if i == n - 2 { 2 } else { 0 } | if i == 1 { 4 } else { 0 };
            words[t / EDGE_BITS_PER_WORD] |= bits << (3 * (t % EDGE_BITS_PER_WORD));
            t += 1;
        }
    }
    words
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bits(words: &[u32], t: usize) -> u32 {
        (words[t / EDGE_BITS_PER_WORD] >> (3 * (t % EDGE_BITS_PER_WORD))) & 7
    }

    #[test]
    fn fans_hide_their_diagonals() {
        let mut m = RawMesh::new("fans");
        for i in 0..6 {
            let a = f32::from(i as u8);
            m.add_vertex([a.cos(), a.sin(), 0.0]);
        }
        m.add_face(&[0, 1, 2]); // a triangle: every edge real
        m.add_face(&[0, 1, 2, 3]); // a quad: one diagonal
        m.add_face(&[0, 1, 2, 3, 4, 5]); // a hexagon: three diagonals
        let w = edge_bits(&m);
        assert_eq!(bits(&w, 0), 7);
        assert_eq!((bits(&w, 1), bits(&w, 2)), (1 | 4, 1 | 2));
        let hex: Vec<u32> = (3..7).map(|t| bits(&w, t)).collect();
        assert_eq!(hex, [1 | 4, 1, 1, 1 | 2]);
        // Each face's real edges count its sides.
        assert_eq!(
            hex.iter().map(|b| b.count_ones()).sum::<u32>(),
            6,
            "a hexagon has six sides"
        );
    }

    #[test]
    fn words_hold_ten_triangles() {
        let m = forge_mesh::test_meshes::wavy_surface(25);
        let w = edge_bits(&m);
        assert_eq!(w.len(), m.triangle_count().div_ceil(10));
        assert!(w.iter().all(|&x| x < 1 << 30));
    }

    #[test]
    fn points_at_one_place_share_a_normal() {
        // Two triangles meeting at a fold, each with its own points, as an
        // STL stores them.
        let mut m = RawMesh::new("fold");
        let a = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [-1.0, 0.0, 1.0],
        ];
        for p in a {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[3, 4, 5]);
        let n = smooth_normals(&m);
        assert_eq!(n[0], n[3], "shared place, shared normal");
        assert_eq!(n[2], n[4]);
        assert_ne!(n[1], n[5], "own points keep their own face's");
        for v in &n {
            let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            assert!((len - 1.0).abs() < 1e-5);
        }
        assert_eq!(n[1], [0.0, 0.0, 1.0]);
    }
}
