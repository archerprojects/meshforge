//! # Quad remesh
//!
//! MeshForge — quad remesh | v1.0.0 | Thursday 31 December 2026
//!
//! Remesh's **Quads** and **Mixed** output (§4.21, quad output settled
//! Friday 13 – Saturday 14 November 2026), first build:
//!
//! * **Rows:** Edge Length, and Count solved to an even size (√(area ÷
//!   count)); Tolerance rows stay triangles (the isotropic remesh over the
//!   quad result, composed into one edit, §4.21 item 5).
//! * **Field:** Instant Meshes' orientation and position fields
//!   ([`field`]), the starting directions seeded by the **Variant**.
//! * **Extraction:** Instant Meshes' ([`extract`], BSD licence), projected
//!   back onto the original.
//! * **Mixed:** quads with triangles where the extraction leaves them;
//!   **Weighting** 0 merges every pair of neighbouring triangles it can, 100
//!   none, between the fold a pair may have eases.
//! * **Quads:** the field at twice the size, then every face split into
//!   quads at its edge midpoints and middle (Instant Meshes' pure-quad step).
//! * **Seams** ([`seam`]): no kept face or point changes.
//!
//! **Quads** (0.0.86): QuadriFlow's flow stage ([`flow`], [`flow_extract`]):
//! the field at the target size, the integer grid, the flow, the flip fix
//! and QuadriFlow's extraction; Instant Meshes' way (the field at twice the
//! size, every face split) for regions with an edge shared by more than two
//! faces, or when a QuadriFlow stage fails. **Mixed**
//! keeps Instant Meshes' extraction. Hold Creases reaches the flow stage's
//! integer grid from 0.0.88 (Feature Angle holds crease edges, §4.21 item 4);
//! from 0.0.89 the extraction snaps crease points onto the lines and both
//! position solves hold them (`optimize_positions_sharp`, §6.2 item 82); the
//! extraction's holes and pinches (item 72) remain.
//!
//! **M15 Quad Remesh** (§4.15, [`quad_remesh`], 0.0.113, feature 1): the whole
//! mesh to pure quads at a single global size, the size adjusted until the
//! quad count lands within 5 % of Target Quads (or Target Edge Length drives
//! it directly). Built on this module's field, flow and extraction — the same
//! minimum-cost-flow solver the source names for M15.
//!
//! **Adaptive Size** (0.0.114, feature 2): with [`Adaptive`] the quads follow
//! the curvature — smaller where the surface bends, larger where it is flat —
//! each place's target edge scaled by its curvature relative to the mesh mean,
//! raised to the Strength and held within a band ([`crate::sizing::Curvature`],
//! the sizer the isotropic remesh uses). Strength 0 (or none) leaves the
//! base size. Use Density scales that field using session paint before
//! applying the local sampling floor, for both output topologies.
//!
//! **Symmetry X/Y/Z** (0.0.115, feature 3): with [`QuadOptions::symmetry`] the
//! mesh is clipped to the side where each enabled axis is ≥ 0 ([`clip_region`])
//! and the half remeshed with the cut boundary held on the plane — a crease for
//! the orientation, the field's plane ([`field::Level::plane`]) and border
//! constraints for the position — so the quads meet it square-on as a clean,
//! even loop with every boundary vertex exactly on the plane. That half is
//! then mirrored across each plane (exact by construction) and the seam welded;
//! the panel controls follow.

mod cdcl;
mod extract;
mod field;
pub use field::{preview_directions, relocate_pole};
mod flow;
pub use flow::{Pole, preview_pole};
mod flow_extract;
mod seam;

use std::collections::{HashMap, HashSet};

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;

use crate::isotropic::{KEEP, Remeshed, RowFigures};
use crate::sizing::Target;
use seam::Corner;

/// MF_QUAD_PROFILE=1 enables stage wall times on stderr. Nested timers
/// are inclusive. Never sum parent and child durations together.
struct StageClock(Option<std::time::Instant>);

impl StageClock {
    fn start() -> Self {
        static ENABLED: std::sync::LazyLock<bool> = std::sync::LazyLock::new(|| {
            std::env::var_os("MF_QUAD_PROFILE").is_some_and(|v| v == "1")
        });
        Self(ENABLED.then(std::time::Instant::now))
    }

    fn lap(&mut self, stage: std::fmt::Arguments<'_>) {
        if let Some(start) = &mut self.0 {
            eprintln!("[quad] {:.6}s {stage}", start.elapsed().as_secs_f64());
            *start = std::time::Instant::now();
        }
    }
}

/// How many Quads runs fell back to Instant Meshes' extraction because a
/// QuadriFlow stage failed (for measuring; 0.0.86).
#[doc(hidden)]
pub static QUADRIFLOW_FALLBACKS: std::sync::atomic::AtomicUsize =
    std::sync::atomic::AtomicUsize::new(0);

/// What a quad remesh makes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Output {
    /// Every face a quad (one split of the quad-dominant mesh).
    #[default]
    Quads,
    /// Quads, triangles only where needed, by the Weighting.
    Mixed,
}

/// Adaptive Size (M15 feature 2, §4.15): the quads follow the curvature.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Adaptive {
    /// 0 leaves the uniform size; 1 is full curvature variation (the per-place
    /// edge scaled by ×/÷ up to four between the most and least curved).
    pub strength: f64,
}

/// A quad remesh's choices.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Options {
    /// Quads or Mixed.
    pub output: Output,
    /// Mixed's Weighting, 0–100: 0 merges every triangle pair it can, 100
    /// leaves the extraction's triangles.
    pub weighting: f64,
    /// Seeds the field; the same Variant gives the same result.
    pub variant: u64,
    /// Hold Creases (§4.21 item 4): faces meeting at more than this angle
    /// (degrees; 0 holds none) are creases, held through the flow stage.
    pub feature_angle: f64,
    /// Adaptive Size (M15): `None` a single global size; `Some` follows the
    /// curvature. The shipped Remesh rows leave this `None`.
    pub adaptive: Option<Adaptive>,
    /// Symmetry (M15 feature 3): points on an enabled axis plane through the
    /// origin are creased and held on the plane, so the quads lay a clean loop
    /// on it. The shipped Remesh rows leave this `[false; 3]`.
    pub symmetry: [bool; 3],
    /// Keep Groups (M15): hold vertex-group boundaries as feature creases.
    pub keep_groups: bool,
    /// Smooth Groups (degrees): a group boundary is creased only where its
    /// dihedral is at least this. 0 creases every boundary.
    pub smooth_groups: f64,
    /// Freeze Border (M15): on a selection, hold the border square (the new
    /// quads meet the kept surround perpendicular). The shipped Remesh rows
    /// leave this `true` — unchanged from always-held.
    pub freeze_border: bool,
}

impl Default for Options {
    /// The border is held by default (`freeze_border: true`), so the shipped
    /// Remesh rows and any `..Options::default()` keep the always-held
    /// behaviour; every other field is its own type's default.
    fn default() -> Self {
        Options {
            output: Output::default(),
            weighting: 0.0,
            variant: 0,
            feature_angle: 0.0,
            adaptive: None,
            symmetry: [false; 3],
            keep_groups: false,
            smooth_groups: 0.0,
            freeze_border: true,
        }
    }
}

/// About how many faces a Quads or Mixed remesh makes, for the "ask first"
/// gate (§6.2 item 76): quads for the Edge Length and Count rows (a quad of
/// edge L covers about L², not a triangle's smaller area), triangles for the
/// Tolerance rows (which stay triangles, §4.21). `iso` is used for the
/// Tolerance rows' estimate.
pub fn estimate(
    mesh: &RawMesh,
    targets: &[Target],
    face_row: &[u32],
    iso: crate::isotropic::Options,
) -> u64 {
    let rows: Vec<u32> = (0..mesh.face_count())
        .map(|f| {
            face_row
                .get(f)
                .copied()
                .filter(|&r| mesh.is_live(f) && targets.get(r as usize).is_some_and(|t| t.is_set()))
                .unwrap_or(KEEP)
        })
        .collect();
    let p = mesh.positions();
    let at = |v: u32| DVec3::from_array(p[v as usize].map(f64::from));
    let mut row_area = vec![0.0f64; targets.len()];
    for (f, &r) in rows.iter().enumerate() {
        if r == KEEP || matches!(targets[r as usize], Target::Tolerance(_)) {
            continue;
        }
        let c = mesh.face(f);
        row_area[r as usize] += (1..c.len() - 1)
            .map(|i| {
                0.5 * (at(c[i]) - at(c[0]))
                    .cross(at(c[i + 1]) - at(c[0]))
                    .length()
            })
            .sum::<f64>();
    }
    let mut quads = 0.0f64;
    for (r, &t) in targets.iter().enumerate() {
        match t {
            Target::Length(l) if l > 0.0 => quads += row_area[r] / (l * l),
            Target::Count(n) if n > 0 && row_area[r] > 0.0 => quads += n as f64,
            _ => {}
        }
    }
    // The Tolerance rows come out as triangles.
    let fr_tol: Vec<u32> = rows
        .iter()
        .map(|&r| {
            if r != KEEP && matches!(targets[r as usize], Target::Tolerance(_)) {
                r
            } else {
                KEEP
            }
        })
        .collect();
    quads.round() as u64 + crate::isotropic::estimate(mesh, targets, &fr_tol, iso)
}

/// Quads for the Edge Length and Count rows, triangles for the Tolerance rows
/// (§4.21): the quad engine runs first with the Tolerance rows kept, then
/// [`crate::isotropic::remesh`] remeshes the Tolerance rows over the quad
/// result; the two edits compose into one (the second is numbered against the
/// first's mesh, so their additions concatenate).
fn mixed_tolerance(
    mesh: &RawMesh,
    targets: &[Target],
    rows: &[u32],
    region: &[usize],
    options: Options,
    iso: crate::isotropic::Options,
) -> Result<Remeshed, &'static str> {
    let is_tol = |r: u32| r != KEEP && matches!(targets[r as usize], Target::Tolerance(_));
    let quad_present = region.iter().any(|&f| {
        matches!(
            targets[rows[f] as usize],
            Target::Length(_) | Target::Count(_)
        )
    });
    if !quad_present {
        // No quad rows: the Tolerance rows alone, as triangles.
        return crate::isotropic::remesh(mesh, targets, rows, iso);
    }
    // Pass 1: the quad engine on the Edge Length and Count rows (Tolerance kept).
    let fr_quad: Vec<u32> = rows
        .iter()
        .map(|&r| if is_tol(r) { KEEP } else { r })
        .collect();
    let quad = remesh(mesh, targets, &fr_quad, options, iso)?;
    // Pass 2: the Tolerance rows, over the quad result (its faces kept).
    let mut work = mesh.clone();
    forge_mesh::history::History::default().apply(&mut work, quad.edit.clone());
    let mut fr_tol = vec![KEEP; work.face_count()];
    for (f, &r) in rows.iter().enumerate() {
        if is_tol(r) {
            fr_tol[f] = r;
        }
    }
    let tris = crate::isotropic::remesh(&work, targets, &fr_tol, iso)?;
    // Compose: the second edit concatenates onto the first.
    let mut edit = quad.edit;
    edit.removed.extend(tris.edit.removed);
    edit.added_points.extend(tris.edit.added_points);
    edit.added_faces.extend(tris.edit.added_faces);
    edit.moved.extend(tris.edit.moved);
    let mut rows_fig = quad.rows;
    for (r, fig) in tris.rows.into_iter().enumerate() {
        if r < rows_fig.len() && matches!(targets.get(r), Some(Target::Tolerance(_))) {
            rows_fig[r] = fig;
        }
    }
    Ok(Remeshed {
        edit,
        rows: rows_fig,
        open_edges: tris.open_edges,
        passes: tris.passes,
        over: tris.over,
    })
}

fn topology_enabled() -> bool {
    std::env::var_os("MF_QUAD_TOPOLOGY").is_some_and(|x| x == "1")
}

// Use vertex identity until the benchmark explicitly merges coordinates.
// Count unique undirected edges. Self-loops take precedence over incidence.
fn audit_edges<T: Copy + Ord + std::hash::Hash>(
    stage: &str,
    faces: &[Vec<T>],
) -> HashMap<(T, T), usize> {
    let mut uses = HashMap::new();
    for face in faces {
        for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
            *uses.entry((a.min(b), a.max(b))).or_insert(0usize) += 1;
        }
    }
    uses.retain(|(a, b), count| a == b || *count != 2);
    let collapsed = uses.keys().filter(|(a, b)| a == b).count();
    let open = uses
        .iter()
        .filter(|&(&(a, b), &n)| a != b && n == 1)
        .count();
    let over = uses.len() - collapsed - open;
    eprintln!(
        "[topology] {stage} faces={} open={open} over={over} collapsed={collapsed}",
        faces.len()
    );
    uses
}

/// Count the active region first, before adding kept faces for the whole-mesh
/// warning. Coincident STL corners share one place. A boundary edge with one
/// incident face is valid input for QuadriFlow.
fn edge_topology(mesh: &RawMesh, place_of: &[u32], rows: &[u32]) -> (bool, usize) {
    let mut uses = HashMap::<(u32, u32), u32>::new();
    let mut over_shared = false;
    for kept in [false, true] {
        for (f, &row) in rows.iter().enumerate() {
            if (row == KEEP) != kept || !mesh.is_live(f) {
                continue;
            }
            let face = mesh.face(f);
            for i in 0..face.len() {
                let a = place_of[face[i] as usize];
                let b = place_of[face[(i + 1) % face.len()] as usize];
                let count = uses.entry((a.min(b), a.max(b))).or_default();
                *count += 1;
                if !kept && a != b && *count > 2 {
                    over_shared = true;
                }
            }
        }
    }
    (over_shared, uses.values().filter(|&&u| u != 2).count())
}

/// Coarse input edges can enlarge the local size floor far beyond the
/// requested scale. Limit this only after subdivision, on the fallback path.
/// The subdivision stops at twice the mean input spacing. Keep that as a
/// lower bound on the ceiling so a tiny target cannot outrun the work mesh.
/// A shared field must still admit the coarsest active row.
fn fallback_ceiling(row_size: &[f64], row_area: &[f64], mean_edge: f64) -> f64 {
    let requested = row_size
        .iter()
        .zip(row_area)
        .filter(|(size, area)| size.is_finite() && **area > 0.)
        .map(|(&size, _)| size)
        .fold(0., f64::max);
    (4. * requested).max(2. * mean_edge)
}

/// Restrict oversized fallback cells around bends. The chord between unit
/// normals approximates the turn in radians. Ignore small changes (about 1
/// degree), reaching half the ceiling at about 10 degrees. Spread the limit
/// across six rings so subdivided planar facets near a fold also participate.
fn fallback_sizes(
    sizes: &[f64],
    normals: &[DVec3],
    adj: &[Vec<u32>],
    ceiling: f64,
    spacing: f64,
) -> Vec<f64> {
    let lower = (0.5 * ceiling).max(spacing);
    // Fine cells can carry a bend across a resolution transition.
    // Clamp to requested sizes only after propagating the curvature limit.
    let mut limits: Vec<_> = (0..sizes.len())
        .map(|i| {
            let turn = adj[i]
                .iter()
                .map(|&j| normals[i].distance_squared(normals[j as usize]))
                .fold(0., f64::max)
                .sqrt();
            let weight = ((turn - 0.02) / 0.16).clamp(0., 1.);
            ceiling - weight * (ceiling - lower)
        })
        .collect();
    let mut next = limits.clone();
    for _ in 0..6 {
        for (i, limit) in next.iter_mut().enumerate() {
            *limit = adj[i]
                .iter()
                .map(|&j| limits[j as usize] * 1.125)
                .fold(limits[i], f64::min);
        }
        std::mem::swap(&mut next, &mut limits);
    }
    for (limit, &size) in limits.iter_mut().zip(sizes) {
        *limit = size.min(*limit);
    }
    limits
}

/// Remeshes `mesh`'s faces whose row (`face_row`; [`KEEP`] for none) is set in
/// `targets`. Edge Length and Count rows become quads; Tolerance rows stay
/// triangles, composed in through `iso` (§4.21). `Err` when there is nothing
/// to remesh.
pub fn remesh(
    mesh: &RawMesh,
    targets: &[Target],
    face_row: &[u32],
    options: Options,
    iso: crate::isotropic::Options,
) -> Result<Remeshed, &'static str> {
    remesh_field(mesh, targets, face_row, options, iso, None, false).map(|(result, _)| result)
}

struct FieldInput<'a> {
    directions: &'a [DVec3],
    creases: &'a [[u32; 2]],
    pins: Option<PoleConstraints<'a>>,
}

struct PoleConstraints<'a> {
    poles: &'a std::collections::BTreeMap<u32, usize>,
    cancel: Option<&'a std::sync::atomic::AtomicBool>,
}

// A solver place may stand for many STL corners. Average each distinct
// active source vertex once, never a coincident vertex in the kept surround.
fn paint_scales(
    mesh: &RawMesh,
    region: &[usize],
    place_of: &[u32],
    local: &[u32],
    n: usize,
) -> Option<Vec<f64>> {
    let mut seen = vec![false; mesh.vertex_count()];
    let mut values = vec![(0.0, 0u32); n];
    for &f in region {
        for &v in mesh.face(f) {
            if std::mem::replace(&mut seen[v as usize], true) {
                continue;
            }
            let i = local[place_of[v as usize] as usize];
            if i == u32::MAX {
                continue;
            }
            let (sum, count) = &mut values[i as usize];
            *sum += f64::from(mesh.density(v)) - 0.5;
            *count += 1;
        }
    }
    if values.iter().all(|&(sum, _)| sum == 0.) {
        return None;
    }
    Some(
        values
            .into_iter()
            .map(|(sum, count)| (-2. * sum / f64::from(count.max(1))).exp2())
            .collect(),
    )
}

fn remesh_field(
    mesh: &RawMesh,
    targets: &[Target],
    face_row: &[u32],
    options: Options,
    iso: crate::isotropic::Options,
    input_field: Option<&FieldInput<'_>>,
    use_density: bool,
) -> Result<(Remeshed, Vec<flow_extract::Binding>), &'static str> {
    let mut clock = StageClock::start();
    let rows: Vec<u32> = (0..mesh.face_count())
        .map(|f| {
            face_row
                .get(f)
                .copied()
                .filter(|&r| mesh.is_live(f) && targets.get(r as usize).is_some_and(|t| t.is_set()))
                .unwrap_or(KEEP)
        })
        .collect();
    let region: Vec<usize> = (0..mesh.face_count())
        .filter(|&f| rows[f] != KEEP)
        .collect();
    if region.is_empty() {
        return Err("Nothing To Remesh: Every Row Is Keep");
    }
    if region
        .iter()
        .any(|&f| matches!(targets[rows[f] as usize], Target::Tolerance(_)))
    {
        // Quads for the Edge Length and Count rows, triangles for the
        // Tolerance rows, composed into one result (§4.21).
        return mixed_tolerance(mesh, targets, &rows, &region, options, iso)
            .map(|r| (r, Vec::new()));
    }
    let p = mesh.positions();
    let (place_of, places) = mesh.coincident_groups();
    let mut first = vec![u32::MAX; places];
    for (v, &pl) in place_of.iter().enumerate() {
        if first[pl as usize] == u32::MAX {
            first[pl as usize] = v as u32;
        }
    }
    let at = |pl: u32| DVec3::from_array(p[first[pl as usize] as usize].map(f64::from));
    let (over_shared, open_edges) = edge_topology(mesh, &place_of, &rows);
    // The remeshed triangles, by vertex (for the surface) and by place.
    let mut original: Vec<u32> = Vec::new();
    let mut rtris: Vec<[u32; 3]> = Vec::new();
    let mut rrow: Vec<u32> = Vec::new();
    let mut parents = input_field.map(|_| Vec::new());
    let mut offsets = Vec::new();
    if input_field.is_some() {
        let mut offset = 0u32;
        for f in 0..mesh.face_count() {
            offsets.push(offset);
            if mesh.is_live(f) {
                offset += (mesh.face(f).len() - 2) as u32;
            }
        }
    }
    for &f in &region {
        let c = mesh.face(f);
        for i in 1..c.len() - 1 {
            let t = [c[0], c[i], c[i + 1]];
            original.extend_from_slice(&t);
            let tp = t.map(|v| place_of[v as usize]);
            if tp[0] != tp[1] && tp[1] != tp[2] && tp[0] != tp[2] {
                if let Some(ids) = &mut parents {
                    ids.push(offsets[f] + (i - 1) as u32);
                }
                rtris.push(tp);
                rrow.push(rows[f]);
            }
        }
    }
    clock.lap(format_args!("input topology"));
    let bvh = TriangleBvh::build(p, &original);
    clock.lap(format_args!("reference BVH"));
    // Each row's field size. Quads: QuadriFlow's flow stage at the target
    // size (0.0.86); Mixed: Instant Meshes' extraction.
    let quadriflow = options.output == Output::Quads;
    let k = 1.0;
    let mut row_area = vec![0.0f64; targets.len()];
    for (t, &r) in rtris.iter().zip(&rrow) {
        let [a, b, c] = t.map(at);
        row_area[r as usize] += 0.5 * (b - a).cross(c - a).length();
    }
    let row_size: Vec<f64> = targets
        .iter()
        .enumerate()
        .map(|(r, &t)| match t {
            Target::Length(l) if l > 0.0 => l * k,
            Target::Count(n) if n > 0 => (row_area[r] / n as f64).sqrt() * k,
            _ => f64::INFINITY,
        })
        .collect();
    // Local points: the region's places.
    let mut local = vec![u32::MAX; places];
    let mut gpl: Vec<u32> = Vec::new();
    let mut size: Vec<f64> = Vec::new();
    let mut ltris: Vec<[u32; 3]> = Vec::with_capacity(rtris.len());
    for (t, &r) in rtris.iter().zip(&rrow) {
        let lt = t.map(|pl| {
            if local[pl as usize] == u32::MAX {
                local[pl as usize] = gpl.len() as u32;
                gpl.push(pl);
                size.push(f64::INFINITY);
            }
            local[pl as usize]
        });
        for &x in &lt {
            size[x as usize] = size[x as usize].min(row_size[r as usize]);
        }
        ltris.push(lt);
    }
    let lv: Vec<DVec3> = gpl.iter().map(|&pl| at(pl)).collect();
    let n0 = lv.len();
    // Never under twice the local input edge: finer than the scan holds
    // nothing.
    let (mut sum, mut deg) = (vec![0.0f64; n0], vec![0.0f64; n0]);
    let mut mean_edge = (0.0f64, 0.0f64);
    for t in &ltris {
        for i in 0..3 {
            let (a, b) = (t[i] as usize, t[(i + 1) % 3] as usize);
            let l = (lv[a] - lv[b]).length();
            sum[a] += l;
            sum[b] += l;
            deg[a] += 1.0;
            deg[b] += 1.0;
            mean_edge.0 += l;
            mean_edge.1 += 1.0;
        }
    }
    // Adaptive Size (M15 feature 2, §4.15): the quads follow the curvature —
    // each place's target edge scaled by its curvature relative to the mesh
    // mean (geometric), raised to the Strength and held within a band, before
    // the floor below. None, or Strength 0, leaves the uniform size, so the
    // shipped Remesh paths are unchanged.
    let paint = if use_density {
        paint_scales(mesh, &region, &place_of, &local, n0)
    } else {
        None
    };
    let adaptive = options.adaptive.filter(|a| a.strength > 0.);
    if adaptive.is_some() || paint.is_some() {
        let me = (mean_edge.0 / mean_edge.1.max(1.0)).max(1e-9);
        let bounds = crate::sizing::Bounds {
            shortest: 1e-6 * me,
            longest: f64::MAX,
        };
        let curv = crate::sizing::Curvature::of(&lv, &ltris, options.feature_angle, bounds);
        if let Some(adp) = adaptive {
            // A curvature length at a small probe tolerance: short where the
            // surface bends, long where it is flat. A small probe keeps the
            // ratios near √(κ_flat ÷ κ_here) and clear of the bounds.
            let eps = 0.1 * me;
            let mut raw: Vec<f64> = (0..n0).map(|i| curv.length_at(eps, i as u32)).collect();
            // Flats read endless: give them the largest finite length, so they
            // stay the coarsest.
            let maxf = raw
                .iter()
                .copied()
                .filter(|x| x.is_finite() && *x > 0.0)
                .fold(0.0, f64::max)
                .max(eps);
            for x in &mut raw {
                if !x.is_finite() || *x <= 0.0 {
                    *x = maxf;
                }
            }
            // Smooth the field so the fine curved places ramp out to the coarse
            // flat ones, no sharp size jump for the solver (the sizer's own
            // grading, as the isotropic remesh uses).
            curv.grade(&mut raw, |_| true);
            // Reference the near-flat size (a high percentile): the flat majority
            // keeps the base size, curved places refine below it — down to a
            // quarter at full Strength. The base edge is thus the coarsest, so
            // the flat regions never blow up.
            let mut sorted = raw.clone();
            sorted.sort_by(f64::total_cmp);
            let reference =
                sorted[(sorted.len() * 9 / 10).min(sorted.len().saturating_sub(1))].max(1e-9);
            let band = 1.0 + 3.0 * adp.strength.clamp(0.0, 1.0);
            for i in 0..n0 {
                let ratio = (raw[i] / reference)
                    .min(1.0)
                    .powf(adp.strength)
                    .clamp(1.0 / band, 1.0);
                size[i] *= ratio;
            }
        }
        if let Some(scales) = paint {
            for (edge, scale) in size.iter_mut().zip(scales) {
                *edge *= scale;
            }
            // Limit abrupt changes at brush edges using the existing sizer.
            curv.grade(&mut size, |_| true);
        }
    }
    // (Quads: the field is the quads' own size, so its floor is once the
    // edge, the same final floor as the split field had.)
    let floor = if quadriflow { 1.0 } else { 2.0 };
    for i in 0..n0 {
        if deg[i] > 0.0 {
            size[i] = size[i].max(floor * sum[i] / deg[i]);
        }
    }
    let mean_edge = mean_edge.0 / mean_edge.1.max(1.0);
    // Keep Groups (M15): vertex-group boundaries held as creases. A local edge
    // is a boundary where its two ends differ in group membership (weight ≥
    // 0.5); Smooth Groups gates it by the edge's dihedral, so gentle boundaries
    // stay smooth (0° creases every boundary). Carried through the subdivision
    // as a continuous crease line, then creased in the extraction.
    let mut group_creases: HashSet<(u32, u32)> = if options.keep_groups {
        let groups = mesh.vertex_groups();
        let member: Vec<Vec<usize>> = gpl
            .iter()
            .map(|&pl| {
                let ov = first[pl as usize] as usize;
                groups
                    .iter()
                    .enumerate()
                    .filter(|(_, g)| g.weight(ov).is_some_and(|w| w >= 0.5))
                    .map(|(gi, _)| gi)
                    .collect()
            })
            .collect();
        let mut edge_tris: HashMap<(u32, u32), Vec<DVec3>> = HashMap::new();
        for t in &ltris {
            let nrm = (lv[t[1] as usize] - lv[t[0] as usize])
                .cross(lv[t[2] as usize] - lv[t[0] as usize])
                .normalize_or_zero();
            for i in 0..3 {
                let (a, b) = (t[i], t[(i + 1) % 3]);
                edge_tris.entry((a.min(b), a.max(b))).or_default().push(nrm);
            }
        }
        let cos_gate = options.smooth_groups.to_radians().cos();
        edge_tris
            .iter()
            .filter(|(k, nrms)| {
                let (a, b) = **k;
                member[a as usize] != member[b as usize]
                    && (options.smooth_groups <= 0.0
                        || nrms.len() < 2
                        || nrms[0].dot(nrms[1]) <= cos_gate)
            })
            .map(|(k, _)| *k)
            .collect()
    } else {
        HashSet::new()
    };
    if let Some(field) = input_field {
        for &[u, v] in field.creases {
            let [a, b] = [u, v].map(|id| local[place_of[id as usize] as usize]);
            if a != b && a != u32::MAX && b != u32::MAX {
                group_creases.insert((a.min(b), a.max(b)));
            }
        }
    }
    clock.lap(format_args!("sizing"));
    // Subdivided as Instant Meshes.
    let input = extract::Tris { v: lv, tris: ltris };
    let (fin, fsize, _, fin_creases) =
        extract::subdivide(&input, &size, &group_creases, parents.as_mut(), |a, b| {
            (0.5 * a.min(b)).min(2.0 * mean_edge)
        });
    clock.lap(format_args!("subdivision"));
    let fnv = fin.v.len();
    let mut n = vec![DVec3::ZERO; fnv];
    let mut area = vec![0.0f64; fnv];
    let mut adj: Vec<Vec<u32>> = vec![Vec::new(); fnv];
    let mut fuse: HashMap<(u32, u32), u32> = HashMap::new();
    for t in &fin.tris {
        let [a, b, c] = t.map(|x| fin.v[x as usize]);
        let cr = (b - a).cross(c - a);
        for i in 0..3 {
            let (x, y) = (t[i], t[(i + 1) % 3]);
            n[x as usize] += cr;
            area[x as usize] += cr.length() / 6.0;
            adj[x as usize].push(y);
            adj[y as usize].push(x);
            *fuse.entry((x.min(y), x.max(y))).or_default() += 1;
        }
    }
    for a in &mut adj {
        a.sort_unstable();
        a.dedup();
    }
    for x in &mut n {
        *x = x.try_normalize().unwrap_or(DVec3::Z);
    }
    // The border held, as Instant Meshes' align_to_boundaries: its direction
    // over half a size each way. The border point itself is pinned in place
    // (`flag`/`co`) regardless, so the border is always kept. Freeze Border
    // (M15) governs only the square-on alignment (`cq`): on a selection it is
    // applied when on; a whole-object remesh always applies it, so real open
    // boundaries always become clean edge loops.
    let is_selection = (0..mesh.face_count()).any(|f| mesh.is_live(f) && rows[f] == KEEP);
    let align_border = options.freeze_border || !is_selection;
    let mut bnb: Vec<Vec<u32>> = vec![Vec::new(); fnv];
    for (&(a, b), &c) in &fuse {
        if c == 1 {
            bnb[a as usize].push(b);
            bnb[b as usize].push(a);
        }
    }
    let mut cq = vec![DVec3::ZERO; fnv];
    let mut co: Vec<Option<DVec3>> = vec![None; fnv];
    let mut flag = vec![0u8; fnv];
    for i in 0..fnv {
        if bnb[i].is_empty() {
            continue;
        }
        flag[i] = 3;
        co[i] = Some(fin.v[i]);
        if !align_border || bnb[i].len() != 2 {
            continue;
        }
        let reach = |first: u32| {
            let (mut prev, mut cur) = (i as u32, first);
            let mut len = (fin.v[i] - fin.v[cur as usize]).length();
            for _ in 0..200 {
                if len >= 0.5 * fsize[i] || bnb[cur as usize].len() != 2 {
                    break;
                }
                let l = &bnb[cur as usize];
                let nx = if l[0] == prev { l[1] } else { l[0] };
                len += (fin.v[cur as usize] - fin.v[nx as usize]).length();
                (prev, cur) = (cur, nx);
            }
            fin.v[cur as usize]
        };
        let d = reach(bnb[i][1]) - reach(bnb[i][0]);
        cq[i] = (d - n[i] * n[i].dot(d)).normalize_or_zero();
    }
    // Symmetry: pin each field point on an enabled plane through the origin
    // (its coordinate exactly 0) to that plane. Empty unless Symmetry is on.
    let eps = 1e-6 * mean_edge.max(1e-9);
    let plane_con: Vec<[bool; 3]> = fin
        .v
        .iter()
        .map(|p| {
            let c = p.to_array();
            [
                options.symmetry[0] && c[0].abs() < eps,
                options.symmetry[1] && c[1].abs() < eps,
                options.symmetry[2] && c[2].abs() < eps,
            ]
        })
        .collect();
    let mut pins = Vec::new();
    if let Some(field) = input_field.and_then(|f| f.pins.as_ref()) {
        for (&vertex, &degree) in field.poles {
            let i = local[place_of[vertex as usize] as usize] as usize;
            if i >= n0 || i >= fnv {
                if field.cancel.is_some() {
                    continue;
                }
                return Err("Pole target outside the remeshed region.");
            }
            if pins.iter().any(|&(j, _)| j == i) {
                return Err("Pole targets coincide.");
            }
            if !bnb[i].is_empty()
                || fin_creases
                    .iter()
                    .any(|&(a, b)| a as usize == i || b as usize == i)
            {
                return Err("Pole lies on a boundary or crease.");
            }
            pins.push((i, degree));
        }
    }
    let solve = |s: Vec<f64>| {
        let mut level = field::Level {
            v: fin.v.clone(),
            n: n.clone(),
            area: area.clone(),
            s,
            adj: adj.clone(),
            parent: Vec::new(),
            cq: cq.clone(),
            co: co.clone(),
            plane: plane_con.clone(),
        };
        let mut soft = Vec::new();
        if let (Some(field), Some(ids)) = (input_field, parents.as_ref()) {
            soft = field::transfer_constraints(
                &mut level,
                &fin.tris,
                ids,
                field.directions,
                &fin_creases,
                field.pins.is_none(),
            );
            // A singularity has no single tangent. Zero cq fixes both
            // position components instead of sliding along a crease.
            for &(i, degree) in &pins {
                if degree != 4 {
                    level.co[i] = Some(level.v[i]);
                    level.cq[i] = DVec3::ZERO;
                }
            }
        }
        if soft.is_empty() {
            field::solve(level, options.variant)
        } else {
            field::solve_guided(level, options.variant, &soft)
        }
    };
    clock.lap(format_args!("adjacency and constraints vertices={fnv}"));
    let flowed = if quadriflow && !over_shared {
        let (q, o) = solve(fsize.clone());
        clock.lap(format_args!("field solve"));
        flow_extract::quadriflow(
            &fin.v,
            &n,
            &q,
            &o,
            &fsize,
            &fin.tris,
            options.feature_angle,
            options.variant,
            options.symmetry,
            &fin_creases,
            &pins,
        )
    } else {
        None
    };
    if quadriflow && over_shared {
        clock.lap(format_args!("QuadriFlow bypassed: over-shared edge"));
    } else if quadriflow {
        clock.lap(format_args!("QuadriFlow total"));
    }
    // Keep the Quads sizing floor, projection and seam rules on both routes.
    // Direct bypass and runtime failure use the same double-size field.
    let mut split = false;
    let trace_face = std::env::var("MF_QUAD_TRACE_FACE")
        .ok()
        .and_then(|id| id.parse::<usize>().ok());
    let forward = std::env::var("MF_QUAD_TRACE_FORWARD")
        .ok()
        .and_then(|spec| {
            let mut fields = spec.split(',');
            let id = fields.next()?.parse::<usize>().ok()?;
            let mut coord = || fields.next()?.parse::<f64>().ok();
            let q = DVec3::new(coord()?, coord()?, coord()?);
            q.is_finite().then_some((id, q))
        });
    let mut trace = None;
    let mut regular = 0;
    if !pins.is_empty() && flowed.is_none() {
        return Err("Cannot verify poles on fallback extraction.");
    }
    let mut constraints = None;
    let (mut cpos, mut faces) = match flowed {
        Some(made) => {
            if !pins.is_empty() {
                constraints = Some((made.patches, made.protected));
            }
            (
                made.o,
                made.faces
                    .into_iter()
                    .map(|f| f.to_vec())
                    .collect::<Vec<Vec<u32>>>(),
            )
        }
        None => {
            let s = if quadriflow {
                if !over_shared {
                    QUADRIFLOW_FALLBACKS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                }
                split = true;
                let ceiling = fallback_ceiling(&row_size, &row_area, mean_edge);
                let mut local = fallback_sizes(&fsize, &n, &adj, ceiling, 2.0 * mean_edge);
                if clock.0.is_some() {
                    eprintln!(
                        "[quad] fallback size ceiling={ceiling} refined={} capped={}",
                        local
                            .iter()
                            .zip(&fsize)
                            .filter(|&(a, b)| *a < b.min(ceiling))
                            .count(),
                        fsize.iter().filter(|&&x| x > ceiling).count()
                    );
                }
                // Each extracted face is split once after projection.
                for x in &mut local {
                    *x *= 2.;
                }
                local
            } else {
                fsize.clone()
            };
            let (q, o) = solve(s.clone());
            clock.lap(format_args!("extraction field solve"));
            let supported = |point, limit| bvh.nearest(p, &original, point, limit).is_some();
            let ex = extract::extract(
                &fin.v,
                &n,
                &q,
                &o,
                &s,
                &adj,
                &flag,
                split && (trace_face.is_some() || forward.is_some()),
                if split { Some(&supported) } else { None },
            );
            regular = ex.regular;
            if let Some(t) = ex.trace {
                if let Some((_, q)) = forward {
                    trace_gap("raw_regular", q, &ex.faces[..regular], &ex.pos);
                    trace_gap("raw_filled", q, &ex.faces, &ex.pos);
                }
                trace = Some((t, ex.pos.clone()));
            }
            (ex.pos, ex.faces)
        }
    };
    clock.lap(format_args!("output conversion fallback={split}"));
    // Onto the original.
    let reach = 4.0 * fsize.iter().copied().fold(0.0, f64::max);
    let onto = |q: DVec3| bvh.nearest(p, &original, q, reach).map_or(q, |h| h.point);
    for x in &mut cpos {
        *x = onto(*x);
    }
    // Wound as the original.
    let mut agree = 0i64;
    for f in &faces {
        let nn = newell(f, &cpos);
        let m = f.iter().map(|&x| cpos[x as usize]).sum::<DVec3>() / f.len() as f64;
        if let Some(h) = bvh.nearest(p, &original, m, reach) {
            let t = &original[3 * h.triangle as usize..3 * h.triangle as usize + 3];
            let [a, b, c] =
                [t[0], t[1], t[2]].map(|v| DVec3::from_array(p[v as usize].map(f64::from)));
            agree += if nn.dot((b - a).cross(c - a)) > 0.0 {
                1
            } else {
                -1
            };
        }
    }
    if agree < 0 {
        for f in &mut faces {
            f.reverse();
        }
    }
    let mut checks = Vec::new();
    if let Some((patches, protected)) = constraints {
        checks = flow_extract::bind_poles(&patches, protected, &fin.v, &fsize, &mut cpos, &faces)?;
    }
    // Symmetry: QuadriFlow drops the unpaired border quads, so the patch stops
    // one row short of the clip. Extend a single quad ring from that clean
    // boundary loop out to the plane, each boundary vertex's partner pinned
    // exactly on the plane(s) — the clean even seam the mirror welds.
    if options.symmetry.iter().any(|&b| b) {
        close_to_plane(&mut cpos, &faces, options.symmetry);
    }
    let parents = (trace.is_some() || (split && topology_enabled())).then(|| faces.clone());
    let mut duplicate_centres = HashSet::new();
    let mut patches = seam::PatchOrigins::default();
    if split {
        let mut fans = Vec::new();
        let redundant =
            extract::duplicate_children(&faces, |child, start| fans.push((child, start)));
        if let (Some(_), Some((_, q))) = (&trace, forward) {
            trace_gap("projected", q, &faces, &cpos);
            let mut before = cpos.clone();
            eprintln!("[trace] diagnostic split without projection");
            let children = split_faces(&faces, &mut before, &|p| p);
            trace_gap("unprojected_split", q, &children, &before);
            eprintln!("[trace] resume actual split");
        }
        faces = split_faces(&faces, &mut cpos, &onto);
        if let (Some(_), Some((_, q))) = (&trace, forward) {
            trace_gap("projected_split", q, &faces, &cpos);
        }
        for (child, start) in fans {
            patches.fans.insert(faces[child][3], start);
        }
        // Every child ends in its parent's private centre. The other
        // corners (including shared edge midpoints) must stay untouched.
        duplicate_centres.extend(redundant.into_iter().map(|i| faces[i][3]));
    } else if !quadriflow {
        faces = merge(faces, &cpos, options.weighting);
    }
    clock.lap(format_args!("projection and winding"));
    let before_seam = topology_enabled().then(|| audit_edges("before_seam", &faces));
    // The seam.
    let mut joined = if options.symmetry.iter().any(|&b| b) {
        // Symmetry: the clipped half is remeshed whole, and its open boundary
        // on the plane is the mirror seam — it stays a clean quad loop. Emit
        // the quads directly; the stitch would zip that boundary into triangles
        // against the clip edge.
        faces
            .iter()
            .map(|f| f.iter().map(|&i| Corner::New(i)).collect())
            .collect()
    } else {
        let mut sizes: Vec<f64> = fsize.iter().copied().filter(|s| s.is_finite()).collect();
        sizes.sort_by(f64::total_cmp);
        let mid = sizes.get(sizes.len() / 2).copied().unwrap_or(1.0) / k;
        seam::stitch(&rtris, &at, &mut cpos, &faces, mid)
    };
    if let Some(before) = before_seam {
        let after = audit_edges("after_seam", &joined);
        let unchanged = after
            .iter()
            .filter(|&(&(a, b), n)| match (a, b) {
                (Corner::New(i), Corner::New(j)) => before.get(&(i, j)) == Some(n),
                _ => false,
            })
            .count();
        let kept = after
            .keys()
            .filter(|(a, b)| matches!((a, b), (Corner::Kept(_), Corner::Kept(_))))
            .count();
        eprintln!(
            "[topology] seam unchanged={unchanged} removed_or_replaced={} added_or_changed={} both_kept={kept}",
            before.len() - unchanged,
            after.len() - unchanged
        );
    }
    // Stitch only the original borders. Discarding the duplicate before
    // stitching exposes its rim to unrelated nearby input boundaries.

    if !duplicate_centres.is_empty() {
        joined.retain(|f| {
            if let [a, b, c, Corner::New(center)] = f.as_slice()
                && duplicate_centres.contains(center)
            {
                // Only the first two sides of a split child follow the
                // parent perimeter. Interior fan spokes cancel in pairs.
                for (&u, &v) in [(a, b), (b, c)] {
                    let edge = (u.min(v), u.max(v));
                    if !patches.exposed.insert(edge) {
                        patches.exposed.remove(&edge);
                    }
                }
                false
            } else {
                true
            }
        });
    }
    if split && topology_enabled() {
        let open = audit_edges("after_duplicate_removal", &joined);
        let mut child = 0;
        for (i, parent) in parents.as_ref().unwrap().iter().enumerate() {
            for f in &faces[child..child + parent.len()] {
                if duplicate_centres.contains(&f[3]) {
                    continue;
                }
                for (&x, &y) in f.iter().zip(f.iter().cycle().skip(1)) {
                    if open.get(&(Corner::New(x.min(y)), Corner::New(x.max(y)))) == Some(&1) {
                        let stage = if patches
                            .exposed
                            .contains(&(Corner::New(x.min(y)), Corner::New(x.max(y))))
                        {
                            "duplicate_removal"
                        } else if i < regular {
                            "regular"
                        } else {
                            "fill"
                        };
                        eprintln!(
                            "[origin] edge={x},{y} parent={i} stage={stage} corners={parent:?}"
                        );
                    }
                }
            }
            child += parent.len();
        }
    }
    // Whole-object fallback only. A selection or mirror plane owns its rim.
    if split && !is_selection && !options.symmetry.iter().any(|&v| v) {
        let border: Vec<_> = fuse
            .iter()
            .filter(|&(_, &count)| count == 1)
            .map(|(&(a, b), _)| (fin.v[a as usize], fin.v[b as usize]))
            .collect();
        seam::repair_gaps(
            &mut joined,
            &mut cpos,
            &at,
            &border,
            &patches,
            &onto,
            |q, r| bvh.nearest(p, &original, q, r).is_some(),
        );
        clock.lap(format_args!("supported gap repair"));
    }
    if let (Some((trace, raw)), Some(parents)) = (trace, parents) {
        let distance = |q| {
            bvh.nearest(p, &original, q, f64::INFINITY)
                .map_or(f64::NAN, |h| h.distance)
        };
        for id in trace_face.into_iter().chain(forward.map(|p| p.0)) {
            trace_child(
                id, &joined, &faces, &parents, &trace, &raw, &cpos, &distance,
            );
        }
    }
    // The edit.
    let base = mesh.vertex_count() as u32;
    let mut edit = Edit {
        removed: region.iter().map(|&f| f as u32).collect(),
        ..Edit::default()
    };
    let mut out_of: HashMap<u32, u32> = HashMap::new();
    let mut corners_at = |c: Corner, edit: &mut Edit| -> u32 {
        match c {
            Corner::Kept(pl) => first[pl as usize],
            Corner::New(i) => *out_of.entry(i).or_insert_with(|| {
                let q = cpos[i as usize];
                edit.added_points.push([q.x as f32, q.y as f32, q.z as f32]);
                base + edit.added_points.len() as u32 - 1
            }),
        }
    };
    for f in &joined {
        let face: Vec<u32> = f.iter().map(|&c| corners_at(c, &mut edit)).collect();
        edit.added_faces.push(face);
    }
    let mut verified = Vec::with_capacity(checks.len());
    for binding in checks {
        let check = binding.remap(|v| out_of.get(&v).copied())?;
        check.verify(
            &edit.added_faces,
            edit.added_points[(check.vertex - base) as usize],
        )?;
        verified.push(check);
    }
    if verified.len() != pins.len() {
        return Err("Extraction lost a pole constraint.");
    }
    clock.lap(format_args!("seam and edit"));
    let rows_out =
        if input_field.is_some_and(|f| f.pins.as_ref().is_some_and(|p| p.cancel.is_some())) {
            Vec::new()
        } else {
            figures(
                &joined,
                &cpos,
                &at,
                &rtris,
                &rrow,
                targets.len(),
                &bvh,
                p,
                &original,
                reach,
            )
        };
    clock.lap(format_args!("row statistics"));
    Ok((
        Remeshed {
            edit,
            rows: rows_out,
            open_edges,
            passes: 1,
            over: None,
        },
        verified,
    ))
}

/// M15 Quad Remesh (§4.15) target: an output count, or an edge length (mm).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum QuadTarget {
    /// About this many output faces, reached by adjusting the global scale.
    Count(u64),
    /// This edge length (mm), driving the global scale directly.
    Length(f64),
}

/// Final topology, independent of the generic Remesh Mixed weighting.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum QuadOutput {
    /// Keep the extracted quad layout.
    #[default]
    Quads,
    /// Split the field layout into triangles.
    Triangles,
}

/// M15 Quad Remesh (§4.15) options.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuadOptions {
    /// Apply painted spacing to the field, independently of curvature.
    pub use_density: bool,
    /// Final face type.
    pub output: QuadOutput,
    /// Target Count (Half · Same · Double) or Target Edge Length.
    pub target: QuadTarget,
    /// Hold Creases: faces meeting at more than this angle (degrees; 0 holds
    /// none) land on a patch boundary.
    pub feature_angle: f64,
    /// Seeds the field; the same Variant gives the same result.
    pub variant: u64,
    /// Adaptive Size (M15 feature 2): `None` a single global size; `Some`
    /// follows the curvature.
    pub adaptive: Option<Adaptive>,
    /// Symmetry (M15 feature 3): mirror the result across the X, Y and/or Z
    /// plane through the origin. All `false` remeshes the whole mesh as given.
    pub symmetry: [bool; 3],
    /// Keep Groups (M15, §4.15): hold vertex-group boundaries as feature
    /// creases, so quad loops follow and preserve them.
    pub keep_groups: bool,
    /// Smooth Groups (degrees): a group boundary is creased only where the
    /// surface's dihedral there is at least this; 0 creases every boundary,
    /// higher leaves gentle ones smooth. Ignored unless Keep Groups is on.
    pub smooth_groups: f64,
    /// Freeze Border (M15, §4.15): on a selection, hold the border square —
    /// the new quads meet the kept surround perpendicular. Off relaxes that
    /// alignment (the border points are kept in place either way). Real open
    /// boundaries always become edge loops regardless.
    pub freeze_border: bool,
}

/// What a Quad Remesh made.
#[derive(Debug, Default)]
pub struct QuadRemeshed {
    /// The edit, one undo step (the object's faces removed, output faces added).
    pub edit: Edit,
    /// Quad faces made.
    pub quads: usize,
    /// All faces made.
    pub faces: usize,
    /// Edges on the result used by other than two faces.
    pub open_edges: usize,
}

/// Scoped per-display-triangle path tangents. Length is local influence
/// including Guide Strength. Crease endpoints use scoped source indices.
pub struct GuideField {
    /// Tangent scaled by reach falloff and strength in the range zero to one.
    pub directions: Vec<DVec3>,
    /// Held feature edges, independent of path direction.
    pub creases: Vec<[u32; 2]>,
    /// Nonempty only for a replayed, solved pole field. Four checks cancellation.
    pub poles: std::collections::BTreeMap<u32, usize>,
}

impl GuideField {
    fn input(&self) -> Option<FieldInput<'_>> {
        (!self.poles.is_empty() || self.directions.iter().any(|v| *v != DVec3::ZERO)).then_some(
            FieldInput {
                directions: &self.directions,
                creases: &self.creases,
                pins: (!self.poles.is_empty()).then_some(PoleConstraints {
                    poles: &self.poles,
                    cancel: None,
                }),
            },
        )
    }
}

/// Remesh with final path constraints. A partial selection retains its
/// surround. Whole-object symmetry follows the positive clipped side.
pub fn guided_remesh(
    mesh: &RawMesh,
    options: QuadOptions,
    selected: bool,
    guides: GuideField,
) -> Result<QuadRemeshed, &'static str> {
    if guides
        .poles
        .iter()
        .any(|(&v, &k)| v as usize >= mesh.vertex_count() || !(3..=5).contains(&k))
    {
        return Err("Invalid pole constraint.");
    }
    if guides.directions.len() != mesh.triangle_count()
        || guides.directions.iter().any(|v| !v.is_finite())
        || guides
            .creases
            .iter()
            .flatten()
            .any(|&i| i as usize >= mesh.vertex_count())
    {
        return Err("Guide field does not match mesh");
    }
    if selected {
        return selected_field(mesh, options, guides.input().as_ref());
    }
    let axes: Vec<_> = (0..3).filter(|&a| options.symmetry[a]).collect();
    if axes.is_empty() {
        return quad_remesh_rows(
            mesh,
            options,
            vec![0; mesh.face_count()],
            guides.input().as_ref(),
            None,
        );
    }
    if guides
        .poles
        .keys()
        .any(|&v| axes.iter().any(|&a| mesh.positions()[v as usize][a] <= 0.))
    {
        return Err(
            "Pole targets must be inside the retained positive side of every mirror plane.",
        );
    }
    symmetric_remesh(mesh, options, &axes, Some(guides))
}

/// Remesh the whole object. Triangle targets include mirrored copies and caps.
/// Count sizing keeps the closest of up to eight attempts, stopping within 5%.
pub fn quad_remesh(mesh: &RawMesh, options: QuadOptions) -> Result<QuadRemeshed, &'static str> {
    let axes: Vec<usize> = (0..3).filter(|&a| options.symmetry[a]).collect();
    if axes.is_empty() {
        return quad_remesh_plain(mesh, options);
    }
    symmetric_remesh(mesh, options, &axes, None)
}

/// Quad Remesh (§4.15), the whole mesh to pure quads (feature 1).
fn quad_remesh_plain(mesh: &RawMesh, options: QuadOptions) -> Result<QuadRemeshed, &'static str> {
    quad_remesh_rows(mesh, options, vec![0u32; mesh.face_count()], None, None)
}

/// Quad Remesh on a selection (§4.15): remesh the mesh's selected live faces,
/// keeping and stitching into the unselected surround. Freeze Border governs
/// how the new quads meet that kept border.
pub fn quad_remesh_selected(
    mesh: &RawMesh,
    options: QuadOptions,
) -> Result<QuadRemeshed, &'static str> {
    selected_field(mesh, options, None)
}

fn selected_field(
    mesh: &RawMesh,
    options: QuadOptions,
    field: Option<&FieldInput<'_>>,
) -> Result<QuadRemeshed, &'static str> {
    let face_row: Vec<u32> = (0..mesh.face_count())
        .map(|f| {
            if mesh.is_live(f) && mesh.is_selected(f) {
                0
            } else {
                KEEP
            }
        })
        .collect();
    if !face_row.contains(&0) {
        return Err("Quad Remesh: No Faces Selected");
    }
    // A partial selection owns its physical seam. It has no clipped mirror plane.
    let mut options = options;
    if options.output == QuadOutput::Triangles {
        options.symmetry = [false; 3];
    }
    let field = field.filter(|f| {
        f.pins.is_some()
            || mesh
                .display_triangles()
                .zip(f.directions)
                .any(|((face, _), &d)| face_row[face] != KEEP && d != DVec3::ZERO)
    });
    if field.is_some() {
        options.symmetry = [false; 3];
    }
    quad_remesh_rows(mesh, options, face_row, field, None)
}

/// Predict the target length from two measured (length, count) pairs.
/// The local size floor can flatten the response well below the ideal
/// inverse-square law. Use the area step until a decreasing slope is known.
fn next_length(previous: Option<(f64, usize)>, length: f64, count: usize, target: f64) -> f64 {
    let actual = count as f64;
    let area_step = length * (count.max(1) as f64 / target).sqrt();
    let Some((last_length, last_count)) = previous else {
        return area_step;
    };
    let delta = actual - last_count as f64;
    let span = length - last_length;
    if count == 0 || last_count == 0 || delta * span >= 0.0 {
        return area_step;
    }
    let estimate = length + (target - actual) * span / delta;
    if (actual - target).signum() != (last_count as f64 - target).signum() {
        // After crossing the target keep the next pass inside the bracket.
        let margin = span.abs() * 0.1;
        return estimate.clamp(
            length.min(last_length) + margin,
            length.max(last_length) - margin,
        );
    }
    // Limit extrapolation on near-flat slopes to avoid a runaway subdivision.
    estimate.clamp(length * (2.0 / 3.0), length * 1.5)
}

/// Extract a disposable layout from the solved preview field. Directions
/// follow display-triangle order on the scoped mesh. The caller only reads
/// the edit to draw its edges. Pole keys are scoped source vertices,
/// with 3/5 for active pins and 4 for released cancellation endpoints.
/// No history entry or geometry mutation.
pub fn draft(
    mesh: &RawMesh,
    options: QuadOptions,
    directions: &[DVec3],
    creases: &[[u32; 2]],
    poles: &std::collections::BTreeMap<u32, usize>,
    cancel: &std::sync::atomic::AtomicBool,
) -> Result<QuadRemeshed, &'static str> {
    if poles
        .iter()
        .any(|(&v, &k)| v as usize >= mesh.vertex_count() || !(3..=5).contains(&k))
        || directions.len() != mesh.triangle_count()
        || creases
            .iter()
            .flatten()
            .any(|&v| v as usize >= mesh.vertex_count())
    {
        return Err("Draft field does not match mesh");
    }
    // Draft poles describe the unsplit field. Match its scale without
    // introducing diagonal edges into the pole valence checks.
    let mut options = options;
    if options.output == QuadOutput::Triangles {
        options.output = QuadOutput::Quads;
        if let QuadTarget::Count(n) = options.target {
            options.target = QuadTarget::Count(n.div_ceil(2));
        }
    }
    let selected = mesh.selected_count() > 0;
    let rows = (0..mesh.face_count())
        .map(|f| {
            if selected && !mesh.is_selected(f) {
                KEEP
            } else {
                0
            }
        })
        .collect();
    quad_remesh_rows(
        mesh,
        options,
        rows,
        Some(&FieldInput {
            directions,
            creases,
            pins: Some(PoleConstraints {
                poles,
                cancel: Some(cancel),
            }),
        }),
        None,
    )
}

/// Quad Remesh over the faces whose `face_row` is set (0), keeping the rest
/// ([`KEEP`]): the whole mesh ([`quad_remesh_plain`]) or a selection
/// ([`quad_remesh_selected`]). Target Quads sizes to the remeshed region only.
fn quad_remesh_rows(
    mesh: &RawMesh,
    options: QuadOptions,
    face_row: Vec<u32>,
    input_field: Option<&FieldInput<'_>>,
    mirror: Option<(&RawMesh, &[usize])>,
) -> Result<QuadRemeshed, &'static str> {
    let qo = Options {
        output: Output::Quads,
        weighting: 0.0,
        variant: options.variant,
        feature_angle: options.feature_angle,
        adaptive: options.adaptive,
        symmetry: options.symmetry,
        keep_groups: options.keep_groups,
        smooth_groups: options.smooth_groups,
        freeze_border: options.freeze_border,
    };
    let run = |l: f64| {
        if input_field.and_then(|f| f.pins.as_ref()).is_some_and(|d| {
            d.cancel
                .is_some_and(|c| c.load(std::sync::atomic::Ordering::Relaxed))
        }) {
            return Err("Draft dismissed");
        }
        remesh_field(
            mesh,
            &[Target::Length(l)],
            &face_row,
            qo,
            crate::isotropic::Options::default(),
            input_field,
            options.use_density,
        )
    };
    let triangles = options.output == QuadOutput::Triangles;
    let wrap = |(mut r, checks): (Remeshed, Vec<flow_extract::Binding>)| {
        if !checks.is_empty()
            && let Some((original, axes)) = mirror
        {
            return finish_mirror(original, mesh, &r.edit, axes, triangles, checks);
        }
        if triangles {
            triangulate_edit(mesh, &mut r.edit, mirror.map_or(&[][..], |(_, axes)| axes))?;
            if let Some((original, axes)) = mirror {
                return finish_mirror(original, mesh, &r.edit, axes, true, Vec::new());
            }
        }
        let quads = r.edit.added_faces.iter().filter(|f| f.len() == 4).count();
        Ok(QuadRemeshed {
            faces: r.edit.added_faces.len(),
            quads,
            open_edges: r.open_edges,
            edit: r.edit,
        })
    };
    match options.target {
        QuadTarget::Length(l) if l > 0.0 => wrap(run(l)?),
        QuadTarget::Length(_) => Err("Quad Remesh: Edge Length Must Be Positive"),
        QuadTarget::Count(0) if triangles => Err("Quad Remesh: Target Triangles Must Be Positive"),
        QuadTarget::Count(0) => Err("Quad Remesh: Target Quads Must Be Positive"),
        QuadTarget::Count(n) => {
            let area = mesh_area(mesh, &face_row, options.use_density);
            if area <= 0.0 {
                return Err("Quad Remesh: Nothing To Remesh");
            }
            let want = n as f64;
            let copies = mirror.map_or(1, |(_, axes)| 1 << axes.len());
            let factor = if triangles { 2 * copies } else { copies };
            let mut l = (area * factor as f64 / want).sqrt();
            let mut best: Option<QuadRemeshed> = None;
            let mut best_err = f64::INFINITY;
            let mut previous = None;
            for pass in 1..=8 {
                let mut timer = StageClock::start();
                if timer.0.is_some() {
                    eprintln!("[quad] start pass={pass} target={n} length={l}");
                }
                let made = match run(l).and_then(wrap) {
                    Ok(result) => result,
                    Err(_) if triangles && best.is_some() => break,
                    Err(_)
                        if input_field.and_then(|f| f.pins.as_ref()).is_some_and(|d| {
                            !d.poles.is_empty()
                                && !d
                                    .cancel
                                    .is_some_and(|c| c.load(std::sync::atomic::Ordering::Relaxed))
                        }) && best.is_some() =>
                    {
                        break;
                    }
                    Err(reason) => return Err(reason),
                };
                let count = if triangles { made.faces } else { made.quads };
                timer.lap(format_args!(
                    "pass={pass} output={:?} count={count}",
                    options.output
                ));
                let err = (count as f64 - want).abs() / want;
                if err < best_err {
                    best_err = err;
                    best = Some(made);
                }
                if best_err <= 0.05 {
                    break;
                }
                let next = next_length(previous, l, count, want);
                previous = Some((l, count));
                l = next;
            }
            best.ok_or("Quad Remesh: Nothing To Remesh")
        }
    }
}

/// Use the same corner fan as RawMesh::display_triangles. This preserves
/// every field edge and the displayed piecewise linear surface, including
/// nonplanar quads. Check the actual stored positions, including kept seams.
fn triangulate_edit(mesh: &RawMesh, edit: &mut Edit, axes: &[usize]) -> Result<(), &'static str> {
    let point = |id: u32| {
        let i = id as usize;
        let p = if i < mesh.vertex_count() {
            mesh.positions()[i]
        } else {
            edit.added_points[i - mesh.vertex_count()]
        };
        DVec3::from_array(p.map(f64::from))
    };
    if edit.added_faces.is_empty() {
        return Err("Quad Remesh: Nothing To Remesh");
    }
    let mut out = Vec::with_capacity(edit.added_faces.len() * 2);
    for f in &mut edit.added_faces {
        // An interior diagonal on a weld plane would acquire four incident
        // triangles after reflection. Use the other diagonal in that cell.
        if f.len() == 4
            && axes
                .iter()
                .any(|&a| point(f[0])[a] == 0. && point(f[2])[a] == 0.)
        {
            f.rotate_left(1);
        }
        if axes.iter().any(|&a| {
            (2..f.len().saturating_sub(1)).any(|i| point(f[0])[a] == 0. && point(f[i])[a] == 0.)
        }) {
            return Err("Field diagonal lies on mirror seam");
        }
        if f.len() < 3 {
            return Err("Incomplete field face");
        }
        let a = point(f[0]);
        for pair in f[1..].windows(2) {
            let normal = (point(pair[0]) - a).cross(point(pair[1]) - a);
            if !normal.is_finite() || normal.length_squared() == 0.0 {
                return Err("Degenerate field triangle");
            }
            out.push(vec![f[0], pair[0], pair[1]]);
        }
    }
    edit.added_faces = out;
    Ok(())
}

/// Split before reflection so both sides use the same physical diagonal.
fn symmetric_remesh(
    mesh: &RawMesh,
    options: QuadOptions,
    axes: &[usize],
    mut guides: Option<GuideField>,
) -> Result<QuadRemeshed, &'static str> {
    let clipped = clip_region(mesh, axes, options.use_density, guides.as_mut())?;
    let field = guides.as_ref().and_then(GuideField::input);
    if options.output == QuadOutput::Triangles || field.as_ref().is_some_and(|f| f.pins.is_some()) {
        return quad_remesh_rows(
            &clipped,
            options,
            vec![0; clipped.face_count()],
            field.as_ref(),
            Some((mesh, axes)),
        );
    }
    let got = quad_remesh_rows(
        &clipped,
        options,
        vec![0; clipped.face_count()],
        field.as_ref(),
        None,
    )?;
    finish_mirror(mesh, &clipped, &got.edit, axes, false, Vec::new())
}

fn finish_mirror(
    mesh: &RawMesh,
    clipped: &RawMesh,
    patch: &Edit,
    axes: &[usize],
    triangles: bool,
    mut checks: Vec<flow_extract::Binding>,
) -> Result<QuadRemeshed, &'static str> {
    let (mut verts, mut faces, map) = surface_of(clipped, patch);
    for check in &mut checks {
        *check = check.remap(|v| map.get(&v).copied())?;
    }
    drop(map);
    let pinned_triangles = triangles && !checks.is_empty();
    if faces.is_empty() {
        return Err("Quad Remesh: Nothing To Remesh");
    }
    // The clean clipped half carries its seam exactly on each plane; reflect it
    // across every enabled plane and weld the seam — exact by construction —
    // then cap the small quad holes left where planes meet.
    mirror_weld(&mut verts, &mut faces, axes, &mut checks, pinned_triangles)?;
    cap_holes(&mut verts, &mut faces, triangles);
    for check in checks {
        check.verify(
            &faces,
            verts[check.vertex as usize].to_array().map(|x| x as f32),
        )?;
    }
    let base = mesh.vertex_count() as u32;
    let removed: Vec<u32> = (0..mesh.face_count())
        .filter(|&f| mesh.is_live(f))
        .map(|f| f as u32)
        .collect();
    let mut edit = Edit {
        removed,
        added_points: verts
            .iter()
            .map(|q| [q.x as f32, q.y as f32, q.z as f32])
            .collect(),
        added_faces: faces
            .iter()
            .map(|f| f.iter().map(|&i| base + i).collect())
            .collect(),
        ..Edit::default()
    };
    if triangles {
        triangulate_edit(mesh, &mut edit, if pinned_triangles { axes } else { &[] })?;
    }
    let quads = edit.added_faces.iter().filter(|f| f.len() == 4).count();
    Ok(QuadRemeshed {
        faces: edit.added_faces.len(),
        quads,
        open_edges: open_edges(&edit.added_faces),
        edit,
    })
}

/// A coordinate of `q` by axis (0 = x, 1 = y, 2 = z).
fn axis_of(q: DVec3, a: usize) -> f64 {
    q.to_array()[a]
}

/// Reflects the clipped half across each enabled plane in turn and welds the
/// seam. Every seam vertex sits exactly on its plane (`coord == 0`), so it is
/// shared between the half and its reflection — the weld — not duplicated;
/// every other vertex gets a reflected twin. Reflected faces are wound in
/// reverse, since a reflection flips orientation. Axes fold one after another,
/// so X+Y doubles twice and the corner vertex, on both planes, welds once.
fn mirror_weld(
    verts: &mut Vec<DVec3>,
    faces: &mut Vec<Vec<u32>>,
    axes: &[usize],
    checks: &mut Vec<flow_extract::Binding>,
    keep_diagonal: bool,
) -> Result<(), &'static str> {
    for &a in axes {
        let n = verts.len();
        // Each current vertex to its reflection: itself when it lies on the
        // plane (shared), otherwise a fresh mirrored vertex.
        let mut twin = vec![0u32; n];
        for (i, slot) in twin.iter_mut().enumerate() {
            if verts[i].to_array()[a] == 0.0 {
                *slot = i as u32;
            } else {
                let mut r = verts[i].to_array();
                r[a] = -r[a];
                verts.push(DVec3::from_array(r));
                *slot = verts.len() as u32 - 1;
            }
        }
        for i in 0..checks.len() {
            let mut reflected = checks[i].remap(|v| twin.get(v as usize).copied())?;
            if reflected.vertex == checks[i].vertex {
                return Err("Pole constraint touches the mirror seam.");
            }
            reflected.target[a] = -reflected.target[a];
            checks.push(reflected);
        }
        let mirrored: Vec<Vec<u32>> = faces
            .iter()
            .map(|f| {
                let mut copy: Vec<_> = f.iter().rev().map(|&v| twin[v as usize]).collect();
                // Verify mirrored quad fans before splitting. Preserve corner zero
                // so a reflected face subsequently uses the reflected diagonal.
                if keep_diagonal {
                    copy.rotate_right(1);
                }
                copy
            })
            .collect();
        faces.extend(mirrored);
    }
    Ok(())
}

/// Snaps the quad patch's open boundary exactly onto the symmetry plane(s).
/// QuadriFlow drops the unpaired border quads, so the boundary loop sits a row
/// short of the clip; moving each boundary vertex onto its plane stretches the
/// last quad row to meet it — no new faces, so nothing folds over the patch.
/// Each vertex snaps to the *single* plane of its smallest enabled coordinate,
/// never to two at once: forcing a corner vertex onto both planes would pile
/// several onto the join line and the mirror would weld them four ways. So the
/// X-arc goes to X, the Y-arc to Y, and where they meet the mirror leaves a
/// small quad hole that `cap_holes` closes with one quad. On a single plane
/// every seam point snaps to it and there is no join, hence no hole.
fn close_to_plane(cpos: &mut [DVec3], faces: &[Vec<u32>], symmetry: [bool; 3]) {
    let axes: Vec<usize> = (0..3).filter(|&a| symmetry[a]).collect();
    if axes.is_empty() {
        return;
    }
    // Undirected uses, and the open boundary directed as its one face winds it.
    let mut uses: HashMap<(u32, u32), i32> = HashMap::new();
    for f in faces.iter() {
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            *uses.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    let mut next: HashMap<u32, u32> = HashMap::new();
    for f in faces.iter() {
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            if uses[&(a.min(b), a.max(b))] == 1 {
                next.insert(a, b);
            }
        }
    }
    let mut seen: HashSet<u32> = HashSet::new();
    let starts: Vec<u32> = next.keys().copied().collect();
    for s in starts {
        if seen.contains(&s) {
            continue;
        }
        let mut loop_v = Vec::new();
        let mut cur = s;
        while seen.insert(cur) {
            loop_v.push(cur);
            match next.get(&cur) {
                Some(&n) => cur = n,
                None => break,
            }
            if cur == s {
                break;
            }
        }
        let n = loop_v.len();
        if n < 2 {
            continue;
        }
        // Per-vertex nearest plane zigzags where two arcs meet (|x| ≈ |y|), and
        // a doubled-back arc would fold under the mirror. Majority-smooth the
        // labels around the loop into contiguous arcs, one transition per
        // corner, so the mirror leaves one clean quad hole there to cap.
        let mut label: Vec<usize> = loop_v
            .iter()
            .map(|&v| {
                let r = cpos[v as usize].to_array();
                *axes
                    .iter()
                    .min_by(|&&a, &&b| r[a].abs().total_cmp(&r[b].abs()))
                    .unwrap()
            })
            .collect();
        if axes.len() > 1 {
            for _ in 0..3 {
                let prev = label.clone();
                for i in 0..n {
                    let mut vote = [0usize; 3];
                    for d in [n - 2, n - 1, 0, 1, 2] {
                        vote[prev[(i + d) % n]] += 1;
                    }
                    let a = (0..3).max_by_key(|&a| vote[a]).unwrap();
                    if vote[a] > 2 {
                        label[i] = a;
                    }
                }
            }
        }
        for (i, &v) in loop_v.iter().enumerate() {
            let mut r = cpos[v as usize].to_array();
            r[label[i]] = 0.0;
            cpos[v as usize] = DVec3::from_array(r);
        }
    }
}

/// Closes the open holes the mirror leaves where symmetry planes meet. Each
/// boundary vertex snaps to one plane, so at a join (a quadrant corner, an
/// octant corner) the arcs do not share a vertex; mirroring the open join edge
/// across the planes rings the corner with a small loop — four edges at a
/// quadrant corner. Each such loop is filled with quads: a four-loop takes one
/// quad, a longer even loop a fan of quads around its centroid. The result is
/// watertight and all-quad, the corner a clean cap.
fn cap_holes(verts: &mut Vec<DVec3>, faces: &mut Vec<Vec<u32>>, triangles: bool) {
    let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
    for f in faces.iter() {
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            *uses.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    // Each open edge, directed as the one face using it winds it: b → a, so a
    // cap walks the hole the opposite way and winds outward like its neighbour.
    let mut next: HashMap<u32, u32> = HashMap::new();
    for f in faces.iter() {
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            if uses[&(a.min(b), a.max(b))] == 1 {
                next.insert(b, a);
            }
        }
    }
    let mut seen: HashSet<u32> = HashSet::new();
    let mut starts: Vec<u32> = next.keys().copied().collect();
    if triangles {
        starts.sort_unstable();
    }
    let mut caps: Vec<Vec<u32>> = Vec::new();
    for s in starts {
        if seen.contains(&s) {
            continue;
        }
        let mut loop_v = Vec::new();
        let mut cur = s;
        while seen.insert(cur) {
            loop_v.push(cur);
            match next.get(&cur) {
                Some(&n) => cur = n,
                None => break,
            }
            if cur == s {
                break;
            }
        }
        let n = loop_v.len();
        if triangles && n >= 4 && n % 2 == 0 && cur == s {
            // A diagonal across a multi-plane corner can break reflection
            // symmetry. A centre fan is invariant under axis reflections.
            let centre = loop_v.iter().map(|&v| verts[v as usize]).sum::<DVec3>() / n as f64;
            let ci = verts.len() as u32;
            verts.push(centre);
            for i in 0..n {
                caps.push(vec![ci, loop_v[i], loop_v[(i + 1) % n]]);
            }
        } else if n == 4 {
            caps.push(loop_v);
        } else if n >= 6 && n % 2 == 0 {
            let c = loop_v.iter().map(|&v| verts[v as usize]).sum::<DVec3>() / n as f64;
            verts.push(c);
            let ci = verts.len() as u32 - 1;
            for k in 0..n / 2 {
                let (a, b, d) = (loop_v[2 * k], loop_v[2 * k + 1], loop_v[(2 * k + 2) % n]);
                caps.push(vec![ci, a, b, d]);
            }
        }
    }
    faces.extend(caps);
}

/// Clips the mesh's live faces (fanned to triangles) to the side where each
/// enabled axis is ≥ 0, inserting exact plane points on the cut (shared
/// between neighbours), so the kept region carries an open boundary lying on
/// each plane — the seam to mirror. Every kept face is wholly on the kept
/// side, its cut edge exactly on the plane.
fn clip_region(
    mesh: &RawMesh,
    axes: &[usize],
    use_density: bool,
    mut guides: Option<&mut GuideField>,
) -> Result<RawMesh, &'static str> {
    let p = mesh.positions();
    let mut verts: Vec<DVec3> = p
        .iter()
        .map(|q| DVec3::from_array(q.map(f64::from)))
        .collect();
    let mut tris: Vec<[u32; 3]> = Vec::new();
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let c = mesh.face(f);
        for i in 1..c.len().saturating_sub(1) {
            tris.push([c[0], c[i], c[i + 1]]);
        }
    }
    let mut paint = use_density.then(|| {
        (0..verts.len())
            .map(|i| mesh.density(i as u32))
            .collect::<Vec<_>>()
    });
    for &a in axes {
        tris = clip_axis(&mut verts, &tris, a, paint.as_mut(), guides.as_deref_mut());
    }
    if tris.is_empty() {
        return Err("Quad Remesh: Nothing To Remesh");
    }
    let mut m = RawMesh::new("clip");
    for (i, q) in verts.iter().enumerate() {
        m.add_vertex_with_density(
            [q.x as f32, q.y as f32, q.z as f32],
            paint.as_ref().map_or(0.5, |p| p[i]),
        );
    }
    for t in &tris {
        m.add_face(&[t[0], t[1], t[2]]);
    }
    Ok(m)
}

/// Clips `tris` to the side where axis `a` is ≥ 0, appending exact plane points
/// to `verts`; a crossing edge's point is cached by its undirected edge, so
/// adjacent triangles share it (no cracks, and the cut edges land exactly on
/// the plane). The far side is dropped.
fn clip_axis(
    verts: &mut Vec<DVec3>,
    tris: &[[u32; 3]],
    a: usize,
    mut paint: Option<&mut Vec<f32>>,
    mut guides: Option<&mut GuideField>,
) -> Vec<[u32; 3]> {
    let mut on_edge: HashMap<(u32, u32), u32> = HashMap::new();
    let mut out: Vec<[u32; 3]> = Vec::new();
    let previous = guides.as_mut().map(|g| std::mem::take(&mut g.directions));
    let mut emit = |id: usize, tri| {
        out.push(tri);
        if let (Some(g), Some(source)) = (guides.as_mut(), previous.as_ref()) {
            g.directions.push(source[id]);
        }
    };
    for (id, t) in tris.iter().enumerate() {
        let d = t.map(|v| axis_of(verts[v as usize], a));
        let plus = d.iter().filter(|&&x| x > 0.0).count();
        let minus = d.iter().filter(|&&x| x < 0.0).count();
        if minus == 0 {
            // Wholly on the kept side (vertices on the plane count as kept).
            emit(id, *t);
            continue;
        }
        if plus == 0 {
            // Wholly on the far side: dropped.
            continue;
        }
        let mut poly: Vec<u32> = Vec::new();
        for i in 0..3 {
            let (va, vb) = (t[i], t[(i + 1) % 3]);
            let (da, db) = (d[i], d[(i + 1) % 3]);
            if da >= 0.0 {
                poly.push(va);
            }
            if da != 0.0 && db != 0.0 && (da > 0.0) != (db > 0.0) {
                let key = (va.min(vb), va.max(vb));
                let pt = *on_edge.entry(key).or_insert_with(|| {
                    let tt = da / (da - db);
                    if let Some(values) = paint.as_deref_mut() {
                        let left = values[va as usize];
                        let right = values[vb as usize];
                        values.push(left + (right - left) * tt as f32);
                    }
                    let q = verts[va as usize] + (verts[vb as usize] - verts[va as usize]) * tt;
                    let mut arr = q.to_array();
                    arr[a] = 0.0;
                    verts.push(DVec3::from_array(arr));
                    verts.len() as u32 - 1
                });
                poly.push(pt);
            }
        }
        for i in 1..poly.len().saturating_sub(1) {
            emit(id, [poly[0], poly[i], poly[i + 1]]);
        }
    }
    if let Some(g) = guides {
        // Clip held segments through the very same cached cut vertices.
        g.creases.retain_mut(|edge| {
            let [u, v] = *edge;
            let [x, y] = edge.map(|i| axis_of(verts[i as usize], a));
            if x >= 0. && y >= 0. {
                return true;
            }
            let Some(&cut) = on_edge.get(&(u.min(v), u.max(v))) else {
                return false;
            };
            edge[usize::from(y < 0.)] = cut;
            true
        });
    }
    out
}

/// A remesh result's added faces as a compact world-coordinate quad surface:
/// kept corners take the input mesh's points, new corners the added points.
fn surface_of(input: &RawMesh, edit: &Edit) -> (Vec<DVec3>, Vec<Vec<u32>>, HashMap<u32, u32>) {
    let base = input.vertex_count() as u32;
    let ip = input.positions();
    let at = |c: u32| -> DVec3 {
        if c < base {
            DVec3::from_array(ip[c as usize].map(f64::from))
        } else {
            DVec3::from_array(edit.added_points[(c - base) as usize].map(f64::from))
        }
    };
    let mut map: HashMap<u32, u32> = HashMap::new();
    let mut verts: Vec<DVec3> = Vec::new();
    let mut faces: Vec<Vec<u32>> = Vec::new();
    for f in &edit.added_faces {
        let nf: Vec<u32> = f
            .iter()
            .map(|&c| {
                *map.entry(c).or_insert_with(|| {
                    verts.push(at(c));
                    verts.len() as u32 - 1
                })
            })
            .collect();
        faces.push(nf);
    }
    (verts, faces, map)
}

/// Edges used by other than two faces in a set of faces.
fn open_edges(faces: &[Vec<u32>]) -> usize {
    let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
    for f in faces {
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            *uses.entry((a.min(b), a.max(b))).or_default() += 1;
        }
    }
    uses.values().filter(|&&u| u != 2).count()
}

/// Estimate count from area weighted by inverse squared target spacing.
/// Uniform paint cancels in count mode, leaving the requested global count.
fn mesh_area(mesh: &RawMesh, face_row: &[u32], use_density: bool) -> f64 {
    let p = mesh.positions();
    let at = |v: u32| DVec3::from_array(p[v as usize].map(f64::from));
    let mut a = 0.0;
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f) && face_row[f] != KEEP) {
        let c = mesh.face(f);
        for i in 1..c.len().saturating_sub(1) {
            let weight = if use_density {
                let mean = [c[0], c[i], c[i + 1]]
                    .map(|v| f64::from(mesh.density(v)))
                    .iter()
                    .sum::<f64>()
                    / 3.;
                (4. * (mean - 0.5)).exp2()
            } else {
                1.
            };
            a += weight
                * 0.5
                * (at(c[i]) - at(c[0]))
                    .cross(at(c[i + 1]) - at(c[0]))
                    .length();
        }
    }
    a
}

fn newell(f: &[u32], pos: &[DVec3]) -> DVec3 {
    let mut nn = DVec3::ZERO;
    for i in 0..f.len() {
        nn += pos[f[i] as usize].cross(pos[f[(i + 1) % f.len()] as usize]);
    }
    nn.normalize_or_zero()
}

/// Follow the ordered corners back through stitching. A cut or replaced
/// face cannot be assigned a parent from its position in the output.
fn split_parent(
    child: &[Corner],
    split: &[Vec<u32>],
    parents: &[Vec<u32>],
) -> Option<(usize, usize, usize)> {
    let mut matches = split
        .iter()
        .enumerate()
        .filter(|(_, f)| f.iter().copied().map(Corner::New).eq(child.iter().copied()));
    let (index, _) = matches.next()?;
    if matches.next().is_some() {
        return None;
    }
    let mut k = index;
    for (i, f) in parents.iter().enumerate() {
        if k < f.len() {
            return Some((index, i, k));
        }
        k -= f.len();
    }
    None
}

// Distance from the same source witness to the entire stage mesh, including
// unrelated faces that may be nearer than the eventual winning child's parent.
fn trace_gap(stage: &str, q: DVec3, faces: &[Vec<u32>], pos: &[DVec3]) {
    let mut best = (f64::INFINITY, None);
    for (id, f) in faces.iter().enumerate() {
        for pair in f[1..].windows(2) {
            let [a, b, c] = [f[0], pair[0], pair[1]].map(|i| pos[i as usize]);
            if (b - a).cross(c - a).length_squared() == 0. {
                continue;
            }
            let d = q.distance(forge_geom::closest::closest_on_triangle(q, a, b, c).0);
            if d < best.0 {
                best = (d, Some(id));
            }
        }
    }
    eprintln!(
        "[trace] forward {stage} witness={q:?} gap={} face={:?}",
        best.0, best.1
    );
}

// Strict polygon interiors include internal fan diagonals. These fixed
// probes are samples, not certified bounds on an entire stage.
fn probe_face(label: &str, points: &[DVec3], distance: &impl Fn(DVec3) -> f64) -> [f64; 3] {
    let mut peaks = [0.0_f64; 3];
    for (i, &a) in points.iter().enumerate() {
        let b = points[(i + 1) % points.len()];
        let edge = (1..64)
            .map(|k| distance(a.lerp(b, k as f64 / 64.)))
            .fold(0.0_f64, f64::max);
        let corner = distance(a);
        peaks[0] = peaks[0].max(corner);
        peaks[1] = peaks[1].max(edge);
        eprintln!(
            "[trace] {label} corner={i} xyz={a:?} distance={corner:.6} edge_length={:.6} edge_interior={edge:.6}",
            a.distance(b)
        );
    }
    let a = points[0];
    for (t, pair) in points[1..].windows(2).enumerate() {
        for i in 0..64 {
            for j in 0..64 - i {
                if (j == 0 && t == 0) || (i == 0 && t + 3 == points.len()) || i + j == 0 {
                    continue;
                }
                let p = a + (pair[0] - a) * (i as f64 / 64.) + (pair[1] - a) * (j as f64 / 64.);
                peaks[2] = peaks[2].max(distance(p));
            }
        }
    }
    eprintln!(
        "[trace] {label} corner_max={} edge_interior_max={} face_interior_max={}",
        peaks[0], peaks[1], peaks[2]
    );
    peaks
}

#[allow(clippy::too_many_arguments)]
fn trace_child(
    id: usize,
    joined: &[Vec<Corner>],
    split: &[Vec<u32>],
    parents: &[Vec<u32>],
    trace: &extract::Trace,
    raw: &[DVec3],
    pos: &[DVec3],
    distance: &impl Fn(DVec3) -> f64,
) {
    let Some((index, parent, k)) = joined.get(id).and_then(|f| split_parent(f, split, parents))
    else {
        eprintln!("[trace] output={id} no unique unchanged child");
        return;
    };
    let Some(origin) = trace.loops.iter().find(|l| l.polygons.contains(&parent)) else {
        return;
    };
    let f = &parents[parent];
    let stage = if origin.hole { "hole-fill" } else { "regular" };
    eprintln!(
        "[trace] output={id} split={index} parent={parent} corner={k} stage={stage} loop={:?} parent_ids={f:?} child_ids={:?}",
        origin.corners, split[index]
    );
    let points = |ids: &[u32], p: &[DVec3]| ids.iter().map(|&v| p[v as usize]).collect::<Vec<_>>();
    for (i, &v) in origin.corners.iter().enumerate() {
        let next = origin.corners[(i + 1) % origin.corners.len()];
        let j = v as usize;
        eprintln!(
            "[trace] cluster={v} members={} radius={:.6} field_size={:.6} snap_move={:.6} next={next} linked_before_snap={}",
            trace.members[j],
            trace.radii[j],
            trace.sizes[j],
            trace.centres[j].distance(raw[j]),
            trace.links[j].contains(&next)
        );
    }
    probe_face(
        if origin.linked_before_snap {
            "cluster_loop"
        } else {
            "hypothetical_cluster_loop"
        },
        &points(&origin.corners, &trace.centres),
        distance,
    );
    probe_face("extracted_loop", &points(&origin.corners, raw), distance);
    probe_face("raw_parent", &points(f, raw), distance);
    let projected = points(f, pos);
    probe_face("projected_parent", &projected, distance);
    // Reconstruct the four pre-projection positions in split_faces order.
    let n = f.len();
    let centre = projected.iter().copied().sum::<DVec3>() / n as f64;
    let x = projected[k];
    let before = [
        (projected[(k + n - 1) % n] + x) * 0.5,
        x,
        (x + projected[(k + 1) % n]) * 0.5,
        centre,
    ];
    probe_face("unprojected_child", &before, distance);
    probe_face("final_child", &points(&split[index], pos), distance);
}

/// Every face into quads at its edge midpoints and middle, new points
/// projected onto the original.
fn split_faces(
    faces: &[Vec<u32>],
    pos: &mut Vec<DVec3>,
    onto: &dyn Fn(DVec3) -> DVec3,
) -> Vec<Vec<u32>> {
    split_with_mids(faces, pos, onto, HashMap::new())
}

fn split_with_mids(
    faces: &[Vec<u32>],
    pos: &mut Vec<DVec3>,
    onto: &dyn Fn(DVec3) -> DVec3,
    mut mids: HashMap<(u32, u32), u32>,
) -> Vec<Vec<u32>> {
    let trace_split = mids.is_empty() && topology_enabled();
    let mut out = Vec::with_capacity(faces.len() * 4);
    for f in faces {
        let c = pos.len() as u32;
        let m = f.iter().map(|&x| pos[x as usize]).sum::<DVec3>() / f.len() as f64;
        pos.push(onto(m));
        let e: Vec<u32> = (0..f.len())
            .map(|i| {
                let (x, y) = (f[i], f[(i + 1) % f.len()]);
                *mids.entry((x.min(y), x.max(y))).or_insert_with(|| {
                    let m = (pos[x as usize] + pos[y as usize]) * 0.5;
                    pos.push(onto(m));
                    pos.len() as u32 - 1
                })
            })
            .collect();
        for i in 0..f.len() {
            out.push(vec![e[(i + f.len() - 1) % f.len()], f[i], e[i], c]);
        }
    }
    if trace_split {
        let parents = audit_edges("before_split", faces);
        let children = audit_edges("after_split", &out);
        let mut inherited = HashSet::new();
        for (&(a, b), &count) in &parents {
            let m = mids[&(a, b)];
            for v in [a, b] {
                let key = (v.min(m), v.max(m));
                if children.get(&key) == Some(&count) {
                    inherited.insert(key);
                }
            }
        }
        eprintln!(
            "[topology] split inherited={} other={}",
            inherited.len(),
            children.len() - inherited.len()
        );
    }
    out
}

/// Mixed's Weighting: neighbouring triangles merged into quads, least fold
/// first, while the fold is under 40° × (50 − W)/50 (W from 0 to 100: none
/// from 50 up) and the quad's corners stay between 30° and 150°.
fn merge(faces: Vec<Vec<u32>>, pos: &[DVec3], weighting: f64) -> Vec<Vec<u32>> {
    let limit = 40.0 * (50.0 - weighting.clamp(0.0, 100.0)) / 50.0;
    if limit <= 0.0 {
        return faces;
    }
    let tnorm = |f: &Vec<u32>| newell(f, pos);
    let mut ef: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (fi, f) in faces.iter().enumerate() {
        if f.len() == 3 {
            for i in 0..3 {
                let (x, y) = (f[i], f[(i + 1) % 3]);
                ef.entry((x.min(y), x.max(y))).or_default().push(fi);
            }
        }
    }
    let mut cand: Vec<(f64, usize, usize, [u32; 4])> = Vec::new();
    for (&(x, y), l) in &ef {
        if l.len() != 2 {
            continue;
        }
        let (f0, f1) = (&faces[l[0]], &faces[l[1]]);
        let fold = tnorm(f0).angle_between(tnorm(f1)).to_degrees();
        if fold > limit {
            continue;
        }
        let (Some(i0), Some(i1)) = (
            (0..3).find(|&i| f0[i] != x && f0[i] != y),
            (0..3).find(|&i| f1[i] != x && f1[i] != y),
        ) else {
            continue;
        };
        let (c, d) = (f0[i0], f1[i1]);
        let quad = [c, f0[(i0 + 1) % 3], d, f0[(i0 + 2) % 3]];
        let qp = quad.map(|v| pos[v as usize]);
        let convex = (0..4).all(|k| {
            let ang = (qp[(k + 3) % 4] - qp[k])
                .angle_between(qp[(k + 1) % 4] - qp[k])
                .to_degrees();
            (30.0..=150.0).contains(&ang)
        });
        if c != d && convex {
            cand.push((fold, l[0], l[1], quad));
        }
    }
    cand.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
    let mut gone = vec![false; faces.len()];
    let mut add: Vec<Vec<u32>> = Vec::new();
    for (_, a, b, quad) in cand {
        if !gone[a] && !gone[b] {
            gone[a] = true;
            gone[b] = true;
            add.push(quad.to_vec());
        }
    }
    let mut out: Vec<Vec<u32>> = faces
        .into_iter()
        .zip(gone)
        .filter(|(_, g)| !g)
        .map(|(f, _)| f)
        .collect();
    out.extend(add);
    out
}

/// Each row's figures: a face's row is the row of the original triangle
/// nearest its middle; an original point's, its first triangle's.
#[allow(clippy::too_many_arguments)]
fn figures(
    faces: &[Vec<Corner>],
    new: &[DVec3],
    at: &dyn Fn(u32) -> DVec3,
    rtris: &[[u32; 3]],
    rrow: &[u32],
    nrows: usize,
    bvh: &TriangleBvh,
    p: &[[f32; 3]],
    original: &[u32],
    reach: f64,
) -> Vec<RowFigures> {
    let pos = |c: Corner| match c {
        Corner::Kept(pl) => at(pl),
        Corner::New(i) => new[i as usize],
    };
    // Original triangles (by vertex) to rows: the region's triangles in the
    // same order, degenerate ones dropped from `rtris`, so by nearest place.
    let mut tri_row: Vec<u32> = Vec::with_capacity(original.len() / 3);
    {
        let mut k = 0usize;
        for t in original.chunks(3) {
            let r = rrow.get(k).copied().unwrap_or(0);
            tri_row.push(r);
            let pl = rtris.get(k);
            let same = pl.is_some_and(|pl| {
                let q = t
                    .iter()
                    .map(|&v| DVec3::from_array(p[v as usize].map(f64::from)))
                    .collect::<Vec<_>>();
                (q[0] - at(pl[0])).length() < 1e-9 && (q[1] - at(pl[1])).length() < 1e-9
            });
            if same {
                k += 1;
            }
        }
    }
    let mut rows = vec![RowFigures::default(); nrows];
    let mut dist: Vec<Vec<f64>> = vec![Vec::new(); nrows];
    let mut edges: Vec<Vec<f64>> = vec![Vec::new(); nrows];
    let mut flat: Vec<u32> = Vec::new();
    let mut idx: HashMap<Corner, u32> = HashMap::new();
    let mut pts: Vec<[f32; 3]> = Vec::new();
    for f in faces {
        let m = f.iter().map(|&c| pos(c)).sum::<DVec3>() / f.len() as f64;
        let (d, r) = bvh
            .nearest(p, original, m, reach)
            .map_or((reach, 0), |h| (h.distance, tri_row[h.triangle as usize]));
        let r = r as usize;
        rows[r].faces += 1;
        dist[r].push(d);
        for i in 0..f.len() {
            let (a, b) = (f[i], f[(i + 1) % f.len()]);
            if a < b {
                edges[r].push((pos(a) - pos(b)).length());
            }
        }
        let ids: Vec<u32> = f
            .iter()
            .map(|&c| {
                *idx.entry(c).or_insert_with(|| {
                    let q = pos(c);
                    pts.push([q.x as f32, q.y as f32, q.z as f32]);
                    pts.len() as u32 - 1
                })
            })
            .collect();
        for i in 1..ids.len() - 1 {
            flat.extend_from_slice(&[ids[0], ids[i], ids[i + 1]]);
        }
    }
    let nb = TriangleBvh::build(&pts, &flat);
    let mut back: Vec<Vec<f64>> = vec![Vec::new(); nrows];
    let mut seen = std::collections::HashSet::new();
    for (t, &r) in rtris.iter().zip(rrow) {
        for &pl in t {
            if seen.insert(pl) {
                let d = nb
                    .nearest(&pts, &flat, at(pl), reach)
                    .map_or(reach, |h| h.distance);
                back[r as usize].push(d);
            }
        }
    }
    let spread = |d: &[f64]| {
        if d.is_empty() {
            (0.0, 0.0)
        } else {
            (
                d.iter().copied().fold(0.0, f64::max),
                d.iter().sum::<f64>() / d.len() as f64,
            )
        }
    };
    for r in 0..nrows {
        (rows[r].worst, rows[r].average) = spread(&dist[r]);
        (rows[r].back_worst, rows[r].back_average) = spread(&back[r]);
        let e = &mut edges[r];
        e.sort_by(f64::total_cmp);
        if !e.is_empty() {
            rows[r].shortest = e[0];
            rows[r].median = e[e.len() / 2];
            rows[r].longest = e[e.len() - 1];
        }
    }
    rows
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn audit_separates_self_loops_and_over_shared_edges() {
        let faces = [vec![0, 1, 2], vec![1, 0, 3], vec![0, 1, 4], vec![5, 5, 6]];
        let edges = audit_edges("fixture", &faces);
        assert_eq!(edges.len(), 8);
        assert_eq!(edges[&(0, 1)], 3);
        assert_eq!(edges[&(5, 5)], 1);
        assert!(!edges.contains_key(&(5, 6)));
    }

    #[test]
    fn split_doubles_boundary_without_creating_internal_defects() {
        let mut pos = vec![DVec3::ZERO, DVec3::X, DVec3::Y];
        let faces = split_faces(&[vec![0, 1, 2]], &mut pos, &|v| v);
        let edges = audit_edges("children", &faces);
        assert_eq!(edges.len(), 6);
        assert!(edges.values().all(|&n| n == 1));
    }

    #[test]
    fn fallback_bend_refinement_grades_out_to_flat_cells() {
        let adj = [vec![1], vec![0, 2], vec![1, 3], vec![2, 4], vec![3]];
        let mut n = [DVec3::Z; 5];
        n[0] = DVec3::X;
        assert_eq!(
            fallback_sizes(&[40.; 5], &n, &adj, 32., 10.),
            [16., 16., 18., 20.25, 22.78125]
        );
        assert_eq!(
            fallback_sizes(&[40.; 5], &[DVec3::Z; 5], &adj, 32., 10.),
            [32.; 5]
        );
    }

    #[test]
    fn fallback_bend_crosses_fine_cells_without_spreading_their_size() {
        let adj = [vec![1], vec![0, 2], vec![1, 3], vec![2]];
        let sizes = [4., 6., 5., 40.];
        let n = [DVec3::X, DVec3::Z, DVec3::Z, DVec3::Z];
        assert_eq!(
            fallback_sizes(&sizes, &n, &adj, 32., 10.),
            [4., 6., 5., 20.25]
        );
        assert_eq!(
            fallback_sizes(&sizes, &[DVec3::Z; 4], &adj, 32., 10.),
            [4., 6., 5., 32.]
        );
    }

    #[test]
    fn fallback_bend_respects_spacing_and_preserves_fine_targets() {
        let adj = [vec![1], vec![0]];
        let n = [DVec3::X, DVec3::Y];
        assert_eq!(fallback_sizes(&[30., 4.], &n, &adj, 24., 18.), [18., 4.]);
    }

    #[test]
    fn fallback_limit_tracks_active_rows_and_subdivision_spacing() {
        assert_eq!(
            fallback_ceiling(&[7., 8., 200., f64::INFINITY], &[1., 1., 0., 0.], 12.),
            32.
        );
        assert_eq!(fallback_ceiling(&[1.], &[10.], 12.), 24.);
        assert_eq!(fallback_ceiling(&[0.8], &[0.01], 1.2), 3.2);
    }

    #[test]
    fn routing_counts_coincident_stl_edges_only_in_the_active_region() {
        let mut mesh = RawMesh::new("three sheets");
        for tip in [[0., 1., 0.], [0., -1., 0.], [0., 0., 1.]] {
            let a = mesh.add_vertex([0., 0., 0.]);
            let b = mesh.add_vertex([1., 0., 0.]);
            let c = mesh.add_vertex(tip);
            assert!(mesh.add_face(&[a, b, c]));
        }
        let (places, _) = mesh.coincident_groups();
        assert_eq!(edge_topology(&mesh, &places, &[0, 1, 0]), (true, 7));
        assert_eq!(edge_topology(&mesh, &places, &[0, KEEP, 0]), (false, 7));
    }

    #[test]
    fn open_and_closed_manifold_edges_remain_eligible_for_flow() {
        let mut mesh = RawMesh::new("tetrahedron");
        for v in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]] {
            mesh.add_vertex(v);
        }
        let (places, _) = mesh.coincident_groups();
        assert!(mesh.add_face(&[0, 1, 2]));
        assert_eq!(edge_topology(&mesh, &places, &[0]), (false, 3));
        for face in [[1, 0, 3], [2, 1, 3], [0, 2, 3]] {
            assert!(mesh.add_face(&face));
        }
        assert_eq!(edge_topology(&mesh, &places, &[0; 4]), (false, 0));
    }

    /// A sphere of radius 10 from a cube's faces, an n × n grid each.
    fn sphere(n: usize) -> RawMesh {
        let mut pts: Vec<[f32; 3]> = Vec::new();
        let mut map: HashMap<[i64; 3], u32> = HashMap::new();
        let mut faces: Vec<Vec<u32>> = Vec::new();
        let axes = [
            (DVec3::X, DVec3::Y, DVec3::Z),
            (-DVec3::X, DVec3::Z, DVec3::Y),
            (DVec3::Y, DVec3::Z, DVec3::X),
            (-DVec3::Y, DVec3::X, DVec3::Z),
            (DVec3::Z, DVec3::X, DVec3::Y),
            (-DVec3::Z, DVec3::Y, DVec3::X),
        ];
        for (nrm, a, b) in axes {
            let mut id = |i: usize, j: usize| {
                let q = nrm
                    + a * (2.0 * i as f64 / n as f64 - 1.0)
                    + b * (2.0 * j as f64 / n as f64 - 1.0);
                let key = (q * 1e6).round().as_i64vec3().to_array();
                *map.entry(key).or_insert_with(|| {
                    let s = q.normalize() * 10.0;
                    pts.push([s.x as f32, s.y as f32, s.z as f32]);
                    pts.len() as u32 - 1
                })
            };
            for i in 0..n {
                for j in 0..n {
                    let (p00, p10, p11, p01) =
                        (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
                    faces.push(vec![p00, p10, p11]);
                    faces.push(vec![p00, p11, p01]);
                }
            }
        }
        for f in &mut faces {
            let [a, b, c] =
                [f[0], f[1], f[2]].map(|v| DVec3::from_array(pts[v as usize].map(f64::from)));
            if (b - a).cross(c - a).dot(a) < 0.0 {
                f.swap(1, 2);
            }
        }
        let mut m = RawMesh::new("sphere");
        for q in pts {
            m.add_vertex(q);
        }
        for f in faces {
            m.add_face(&f);
        }
        m
    }

    /// A flat square grid of `n` × `n` cells over `[−s, s]²` with a Gaussian
    /// bump of height `h` and width `w` at the centre: near-flat (low
    /// curvature) at the rim, sharply curved in the middle, sampled evenly.
    fn grid_bump(n: usize, s: f64, h: f64, w: f64) -> RawMesh {
        let mut m = RawMesh::new("bump");
        let z = |x: f64, y: f64| h * (-(x * x + y * y) / (w * w)).exp();
        for j in 0..=n {
            for i in 0..=n {
                let x = -s + 2.0 * s * i as f64 / n as f64;
                let y = -s + 2.0 * s * j as f64 / n as f64;
                m.add_vertex([x as f32, y as f32, z(x, y) as f32]);
            }
        }
        let id = |i: usize, j: usize| (j * (n + 1) + i) as u32;
        for j in 0..n {
            for i in 0..n {
                let (a, b, c, d) = (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
                m.add_face(&[a, b, c]);
                m.add_face(&[a, c, d]);
            }
        }
        m
    }

    /// A radius-10 sphere with a smooth off-centre bump near +x, so it is not
    /// symmetric about any axis plane — mirroring it is a real change, not a
    /// no-op as a plain sphere would be.
    fn lumpy(n: usize) -> RawMesh {
        let mut pts: Vec<[f32; 3]> = Vec::new();
        let mut map: HashMap<[i64; 3], u32> = HashMap::new();
        let mut faces: Vec<Vec<u32>> = Vec::new();
        let axes = [
            (DVec3::X, DVec3::Y, DVec3::Z),
            (-DVec3::X, DVec3::Z, DVec3::Y),
            (DVec3::Y, DVec3::Z, DVec3::X),
            (-DVec3::Y, DVec3::X, DVec3::Z),
            (DVec3::Z, DVec3::X, DVec3::Y),
            (-DVec3::Z, DVec3::Y, DVec3::X),
        ];
        let lump = DVec3::new(8.0, 3.0, 2.0);
        for (nrm, a, b) in axes {
            let mut id = |i: usize, j: usize| {
                let q = nrm
                    + a * (2.0 * i as f64 / n as f64 - 1.0)
                    + b * (2.0 * j as f64 / n as f64 - 1.0);
                let key = (q * 1e6).round().as_i64vec3().to_array();
                *map.entry(key).or_insert_with(|| {
                    let s = q.normalize() * 10.0;
                    let bump = 1.0 + 0.35 * (-(s - lump).length_squared() / 20.0).exp();
                    let s = s * bump;
                    pts.push([s.x as f32, s.y as f32, s.z as f32]);
                    pts.len() as u32 - 1
                })
            };
            for i in 0..n {
                for j in 0..n {
                    let (p00, p10, p11, p01) =
                        (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
                    faces.push(vec![p00, p10, p11]);
                    faces.push(vec![p00, p11, p01]);
                }
            }
        }
        for f in &mut faces {
            let [a, b, c] =
                [f[0], f[1], f[2]].map(|v| DVec3::from_array(pts[v as usize].map(f64::from)));
            if (b - a).cross(c - a).dot(a) < 0.0 {
                f.swap(1, 2);
            }
        }
        let mut m = RawMesh::new("lumpy");
        for q in pts {
            m.add_vertex(q);
        }
        for f in faces {
            m.add_face(&f);
        }
        m
    }

    /// Mean per-quad edge length among quads whose centroid's xy-distance from
    /// the origin lies within `[lo, hi]`.
    fn radial_edge(m: &RawMesh, done: &QuadRemeshed, lo: f64, hi: f64) -> f64 {
        let base = m.vertex_count() as u32;
        let at = |v: u32| -> DVec3 {
            if v < base {
                DVec3::from_array(m.positions()[v as usize].map(f64::from))
            } else {
                DVec3::from_array(done.edit.added_points[(v - base) as usize].map(f64::from))
            }
        };
        let (mut sum, mut n) = (0.0f64, 0usize);
        for f in &done.edit.added_faces {
            let c = f.iter().map(|&v| at(v)).sum::<DVec3>() / f.len() as f64;
            let r = (c.x * c.x + c.y * c.y).sqrt();
            if r < lo || r > hi {
                continue;
            }
            let mut e = 0.0;
            for i in 0..f.len() {
                e += (at(f[i]) - at(f[(i + 1) % f.len()])).length();
            }
            sum += e / f.len() as f64;
            n += 1;
        }
        if n == 0 { 0.0 } else { sum / n as f64 }
    }

    fn whole(mesh: &RawMesh, edit: &Edit) -> Vec<Vec<u32>> {
        let gone: HashSet<u32> = edit.removed.iter().copied().collect();
        let mut out: Vec<Vec<u32>> = (0..mesh.face_count())
            .filter(|&f| mesh.is_live(f) && !gone.contains(&(f as u32)))
            .map(|f| mesh.face(f).to_vec())
            .collect();
        out.extend(edit.added_faces.iter().cloned());
        out
    }

    fn bad_edges(faces: &[Vec<u32>]) -> (usize, usize) {
        let mut uses: HashMap<(u32, u32), u32> = HashMap::new();
        for f in faces {
            for i in 0..f.len() {
                let (x, y) = (f[i], f[(i + 1) % f.len()]);
                *uses.entry((x.min(y), x.max(y))).or_default() += 1;
            }
        }
        (
            uses.values().filter(|&&u| u == 1).count(),
            uses.values().filter(|&&u| u > 2).count(),
        )
    }

    fn run(mesh: &RawMesh, rows: &[u32], output: Output, weighting: f64, variant: u64) -> Remeshed {
        remesh(
            mesh,
            &[Target::Length(1.0)],
            rows,
            Options {
                output,
                weighting,
                variant,
                feature_angle: 0.0,
                adaptive: None,
                symmetry: [false; 3],
                keep_groups: false,
                smooth_groups: 0.0,
                freeze_border: true,
            },
            crate::isotropic::Options::default(),
        )
        .expect("remeshed")
    }

    #[test]
    fn a_sphere_comes_out_even_quads() {
        let m = sphere(40);
        let done = run(&m, &vec![0; m.face_count()], Output::Mixed, 50.0, 0);
        let quads = done
            .edit
            .added_faces
            .iter()
            .filter(|f| f.len() == 4)
            .count();
        assert!(
            quads * 10 > done.edit.added_faces.len() * 7,
            "{quads} of {}",
            done.edit.added_faces.len()
        );
        let f = done.rows[0];
        assert!(f.median > 0.7 && f.median < 1.4, "median {}", f.median);
        assert!(f.back_worst < 0.2, "back worst {}", f.back_worst);
    }

    #[test]
    fn probes_separate_boundary_and_internal_diagonal() {
        let p = [DVec3::ZERO, DVec3::X, DVec3::X + DVec3::Y, DVec3::Y];
        let peaks = probe_face("square", &p, &|q| {
            if q == p[0] {
                4.
            } else if q.y == 0. {
                3.
            } else if q.x == q.y && q.x < 1. {
                2.
            } else {
                1.
            }
        });
        assert_eq!(peaks, [4., 3., 2.]);
    }

    #[test]
    fn trace_matches_ordered_corners_across_polygon_sizes() {
        let parents = vec![vec![0, 1, 2], vec![3, 4, 5, 6]];
        let mut pos = vec![DVec3::ZERO; 7];
        let mut split = split_faces(&parents, &mut pos, &|p| p);
        let mut child: Vec<_> = split[5].iter().copied().map(Corner::New).collect();
        assert_eq!(split_parent(&child, &split, &parents), Some((5, 1, 2)));
        split.push(split[5].clone());
        assert_eq!(split_parent(&child, &split, &parents), None);
        split.pop();
        child[0] = Corner::Kept(0);
        assert_eq!(split_parent(&child, &split, &parents), None);
    }

    #[test]
    fn count_prediction_keeps_the_first_step_and_handles_flat_or_reversed_slopes() {
        let area_step = 10.0 * (80.0_f64 / 100.0).sqrt();
        for prior in [None, Some((12., 80)), Some((12., 90)), Some((12., 0))] {
            assert_eq!(next_length(prior, 10., 80, 100.), area_step);
        }
        assert_eq!(next_length(Some((12., 79)), 10., 80, 100.), 10. * (2. / 3.));
        assert_eq!(next_length(Some((8., 121)), 10., 120, 100.), 15.);
    }

    #[test]
    fn count_prediction_interpolates_and_extrapolates_in_both_directions() {
        assert_eq!(next_length(Some((12., 60)), 10., 80, 100.), 8.);
        assert_eq!(next_length(Some((8., 140)), 10., 120, 100.), 12.);
        assert_eq!(next_length(Some((12., 80)), 8., 120, 100.), 10.);
        assert_eq!(next_length(Some((8., 120)), 12., 80, 100.), 10.);
    }

    #[test]
    fn count_prediction_accelerates_a_shallow_count_response() {
        // Synthetic response of ten fewer quads for each extra mm.
        let mut length = 12.;
        let mut previous = None;
        for pass in 1..=3 {
            let count = (200.0_f64 - 10. * length).round() as usize;
            if count.abs_diff(100) <= 5 {
                assert_eq!(pass, 3);
                return;
            }
            let next = next_length(previous, length, count, 100.);
            previous = Some((length, count));
            length = next;
        }
        panic!("did not converge in three passes");
    }

    fn triangle_options(target: QuadTarget) -> QuadOptions {
        QuadOptions {
            use_density: false,
            output: QuadOutput::Triangles,
            target,
            feature_angle: 0.,
            variant: 0,
            adaptive: None,
            symmetry: [false; 3],
            keep_groups: false,
            smooth_groups: 0.,
            freeze_border: true,
        }
    }

    fn paint(m: &mut RawMesh, value: impl Fn([f32; 3]) -> f32) {
        let painted = m
            .positions()
            .iter()
            .enumerate()
            .map(|(i, &p)| (i as u32, m.density(i as u32), value(p)))
            .collect();
        forge_mesh::history::History::default().apply(
            m,
            Edit {
                painted,
                ..Edit::default()
            },
        );
    }

    #[test]
    fn density_scales_only_active_corners() {
        let mut m = RawMesh::new("coincident");
        for d in [0., 0.5, 1., 1.] {
            m.add_vertex_with_density([0.; 3], d);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[3, 1, 2]);
        let scale =
            |region: &[usize]| paint_scales(&m, region, &[0, 1, 2, 0], &[0, 1, 2], 3).unwrap();
        assert_eq!(scale(&[0]), [2., 1., 0.5]);
        assert_eq!(scale(&[0, 1]), [1., 1., 0.5]);
    }

    #[test]
    fn density_interpolates_at_symmetry_cuts() {
        let mut m = RawMesh::new("crossing");
        for p in [[-1., 0., 0.], [3., -2., 0.], [3., 2., 0.]] {
            m.add_vertex_with_density(p, (p[0] + 1.) / 4.);
        }
        m.add_face(&[0, 1, 2]);
        let clipped = clip_region(&m, &[0, 1], true, None).unwrap();
        assert!(clipped.vertex_count() > 5);
        for (i, p) in clipped.positions().iter().enumerate() {
            assert!((clipped.density(i as u32) - (p[0] + 1.) / 4.).abs() < 1e-6);
        }
    }

    #[test]
    fn density_disabled_or_neutral_matches_original_field() {
        let mut m = sphere(16);
        let mut opt = triangle_options(QuadTarget::Length(2.));
        opt.output = QuadOutput::Quads;
        opt.adaptive = Some(Adaptive { strength: 0.4 });
        let base = quad_remesh(&m, opt).unwrap();
        opt.use_density = true;
        let neutral = quad_remesh(&m, opt).unwrap();
        paint(&mut m, |_| 1.);
        opt.use_density = false;
        let disabled = quad_remesh(&m, opt).unwrap();
        for r in [neutral, disabled] {
            assert_eq!(base.edit.added_points, r.edit.added_points);
            assert_eq!(base.edit.added_faces, r.edit.added_faces);
        }
    }

    #[test]
    fn density_changes_regional_spacing_in_both_outputs() {
        let mut m = sphere(32);
        paint(&mut m, |p| (p[2].abs() / 10.).clamp(0., 1.));
        let mut opt = triangle_options(QuadTarget::Length(1.6));
        opt.use_density = true;
        for output in [QuadOutput::Quads, QuadOutput::Triangles] {
            opt.output = output;
            let done = quad_remesh(&m, opt).unwrap();
            let fine = radial_edge(&m, &done, 0., 4.);
            let coarse = radial_edge(&m, &done, 9.5, 11.);
            eprintln!("{output:?} fine={fine} coarse={coarse}");
            assert!(fine > 0. && fine < 0.75 * coarse, "{fine} versus {coarse}");
            if output == QuadOutput::Triangles {
                assert!(done.edit.added_faces.iter().all(|f| f.len() == 3));
            }
        }
    }

    #[test]
    fn density_selection_ignores_paint_outside_and_undo_preserves_it() {
        let mut m = sphere(24);
        for f in 0..m.face_count() {
            if m.face(f)
                .iter()
                .all(|&v| m.positions()[v as usize][0] >= 0.)
            {
                m.set_selected(f, true);
            }
        }
        let mut opt = triangle_options(QuadTarget::Length(1.5));
        opt.output = QuadOutput::Quads;
        opt.use_density = true;
        opt.adaptive = Some(Adaptive { strength: 0.3 });
        paint(&mut m, |p| 0.5 + p[0].max(0.) * 0.03);
        let original = m.vertex_count();
        let before = quad_remesh_selected(&m, opt).unwrap();
        paint(&mut m, |p| if p[0] < 0. { 0. } else { 0.5 + p[0] * 0.03 });
        let after = quad_remesh_selected(&m, opt).unwrap();
        assert_eq!(before.edit.added_points, after.edit.added_points);
        assert_eq!(before.edit.added_faces, after.edit.added_faces);
        assert_eq!(after.edit.removed.len(), m.selected_count());
        assert!(
            after
                .edit
                .removed
                .iter()
                .all(|&f| m.is_selected(f as usize))
        );
        let values: Vec<_> = (0..original).map(|i| m.density(i as u32)).collect();
        let mut h = forge_mesh::history::History::default();
        h.apply(&mut m, after.edit);
        assert!(h.undo(&mut m));
        assert_eq!(original, m.vertex_count());
        for (i, d) in values.into_iter().enumerate() {
            assert_eq!(m.density(i as u32), d);
        }
    }

    #[test]
    fn density_keeps_mirrored_triangle_count_target() {
        let mut m = sphere(40);
        paint(&mut m, |p| 0.5 + p[2] * 0.02);
        let mut opt = triangle_options(QuadTarget::Count(1200));
        opt.use_density = true;
        opt.symmetry = [true, false, false];
        let done = quad_remesh(&m, opt).unwrap();
        eprintln!("density count {}", done.faces);
        assert!(done.faces.abs_diff(1200) <= 60, "{} faces", done.faces);
        assert_eq!(bad_edges(&done.edit.added_faces), (0, 0));
    }

    #[test]
    fn triangles_preserve_open_field_edges_and_display_surface() {
        let m = grid_bump(8, 4., 0., 4.);
        let mut opt = triangle_options(QuadTarget::Length(1.5));
        opt.feature_angle = 30.;
        opt.freeze_border = false;
        // A finer pass on this sheet has coincident stored vertices.
        assert_eq!(
            quad_remesh(&m, opt).unwrap_err(),
            "Degenerate field triangle"
        );
        opt.target = QuadTarget::Length(2.);
        let q = quad_remesh(
            &m,
            QuadOptions {
                use_density: false,
                output: QuadOutput::Quads,
                ..opt
            },
        )
        .unwrap();
        let r = quad_remesh(&m, opt).unwrap();
        assert!(r.faces > 0 && r.quads == 0);
        assert_eq!(q.edit.added_points, r.edit.added_points);
        let expected: Vec<_> = q
            .edit
            .added_faces
            .iter()
            .flat_map(|f| (2..f.len()).map(move |i| vec![f[0], f[i - 1], f[i]]))
            .collect();
        assert_eq!(expected, r.edit.added_faces);
        assert_eq!(bad_edges(&expected), bad_edges(&q.edit.added_faces));
    }

    #[test]
    fn triangles_count_final_faces_including_mirrors() {
        let m = sphere(40);
        for symmetry in [[false; 3], [true, false, false]] {
            let mut opt = triangle_options(QuadTarget::Count(1200));
            opt.symmetry = symmetry;
            let r = quad_remesh(&m, opt).unwrap();
            assert!(r.faces.abs_diff(1200) <= 60, "{} faces", r.faces);
            assert!(r.edit.added_faces.iter().all(|f| f.len() == 3));
            assert_eq!(r.open_edges, 0);
        }
    }

    #[test]
    fn triangles_mirror_diagonals_and_corner_caps() {
        let m = lumpy(40);
        let mut opt = triangle_options(QuadTarget::Length(1.5));
        opt.symmetry = [true; 3];
        let r = quad_remesh(&m, opt).unwrap();
        assert_eq!(bad_edges(&r.edit.added_faces), (0, 0));
        let keys = |axis: Option<usize>| {
            r.edit
                .added_faces
                .iter()
                .map(|f| {
                    assert_eq!(f.len(), 3);
                    let mut face = f
                        .iter()
                        .map(|&v| {
                            let mut p = r.edit.added_points[v as usize - m.vertex_count()];
                            if let Some(a) = axis {
                                p[a] = -p[a];
                            }
                            pkey(p)
                        })
                        .collect::<Vec<_>>();
                    face.sort_unstable();
                    face
                })
                .collect::<HashSet<_>>()
        };
        let original = keys(None);
        for a in 0..3 {
            assert!(original == keys(Some(a)));
        }
    }

    #[test]
    fn final_pole_rejects_fallback_and_discarded_targets() {
        let mut m = sphere(8);
        let duplicate = m.face(0).to_vec();
        m.add_face(&duplicate);
        let v = m.positions().iter().position(|p| p[0] < -9.).unwrap() as u32;
        let field = || GuideField {
            directions: vec![DVec3::Y; m.triangle_count()],
            creases: vec![],
            poles: std::collections::BTreeMap::from([(v, 3)]),
        };
        let mut opt = triangle_options(QuadTarget::Length(2.));
        assert!(matches!(
            guided_remesh(&m, opt, false, field()),
            Err("Cannot verify poles on fallback extraction.")
        ));
        opt.symmetry = [true, false, false];
        assert!(matches!(
            guided_remesh(&m, opt, false, field()),
            Err("Pole targets must be inside the retained positive side of every mirror plane.")
        ));
    }

    #[test]
    fn final_pole_mirrors_before_triangle_conversion() {
        let mut m = sphere(20);
        let v = m
            .positions()
            .iter()
            .position(|p| p[0] == p[1] && p[1] == p[2] && p[0] > 0.)
            .unwrap();
        let target = m.positions()[v];
        paint(&mut m, |p| 0.5 + 0.01 * p[2]);
        let field = || GuideField {
            directions: m
                .display_triangles()
                .map(|(_, ids)| {
                    let [a, b, c] =
                        ids.map(|i| DVec3::from_array(m.positions()[i as usize].map(f64::from)));
                    let n = (b - a).cross(c - a).normalize();
                    let mut d = DVec3::ZERO;
                    d[n.abs().min_position()] = 1.;
                    (d - n * n.dot(d)).normalize()
                })
                .collect(),
            creases: vec![],
            poles: std::collections::BTreeMap::from([(v as u32, 3)]),
        };
        let mut opt = triangle_options(QuadTarget::Length(1.5));
        opt.symmetry = [true, false, false];
        opt.use_density = true;
        opt.variant = 1;
        for output in [QuadOutput::Quads, QuadOutput::Triangles] {
            opt.output = output;
            let r = guided_remesh(&m, opt, false, field()).unwrap();
            assert!(r.edit.added_faces.iter().all(|f| f.len()
                == if output == QuadOutput::Triangles {
                    3
                } else {
                    4
                }));
            for x in [target[0], -target[0]] {
                assert!(r.edit.added_points.contains(&[x, target[1], target[2]]));
            }
        }
    }

    #[test]
    fn guided_clipping_carries_triangle_ids_and_split_creases() {
        let mut m = RawMesh::new("crossing");
        for p in [[-1., 0., 0.], [3., -2., 0.], [3., 2., 0.]] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        let mut g = GuideField {
            poles: Default::default(),
            directions: vec![DVec3::X * 0.7],
            creases: vec![[0, 2], [0, 1]],
        };
        let clip = clip_region(&m, &[0, 1], false, Some(&mut g)).unwrap();
        assert_eq!(g.directions, vec![DVec3::X * 0.7; clip.triangle_count()]);
        assert_eq!(g.creases.len(), 1);
        let [a, b] = g.creases[0].map(|v| clip.positions()[v as usize]);
        assert_eq!(a, [0., 0.5, 0.]);
        assert_eq!(b, [3., 2., 0.]);
    }

    #[test]
    fn guided_triangles_respect_density_symmetry_and_selection() {
        let mut m = sphere(30);
        paint(&mut m, |p| 0.5 + 0.01 * p[2]);
        let mut opt = triangle_options(QuadTarget::Length(1.5));
        opt.use_density = true;
        opt.symmetry = [true, false, false];
        let guide = |m: &RawMesh| GuideField {
            poles: Default::default(),
            directions: m
                .display_triangles()
                .map(|(_, ids)| {
                    let p = m.positions()[ids[0] as usize];
                    if p[2] > 5. {
                        DVec3::new(0.4, 0.4, 0.)
                    } else {
                        DVec3::ZERO
                    }
                })
                .collect(),
            creases: vec![],
        };
        let r = guided_remesh(&m, opt, false, guide(&m)).unwrap();
        assert!(r.faces > 0 && r.edit.added_faces.iter().all(|f| f.len() == 3));
        assert_eq!(bad_edges(&r.edit.added_faces), (0, 0));
        let points: HashSet<_> = r.edit.added_points.iter().copied().map(pkey).collect();
        assert!(points.iter().all(|&(x, y, z)| points.contains(&(-x, y, z))));
        for f in 0..m.face_count() {
            if m.face(f)
                .iter()
                .map(|&v| m.positions()[v as usize][0])
                .sum::<f32>()
                >= 0.
            {
                m.set_selected(f, true);
            }
        }
        let r = guided_remesh(&m, opt, true, guide(&m)).unwrap();
        assert_eq!(r.edit.removed.len(), m.selected_count());
        assert!(r.edit.removed.iter().all(|&f| m.is_selected(f as usize)));
        assert_eq!(bad_edges(&whole(&m, &r.edit)), (0, 0));
    }

    #[test]
    fn triangles_keep_selection_seam_and_surround() {
        let mut m = sphere(30);
        for f in 0..m.face_count() {
            if m.face(f)
                .iter()
                .map(|&i| m.positions()[i as usize][0])
                .sum::<f32>()
                >= 0.
            {
                m.set_selected(f, true);
            }
        }
        let mut opt = triangle_options(QuadTarget::Length(1.5));
        opt.symmetry = [true, false, false];
        let r = quad_remesh_selected(&m, opt).unwrap();
        assert!(r.edit.added_faces.iter().all(|f| f.len() == 3));
        assert_eq!(r.edit.removed.len(), m.selected_count());
        assert!(r.edit.removed.iter().all(|&f| m.is_selected(f as usize)));
        assert_eq!(bad_edges(&whole(&m, &r.edit)), (0, 0));
    }

    #[test]
    fn triangles_reject_collapsed_and_nonfinite_faces() {
        let m = RawMesh::new("empty");
        for x in [0., f32::NAN] {
            let mut e = Edit {
                added_points: vec![[0.; 3], [1., 0., 0.], [0., x, 0.]],
                added_faces: vec![vec![0, 1, 2]],
                ..Edit::default()
            };
            assert!(triangulate_edit(&m, &mut e, &[]).is_err());
        }
    }

    #[test]
    fn quad_remesh_converges_on_the_count() {
        let m = sphere(40);
        let r = quad_remesh(
            &m,
            QuadOptions {
                use_density: false,
                output: Default::default(),
                target: QuadTarget::Count(600),
                feature_angle: 0.0,
                variant: 0,
                adaptive: None,
                symmetry: [false; 3],
                keep_groups: false,
                smooth_groups: 0.0,
                freeze_border: true,
            },
        )
        .expect("quad remesh");
        assert!(
            r.edit.added_faces.iter().all(|f| f.len() == 4),
            "every face a quad"
        );
        let err = (r.quads as f64 - 600.0).abs() / 600.0;
        assert!(err <= 0.05, "{} quads, wanted 600 (err {err:.3})", r.quads);
    }

    #[test]
    fn quad_remesh_by_edge_length_is_pure_quads() {
        let m = sphere(30);
        let r = quad_remesh(
            &m,
            QuadOptions {
                use_density: false,
                output: Default::default(),
                target: QuadTarget::Length(1.5),
                feature_angle: 0.0,
                variant: 0,
                adaptive: None,
                symmetry: [false; 3],
                keep_groups: false,
                smooth_groups: 0.0,
                freeze_border: true,
            },
        )
        .expect("quad remesh");
        assert!(!r.edit.added_faces.is_empty(), "made faces");
        assert!(r.edit.added_faces.iter().all(|f| f.len() == 4));
        assert_eq!(r.quads, r.faces, "all quads");
    }

    /// Keys a position to an integer lattice so exact reflections match despite
    /// f32 storage. Reflections are produced by negation, so they are exact to
    /// the bit; the rounding only guards the last place.
    fn pkey(q: [f32; 3]) -> (i64, i64, i64) {
        let r = |x: f32| (x as f64 * 1e4).round() as i64;
        (r(q[0]), r(q[1]), r(q[2]))
    }

    #[test]
    fn symmetry_mirrors_exactly_and_welds_watertight() {
        // An asymmetric lumpy sphere, clipped at x = 0, remeshed, then mirrored
        // back. The result must be exactly symmetric about x = 0, watertight
        // (no open edge), every face a quad — and the seam at x = 0 a single
        // clean loop.
        let m = lumpy(40);
        let base = m.vertex_count() as u32;
        let done = quad_remesh(
            &m,
            QuadOptions {
                use_density: false,
                output: Default::default(),
                target: QuadTarget::Length(1.2),
                feature_angle: 0.0,
                variant: 0,
                adaptive: None,
                symmetry: [true, false, false],
                keep_groups: false,
                smooth_groups: 0.0,
                freeze_border: true,
            },
        )
        .expect("symmetric remesh");
        let faces = &done.edit.added_faces;
        let tris = faces.iter().filter(|f| f.len() != 4).count();
        assert_eq!(tris, 0, "{tris} faces are not quads");
        assert_eq!(
            done.open_edges, 0,
            "the result is not watertight ({} open edges)",
            done.open_edges
        );
        let p = |v: u32| done.edit.added_points[(v - base) as usize];
        // Every vertex a face uses has an exact twin at (−x, y, z).
        let used: HashSet<u32> = faces.iter().flat_map(|f| f.iter().copied()).collect();
        let have: HashSet<(i64, i64, i64)> = used.iter().map(|&v| pkey(p(v))).collect();
        let miss = used
            .iter()
            .filter(|&&v| {
                let q = p(v);
                !have.contains(&pkey([-q[0], q[1], q[2]]))
            })
            .count();
        assert_eq!(miss, 0, "{miss} vertices have no mirror twin");
        // The seam (vertices at x == 0) is a single clean loop: each on exactly
        // two seam edges (both endpoints on the plane).
        let on = |v: u32| p(v)[0] == 0.0;
        let mut seam: HashMap<(u32, u32), u32> = HashMap::new();
        for f in faces {
            for i in 0..f.len() {
                let (a, b) = (f[i], f[(i + 1) % f.len()]);
                if on(a) && on(b) {
                    *seam.entry((a.min(b), a.max(b))).or_default() += 1;
                }
            }
        }
        assert!(!seam.is_empty(), "there is a seam on the plane");
        let mut deg: HashMap<u32, u32> = HashMap::new();
        for &(a, b) in seam.keys() {
            *deg.entry(a).or_default() += 1;
            *deg.entry(b).or_default() += 1;
        }
        let bad = deg.values().filter(|&&d| d != 2).count();
        assert_eq!(bad, 0, "{bad} seam vertices are not clean loop points");
    }

    #[test]
    fn symmetry_x_and_y_weld_at_the_corner() {
        // Two planes at once: clip to the x ≥ 0, y ≥ 0 quadrant, remesh, then
        // mirror across x and across y. The result must be symmetric about both
        // planes, watertight, every face a quad — the corner welded once.
        let m = lumpy(40);
        let base = m.vertex_count() as u32;
        let done = quad_remesh(
            &m,
            QuadOptions {
                use_density: false,
                output: Default::default(),
                target: QuadTarget::Length(1.5),
                feature_angle: 0.0,
                variant: 0,
                adaptive: None,
                symmetry: [true, true, false],
                keep_groups: false,
                smooth_groups: 0.0,
                freeze_border: true,
            },
        )
        .expect("symmetric remesh");
        let faces = &done.edit.added_faces;
        let tris = faces.iter().filter(|f| f.len() != 4).count();
        assert_eq!(tris, 0, "{tris} faces are not quads");
        let p = |v: u32| done.edit.added_points[(v - base) as usize];
        assert_eq!(
            done.open_edges, 0,
            "the result is not watertight ({} open edges)",
            done.open_edges
        );
        let used: HashSet<u32> = faces.iter().flat_map(|f| f.iter().copied()).collect();
        let have: HashSet<(i64, i64, i64)> = used.iter().map(|&v| pkey(p(v))).collect();
        let mx = used
            .iter()
            .filter(|&&v| {
                let q = p(v);
                !have.contains(&pkey([-q[0], q[1], q[2]]))
            })
            .count();
        let my = used
            .iter()
            .filter(|&&v| {
                let q = p(v);
                !have.contains(&pkey([q[0], -q[1], q[2]]))
            })
            .count();
        assert_eq!(mx, 0, "{mx} vertices have no mirror twin across x");
        assert_eq!(my, 0, "{my} vertices have no mirror twin across y");
    }

    #[test]
    fn symmetry_on_three_planes_stays_watertight() {
        // All three planes: clip to the x,y,z ≥ 0 octant, remesh, mirror across
        // each. Three corners where arcs meet; the result must be symmetric
        // about all three planes, watertight, every face a quad.
        let m = lumpy(40);
        let base = m.vertex_count() as u32;
        let done = quad_remesh(
            &m,
            QuadOptions {
                use_density: false,
                output: Default::default(),
                target: QuadTarget::Length(1.5),
                feature_angle: 0.0,
                variant: 0,
                adaptive: None,
                symmetry: [true, true, true],
                keep_groups: false,
                smooth_groups: 0.0,
                freeze_border: true,
            },
        )
        .expect("symmetric remesh");
        let faces = &done.edit.added_faces;
        let tris = faces.iter().filter(|f| f.len() != 4).count();
        assert_eq!(tris, 0, "{tris} faces are not quads");
        assert_eq!(
            done.open_edges, 0,
            "the result is not watertight ({} open edges)",
            done.open_edges
        );
        let p = |v: u32| done.edit.added_points[(v - base) as usize];
        let used: HashSet<u32> = faces.iter().flat_map(|f| f.iter().copied()).collect();
        let have: HashSet<(i64, i64, i64)> = used.iter().map(|&v| pkey(p(v))).collect();
        for (a, name) in [(0, "x"), (1, "y"), (2, "z")] {
            let miss = used
                .iter()
                .filter(|&&v| {
                    let mut q = p(v);
                    q[a] = -q[a];
                    !have.contains(&pkey(q))
                })
                .count();
            assert_eq!(miss, 0, "{miss} vertices have no mirror twin across {name}");
        }
    }

    #[test]
    fn adaptive_size_varies_the_quads_by_curvature() {
        // A bumped grid: the middle (xy-radius ≈ 0) is sharply curved, the rim
        // (large radius) near flat.
        let m = grid_bump(60, 10.0, 6.0, 3.0);
        let opt = |adaptive| QuadOptions {
            use_density: false,
            output: Default::default(),
            target: QuadTarget::Length(1.5),
            feature_angle: 0.0,
            variant: 0,
            adaptive,
            symmetry: [false; 3],
            keep_groups: false,
            smooth_groups: 0.0,
            freeze_border: true,
        };
        let uniform = quad_remesh(&m, opt(None)).expect("uniform");
        let adaptive = quad_remesh(&m, opt(Some(Adaptive { strength: 1.0 }))).expect("adaptive");
        assert!(
            adaptive.edit.added_faces.iter().all(|f| f.len() == 4),
            "every face a quad"
        );
        // Centre (radius < 3) against rim (radius 7–9): adaptive draws the
        // curved middle finer relative to the flat rim than the uniform size.
        let u_ratio = radial_edge(&m, &uniform, 0.0, 3.0) / radial_edge(&m, &uniform, 7.0, 9.0);
        let a_ratio = radial_edge(&m, &adaptive, 0.0, 3.0) / radial_edge(&m, &adaptive, 7.0, 9.0);
        assert!(
            a_ratio < u_ratio * 0.7,
            "adaptive centre ratio {a_ratio:.3} not well below uniform {u_ratio:.3}"
        );
    }

    #[test]
    fn adaptive_strength_zero_matches_uniform() {
        // Strength 0 (like None) leaves the uniform size, bit for bit.
        let m = grid_bump(40, 10.0, 5.0, 3.0);
        let opt = |adaptive| QuadOptions {
            use_density: false,
            output: Default::default(),
            target: QuadTarget::Length(2.0),
            feature_angle: 0.0,
            variant: 0,
            adaptive,
            symmetry: [false; 3],
            keep_groups: false,
            smooth_groups: 0.0,
            freeze_border: true,
        };
        let uniform = quad_remesh(&m, opt(None)).expect("uniform");
        let zero = quad_remesh(&m, opt(Some(Adaptive { strength: 0.0 }))).expect("zero");
        assert_eq!(uniform.edit.added_faces, zero.edit.added_faces);
        assert_eq!(uniform.edit.added_points, zero.edit.added_points);
    }

    #[test]
    fn the_same_variant_repeats_and_another_differs() {
        let m = sphere(20);
        let rows = vec![0; m.face_count()];
        let a = run(&m, &rows, Output::Mixed, 50.0, 0);
        let b = run(&m, &rows, Output::Mixed, 50.0, 0);
        let c = run(&m, &rows, Output::Mixed, 50.0, 3);
        assert_eq!(a.edit.added_faces, b.edit.added_faces);
        assert_eq!(a.edit.added_points, b.edit.added_points);
        assert_ne!(a.edit.added_points, c.edit.added_points);
    }

    #[test]
    fn quads_are_all_quads() {
        let m = sphere(40);
        let done = run(&m, &vec![0; m.face_count()], Output::Quads, 50.0, 0);
        assert!(done.edit.added_faces.iter().all(|f| f.len() == 4));
        let f = done.rows[0];
        assert!(f.median > 0.6 && f.median < 1.5, "median {}", f.median);
    }

    #[test]
    fn quads_come_from_the_flow_closed_and_regular() {
        // QuadriFlow's flow stage (0.0.86): closed, every edge used twice,
        // few points of valence other than four, the same Variant repeats.
        let m = sphere(40);
        let rows = vec![0; m.face_count()];
        let done = run(&m, &rows, Output::Quads, 0.0, 0);
        let faces = &done.edit.added_faces;
        assert!(faces.iter().all(|f| f.len() == 4));
        assert_eq!(bad_edges(faces), (0, 0));
        let mut valence: HashMap<u32, u32> = HashMap::new();
        let mut seen: HashSet<(u32, u32)> = HashSet::new();
        for f in faces {
            for i in 0..4 {
                let (x, y) = (f[i], f[(i + 1) % 4]);
                if seen.insert((x.min(y), x.max(y))) {
                    *valence.entry(x).or_default() += 1;
                    *valence.entry(y).or_default() += 1;
                }
            }
        }
        let irregular = valence.values().filter(|&&v| v != 4).count();
        assert!(
            irregular * 20 < valence.len(),
            "{irregular} of {} irregular",
            valence.len()
        );
        // A closed sphere: V − E + F = 2.
        assert_eq!(
            valence.len() as i64 - seen.len() as i64 + faces.len() as i64,
            2
        );
        let again = run(&m, &rows, Output::Quads, 0.0, 0);
        assert_eq!(&again.edit.added_faces, faces);
        assert_eq!(again.edit.added_points, done.edit.added_points);
    }

    #[test]
    fn weighting_zero_leaves_fewer_triangles() {
        let m = sphere(40);
        let rows = vec![0; m.face_count()];
        let tris = |w: f64| {
            run(&m, &rows, Output::Mixed, w, 0)
                .edit
                .added_faces
                .iter()
                .filter(|f| f.len() == 3)
                .count()
        };
        assert!(tris(0.0) < tris(100.0));
    }

    #[test]
    fn a_half_kept_sphere_closes_and_keeps_its_points() {
        let m = sphere(60);
        let rows: Vec<u32> = (0..m.face_count())
            .map(|f| {
                let c = m.face(f);
                let x: f32 = c.iter().map(|&v| m.positions()[v as usize][0]).sum();
                if x < 0.0 { 0 } else { KEEP }
            })
            .collect();
        let done = run(&m, &rows, Output::Mixed, 50.0, 0);
        assert_eq!(bad_edges(&whole(&m, &done.edit)), (0, 0));
        assert!(done.edit.moved.is_empty());
        let kept: HashSet<u32> = (0..m.face_count())
            .filter(|&f| rows[f] == KEEP)
            .map(|f| f as u32)
            .collect();
        assert!(done.edit.removed.iter().all(|f| !kept.contains(f)));
    }

    #[test]
    fn a_tolerance_row_makes_triangles() {
        // A Tolerance row with Quads output is no longer refused; with no quad
        // row it comes out all triangles.
        let m = sphere(10);
        let r = remesh(
            &m,
            &[Target::Tolerance(0.05)],
            &vec![0; m.face_count()],
            Options::default(),
            crate::isotropic::Options::default(),
        )
        .expect("remeshes");
        assert!(!r.edit.added_faces.is_empty());
        assert!(r.edit.added_faces.iter().all(|f| f.len() == 3));
    }

    #[test]
    fn tolerance_and_length_rows_make_quads_and_triangles() {
        // Faces with centre x ≥ 0 take an Edge Length row (quads), the rest a
        // Tolerance row (triangles); one result carries both.
        let m = sphere(16);
        let p = m.positions();
        let fr: Vec<u32> = (0..m.face_count())
            .map(|f| {
                if !m.is_live(f) {
                    return KEEP;
                }
                let cx = m.face(f).iter().map(|&v| p[v as usize][0]).sum::<f32>()
                    / m.face(f).len() as f32;
                if cx >= 0.0 { 0 } else { 1 }
            })
            .collect();
        let r = remesh(
            &m,
            &[Target::Length(2.0), Target::Tolerance(0.1)],
            &fr,
            Options {
                output: Output::Quads,
                ..Options::default()
            },
            crate::isotropic::Options::default(),
        )
        .expect("remeshes");
        let quads = r.edit.added_faces.iter().filter(|f| f.len() == 4).count();
        let tris = r.edit.added_faces.iter().filter(|f| f.len() == 3).count();
        assert!(quads > 0, "has quads");
        assert!(tris > 0, "has triangles");
        // One manifold mesh, including the quad/triangle seam.
        assert_eq!(bad_edges(&whole(&m, &r.edit)), (0, 0), "manifold");
    }

    #[test]
    fn the_quad_estimate_is_below_the_triangle_estimate() {
        let m = sphere(16);
        let fr = vec![0u32; m.face_count()];
        let t = [Target::Length(2.0)];
        let iso = crate::isotropic::Options::default();
        let tri = crate::isotropic::estimate(&m, &t, &fr, iso);
        let quad = estimate(&m, &t, &fr, iso);
        assert!(quad > 0 && quad < tri, "quad {quad} below triangle {tri}");
        let ratio = quad as f64 / tri as f64;
        assert!(
            (0.3..0.6).contains(&ratio),
            "about a triangle's area fraction: {ratio}"
        );
    }

    #[test]
    fn keep_groups_creases_the_boundary_and_smooth_groups_gates_it() {
        // A lumpy mesh split into one vertex group over a tilted half the field
        // would not naturally follow. Keep Groups + Smooth Groups 0 creases
        // that boundary and changes the remesh; Smooth Groups 180 creases
        // nothing (no edge is folded flat), so the result matches no Keep
        // Groups at all — the gate turned the creases off.
        let mut m = lumpy(40);
        let g = m.insert_vertex_group(0, "A".into());
        for v in 0..m.vertex_count() {
            let p = m.positions()[v];
            if p[0] as f64 + 0.5 * p[1] as f64 >= 0.0 {
                m.set_weight(g, v, Some(1.0));
            }
        }
        let opt = |keep: bool, smooth: f64| QuadOptions {
            use_density: false,
            output: Default::default(),
            target: QuadTarget::Length(1.3),
            feature_angle: 0.0,
            variant: 0,
            adaptive: None,
            symmetry: [false; 3],
            keep_groups: keep,
            smooth_groups: smooth,
            freeze_border: true,
        };
        let base = quad_remesh(&m, opt(false, 0.0)).expect("base");
        let kept0 = quad_remesh(&m, opt(true, 0.0)).expect("kept, smooth 0");
        let kept180 = quad_remesh(&m, opt(true, 180.0)).expect("kept, smooth 180");
        assert_eq!(
            kept180.edit.added_points, base.edit.added_points,
            "Smooth Groups 180 creases nothing, so the result matches no Keep Groups"
        );
        assert_ne!(
            kept0.edit.added_points, base.edit.added_points,
            "Keep Groups + Smooth Groups 0 creases the boundary and changes the remesh"
        );
        assert_eq!(
            kept0
                .edit
                .added_faces
                .iter()
                .filter(|f| f.len() != 4)
                .count(),
            0,
            "the creased result is still all quads"
        );
    }

    #[test]
    fn selection_quad_remesh_keeps_and_stitches_the_surround() {
        // Select the x ≥ 0 faces of a closed sphere and remesh only those: the
        // rest is kept, the new quads stitch into the kept border points, and
        // the whole stays one manifold mesh.
        let mut m = sphere(30);
        let base = m.vertex_count() as u32;
        let mut selected = 0usize;
        for f in 0..m.face_count() {
            let c = m.face(f);
            let cx = c
                .iter()
                .map(|&v| m.positions()[v as usize][0] as f64)
                .sum::<f64>()
                / c.len() as f64;
            if cx >= 0.0 {
                m.set_selected(f, true);
                selected += 1;
            }
        }
        let r = quad_remesh_selected(
            &m,
            QuadOptions {
                use_density: false,
                output: Default::default(),
                target: QuadTarget::Length(1.5),
                feature_angle: 0.0,
                variant: 0,
                adaptive: None,
                symmetry: [false; 3],
                keep_groups: false,
                smooth_groups: 0.0,
                freeze_border: true,
            },
        )
        .expect("selection remesh");
        assert_eq!(
            r.edit.removed.len(),
            selected,
            "only the selected faces removed"
        );
        assert!(
            r.edit.removed.iter().all(|&f| m.is_selected(f as usize)),
            "every removed face was selected"
        );
        // The region is quad-dominant; the only non-quads are the seam against
        // the sphere's triangle surround.
        let quads = r.edit.added_faces.iter().filter(|f| f.len() == 4).count();
        let tris = r.edit.added_faces.iter().filter(|f| f.len() != 4).count();
        assert!(
            quads > tris && quads > 0,
            "quad-dominant: {quads} quads, {tris} not"
        );
        // Stitched: the new faces reuse kept border points (original indices).
        assert!(
            r.edit
                .added_faces
                .iter()
                .flat_map(|f| f.iter())
                .any(|&v| v < base),
            "the new quads stitch into kept border points"
        );
        assert_eq!(
            bad_edges(&whole(&m, &r.edit)),
            (0, 0),
            "the kept surround and the new quads form one closed manifold mesh"
        );
    }

    #[test]
    fn freeze_border_changes_the_layout_but_keeps_the_points() {
        // On a selection, Freeze Border on vs off changes the quad layout (the
        // border alignment is a real switch), while either way the kept border
        // points are reused — held in place.
        let mut m = sphere(30);
        let base = m.vertex_count() as u32;
        for f in 0..m.face_count() {
            let c = m.face(f);
            let cx = c
                .iter()
                .map(|&v| m.positions()[v as usize][0] as f64)
                .sum::<f64>()
                / c.len() as f64;
            if cx >= 0.0 {
                m.set_selected(f, true);
            }
        }
        let opt = |freeze: bool| QuadOptions {
            use_density: false,
            output: Default::default(),
            target: QuadTarget::Length(1.5),
            feature_angle: 0.0,
            variant: 0,
            adaptive: None,
            symmetry: [false; 3],
            keep_groups: false,
            smooth_groups: 0.0,
            freeze_border: freeze,
        };
        let on = quad_remesh_selected(&m, opt(true)).expect("freeze on");
        let off = quad_remesh_selected(&m, opt(false)).expect("freeze off");
        assert_ne!(
            on.edit.added_points, off.edit.added_points,
            "Freeze Border changes the quad layout — not a dead switch"
        );
        for r in [&on, &off] {
            assert!(
                r.edit
                    .added_faces
                    .iter()
                    .flat_map(|f| f.iter())
                    .any(|&v| v < base),
                "the border points are kept in place either way"
            );
        }
    }
}
