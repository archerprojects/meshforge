//! MeshForge — Quad Remesh detail retention | v1.0.0 | Thursday 31 December 2026
//! cargo test --release -p meshforge --test quad_benchmark -- --ignored --nocapture
//! Set MF_REPORT to a new CSV path. MF_MODEL (substring) and MF_TARGET select cases.
//! MF_REPLAY=121, 122 or 147 replays the corresponding 200k final edge length and
//! prints zero-based face and vertex diagnostics instead of writing the matrix CSV.
//! MF_QUAD_TRACE_FORWARD=output_face,x,y,z verifies the source witness and nearest face.
//! MF_QUAD_TRACE_FACE verifies the reverse peak output face.
//! MF_QUAD_TOPOLOGY=1 adds extraction, subdivision and seam counts.
//! Count and replay diagnostics refine both directed peaks to 0.05 mm.
//! CSV status retains the legacy count and baseline rules. Inspect the
//! topology and peak columns separately before accepting a mesh.
//! Each STL unit is one mm. Only the source files beside the workspace are read.

#[path = "quad_benchmark/distance.rs"]
mod distance;
#[path = "quad_benchmark/report.rs"]
mod report;
use anyhow::{Context, Result, ensure};
use distance::Surface;
use forge_geom::DVec3;
use forge_mesh::raw::RawMesh;
use forge_remesh::quad::{QuadOptions, QuadTarget, quad_remesh};
use std::{collections::HashMap, path::Path, time::Instant};

const MODELS: [(&str, usize); 3] = [
    ("spiritsmith-gratitude-44mmT.stl", 537440),
    ("spiritsmith-gratitude-30mmT.stl", 2873156),
    ("raven 01-26-24 high relief v2.stl", 2919170),
];
const TARGETS: [u64; 4] = [25000, 50000, 100000, 200000];
const TOL: f64 = 0.05;

fn provenance() -> Result<String> {
    let git = |args: &[&str]| -> Result<String> {
        let out = std::process::Command::new("git")
            .current_dir(env!("CARGO_MANIFEST_DIR"))
            .args(args)
            .output()?;
        ensure!(out.status.success(), "cannot identify benchmark revision");
        Ok(String::from_utf8(out.stdout)?.trim().to_owned())
    };
    let head = git(&["rev-parse", "HEAD"])?;
    let dirty = !git(&[
        "--no-optional-locks",
        "status",
        "--porcelain",
        "--untracked-files=no",
    ])?
    .is_empty();
    let engine = include_str!("../../forge-remesh/src/quad/mod.rs")
        .lines()
        .find_map(|s| s.strip_prefix("//! MeshForge — quad remesh | "))
        .context("missing engine stamp")?;
    Ok(format!(
        "MeshForge benchmark v0.0.150 Thursday 17 December 2026 | engine {engine} | HEAD={head} tracked_changes={dirty}"
    ))
}

const SAMPLES: usize = 250000;

fn measure(input: &RawMesh, target: u64, samples: usize) -> Result<report::Metrics> {
    run_case(input, QuadTarget::Count(target), samples)
}

type Edge = (u32, u32);
type Uses = HashMap<Edge, usize>;

fn edge(a: u32, b: u32) -> Edge {
    (a.min(b), a.max(b))
}

fn count_face(uses: &mut Uses, face: &[u32], id: impl Fn(u32) -> u32) {
    for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
        *uses.entry(edge(id(a), id(b))).or_default() += 1;
    }
}

fn defects(stage: &str, uses: &Uses) -> (Uses, [usize; 3]) {
    let mut counts = [0; 3];
    let mut bad = Uses::new();
    for (&(a, b), &n) in uses {
        let kind = if a == b {
            2
        } else if n == 1 {
            0
        } else if n > 2 {
            1
        } else {
            continue;
        };
        counts[kind] += 1;
        bad.insert((a, b), n);
    }
    eprintln!(
        "[topology] {stage} open={} over={} collapsed={}",
        counts[0], counts[1], counts[2]
    );
    (bad, counts)
}

fn segment_distance(p: DVec3, a: DVec3, b: DVec3) -> f64 {
    let d = b - a;
    let t = if a == b {
        0.
    } else {
        ((p - a).dot(d) / d.length_squared()).clamp(0., 1.)
    };
    p.distance(a + d * t)
}

// Adapt SculptWerks werks-boolean resolve::shells. Input STL corners
// use coincident groups. Output uses edit IDs to keep separate sheets apart.
fn edge_shells<'a>(
    faces: impl Iterator<Item = &'a [u32]>,
    vertex: impl Fn(u32) -> u32,
) -> (Vec<usize>, Vec<Edge>) {
    fn root(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    let mut sides = Vec::new();
    let mut parent = Vec::new();
    for (id, f) in faces.enumerate() {
        parent.push(id);
        for (&a, &b) in f.iter().zip(f.iter().cycle().skip(1)) {
            let (x, y) = (vertex(a), vertex(b));
            if x != y {
                sides.push((edge(x, y), id));
            }
        }
    }
    sides.sort_unstable();
    let mut borders = Vec::new();
    for group in sides.chunk_by(|a, b| a.0 == b.0) {
        if group.len() == 1 {
            borders.push(group[0].0);
        }
        for &(_, id) in &group[1..] {
            let a = root(&mut parent, group[0].1);
            let b = root(&mut parent, id);
            parent[a.max(b)] = a.min(b);
        }
    }
    (
        (0..parent.len()).map(|i| root(&mut parent, i)).collect(),
        borders,
    )
}

#[test]
fn patch_shells_require_an_edge_and_respect_identity() {
    let faces = [[0, 1, 2], [2, 3, 4], [5, 6, 7]];
    let rows = || faces.iter().map(|f| f.as_slice());
    assert_eq!(edge_shells(rows(), |x| x).0, [0, 1, 2]);
    let (ids, borders) = edge_shells(rows(), |x| match x {
        5 => 1,
        6 => 0,
        _ => x,
    });
    assert_eq!(ids, [0, 1, 0]);
    assert_eq!(borders.len(), 7);
}

#[test]
fn excluding_a_patch_keeps_original_face_ids() -> Result<()> {
    let mut mesh = plate(0.);
    for p in [[0., 0., 2.], [1., 0., 2.], [0., 1., 2.]] {
        mesh.add_vertex(p);
    }
    assert!(mesh.add_face(&[4, 5, 6]));
    let other = Surface::filtered(&mesh, |i| i != 0)?;
    let hit = other.nearest(DVec3::ZERO)?;
    assert_eq!(other.face_id(hit.triangle), 1);
    assert_eq!(hit.distance, 2.);
    Ok(())
}

fn audit_patches(
    input: &RawMesh,
    source: &Surface<'_>,
    out: &RawMesh,
    result: &Surface<'_>,
    edit: &[Vec<u32>],
) -> Result<()> {
    use std::collections::BTreeSet;
    let (group, n) = input.coincident_groups();
    let mut pos = vec![DVec3::ZERO; n];
    for (&v, p) in group.iter().zip(input.positions()) {
        pos[v as usize] = DVec3::from_array(p.map(f64::from));
    }
    let (src, borders) = edge_shells((0..input.face_count()).map(|i| input.face(i)), |v| {
        group[v as usize]
    });
    let (shells, _) = edge_shells(edit.iter().map(Vec::as_slice), |v| v);
    let counts = |ids: &[usize]| {
        let mut c = vec![0; ids.len()];
        for &i in ids {
            c[i] += 1;
        }
        c
    };
    let sizes = counts(&src);
    let output_sizes = counts(&shells);
    let point = |v: u32| DVec3::from_array(out.positions()[v as usize].map(f64::from));
    for (shell, &size) in output_sizes.iter().enumerate().filter(|&(_, n)| *n == 9) {
        let rows: Vec<_> = (0..shells.len()).filter(|&i| shells[i] == shell).collect();
        let mut uses = Uses::new();
        for &id in &rows {
            count_face(&mut uses, &edit[id], |v| v);
        }
        if uses.values().filter(|&&n| n == 1).count() != 6 {
            continue;
        }
        let rest = Surface::filtered(out, |id| shells[id] != shell)?;
        let mut max_source = 0f64;
        let mut max_rest = 0f64;
        let mut border = f64::INFINITY;
        let mut components = BTreeSet::new();
        let mut samples = 0;
        for &id in &rows {
            let f = out.face(id);
            let a = point(f[0]);
            let mut nearest = BTreeSet::new();
            for pair in f[1..].windows(2) {
                let (b, c) = (point(pair[0]), point(pair[1]));
                for i in 0..=12 {
                    for j in 0..=12 - i {
                        let p = a + (b - a) * (i as f64 / 12.) + (c - a) * (j as f64 / 12.);
                        let hit = source.nearest(p)?;
                        let face = source.face_id(hit.triangle);
                        nearest.insert(face);
                        components.insert((src[face], sizes[src[face]]));
                        max_source = max_source.max(hit.distance);
                        max_rest = max_rest.max(rest.nearest(p)?.distance);
                        for &(x, y) in &borders {
                            border =
                                border.min(segment_distance(p, pos[x as usize], pos[y as usize]));
                        }
                        samples += 1;
                    }
                }
            }
            println!("[patch] output={id} nearest_input_faces={nearest:?}");
        }
        // Compare source coverage with and without this shell at every
        // source vertex and triangle centroid. Other winners cannot worsen.
        let mut lost = 0;
        let mut worst = 0f64;
        let mut witness = None;
        let mut check = |p: DVec3| -> Result<()> {
            let hit = result.nearest(p)?;
            if shells[result.face_id(hit.triangle)] == shell {
                let after = rest.nearest(p)?.distance;
                let delta = after - hit.distance;
                if delta > 1e-6 {
                    lost += 1;
                }
                if delta > worst {
                    worst = delta;
                    witness = Some((p, hit.distance, after));
                }
            }
            Ok(())
        };
        for &p in &pos {
            check(p)?;
        }
        for id in 0..input.face_count() {
            let f = input.face(id);
            check(
                f.iter()
                    .map(|&v| pos[group[v as usize] as usize])
                    .sum::<DVec3>()
                    / f.len() as f64,
            )?;
        }
        println!(
            "[patch] rows={rows:?} size={size} start={:?} source_shell_sizes={components:?} samples={samples} max_source={max_source} max_rest={max_rest} min_border={border} coverage_losses={lost} max_loss={worst} witness={witness:?}",
            point(out.face(rows[0])[0])
        );
    }
    Ok(())
}

fn open_components(edges: &Uses) -> Vec<(bool, Vec<Edge>)> {
    let mut adj = HashMap::<u32, Vec<u32>>::new();
    for (&(a, b), &n) in edges {
        if n == 1 && a != b {
            adj.entry(a).or_default().push(b);
            adj.entry(b).or_default().push(a);
        }
    }
    let mut components = Vec::new();
    while let Some(&start) = adj.keys().next() {
        let mut stack = vec![start];
        let mut simple = true;
        let mut component = Vec::new();
        while let Some(a) = stack.pop() {
            if let Some(neighbours) = adj.remove(&a) {
                simple &= neighbours.len() == 2;
                for b in neighbours {
                    if a < b {
                        component.push((a, b));
                    }
                    stack.push(b);
                }
            }
        }
        component.sort_unstable();
        components.push((simple, component));
    }
    components.sort_unstable_by_key(|(_, c)| c[0]);
    components
}

#[test]
fn separates_loops_from_open_chains() {
    let edges = Uses::from([
        ((1, 2), 1),
        ((2, 3), 1),
        ((1, 3), 1),
        ((3, 4), 2),
        ((4, 5), 1),
        ((5, 5), 1),
    ]);
    assert_eq!(
        open_components(&edges),
        vec![(true, vec![(1, 2), (1, 3), (2, 3)]), (false, vec![(4, 5)])]
    );
}

fn dimensions(mesh: &RawMesh) -> DVec3 {
    let mut lo = DVec3::splat(f64::INFINITY);
    let mut hi = -lo;
    for &p in mesh.positions() {
        let v = DVec3::from_array(p.map(f64::from));
        lo = lo.min(v);
        hi = hi.max(v);
    }
    hi - lo
}

// Track exact identity across the weld. A newly merged pair can turn
// previously normal edges into one over-shared edge or a self-loop.
fn merge_preserves(raw: &Uses, map: &HashMap<u32, u32>) -> Uses {
    raw.iter()
        .filter_map(|(&(a, b), &n)| {
            let (x, y) = edge(map[&a], map[&b]);
            ((a == b) == (x == y)).then_some(((x, y), n))
        })
        .collect()
}

fn diagnose_edges(
    input: &RawMesh,
    added: &[Vec<u32>],
    out: &RawMesh,
    edges: &Uses,
    length: f64,
) -> [[usize; 3]; 3] {
    let (group, places) = input.coincident_groups();
    let mut pos = vec![DVec3::ZERO; places];
    for (&i, p) in group.iter().zip(input.positions()) {
        pos[i as usize] = DVec3::from_array(p.map(f64::from));
    }
    let mut source = Uses::new();
    for i in 0..input.face_count() {
        if input.is_live(i) {
            count_face(&mut source, input.face(i), |x| group[x as usize]);
        }
    }
    let (original, source_counts) = defects("input", &source);
    drop(source);
    let mut raw = Uses::new();
    let mut map = HashMap::new();
    for (i, f) in added.iter().enumerate() {
        count_face(&mut raw, f, |x| x);
        for (&v, &w) in f.iter().zip(out.face(i)) {
            map.insert(v, w);
        }
    }
    let (before, edit_counts) = defects("edit", &raw);
    let preserved = merge_preserves(&before, &map);
    let (after, merged_counts) = defects("merged", edges);
    let unchanged = after
        .iter()
        .filter(|&(k, v)| preserved.get(k) == Some(v))
        .count();
    eprintln!(
        "[topology] merge unchanged={unchanged} removed_or_changed={} added_or_changed={}",
        before.len() - unchanged,
        after.len() - unchanged
    );
    let point = |i: u32| DVec3::from_array(out.positions()[i as usize].map(f64::from));
    let mut matched = [0; 3];
    let mut ordered: Vec<_> = after.into_iter().collect();
    ordered.sort_unstable();
    for ((a, b), n) in ordered {
        let (x, y) = (point(a), point(b));
        let mut nearest = f64::INFINITY;
        let mut exact = false;
        for (&(i, j), &count) in &original {
            if (i == j) != (a == b) || (i != j && (count == 1) != (n == 1)) {
                continue;
            }
            let (u, v) = (pos[i as usize], pos[j as usize]);
            if (x == u && y == v) || (x == v && y == u) {
                exact = true;
            }
            nearest = nearest.min(segment_distance((x + y) * 0.5, u, v));
        }
        // Proximity is evidence only. Never label a nearby edge inherited.
        let category = if exact {
            0
        } else if nearest <= length {
            1
        } else {
            2
        };
        matched[category] += 1;
        eprintln!(
            "[edge] ids={a},{b} uses={n} exact_input={exact} midpoint_distance_same_kind={nearest} merge_changed={}",
            preserved.get(&(a, b)) != Some(&n)
        );
    }
    eprintln!(
        "[topology] same_kind exact={} nearby={} unmatched={} radius={length}",
        matched[0], matched[1], matched[2]
    );
    [source_counts, edit_counts, merged_counts]
}

#[test]
fn coordinate_merge_exposes_new_defects() {
    let raw = Uses::from([((0, 1), 2), ((2, 3), 2), ((0, 2), 1)]);
    let map = HashMap::from([(0, 0), (1, 1), (2, 0), (3, 1)]);
    let (before, _) = defects("raw", &raw);
    let (merged, counts) = defects("merged", &Uses::from([((0, 1), 4), ((0, 0), 1)]));
    assert_eq!(merged.len(), 2);
    assert_eq!(counts, [0, 1, 1]);
    assert!(merge_preserves(&before, &map).is_empty());
    assert_eq!(segment_distance(DVec3::X, DVec3::ZERO, DVec3::ZERO), 1.);
    assert_eq!(segment_distance(DVec3::X, DVec3::ZERO, 2. * DVec3::X), 0.);
}

#[test]
fn collapsed_edges_are_distinct_even_with_two_uses() {
    let uses = Uses::from([((1, 1), 2), ((2, 3), 1), ((4, 5), 3), ((6, 7), 2)]);
    let (bad, counts) = defects("example", &uses);
    assert_eq!(counts, [1, 1, 1]);
    assert_eq!(bad.len(), 3);
}

fn run_case(input: &RawMesh, target: QuadTarget, samples: usize) -> Result<report::Metrics> {
    let start = Instant::now();
    let r = quad_remesh(
        input,
        QuadOptions {
            use_density: false,
            output: Default::default(),
            target,
            feature_angle: 30.,
            variant: 0,
            adaptive: None,
            symmetry: [false; 3],
            keep_groups: false,
            smooth_groups: 0.,
            freeze_border: true,
        },
    )
    .map_err(anyhow::Error::msg)?;
    let remesh_seconds = start.elapsed().as_secs_f64();
    eprintln!("{} quads after {:.2}s", r.quads, remesh_seconds);
    ensure!(
        r.quads > 0 && r.edit.added_faces.iter().all(|f| f.len() >= 3),
        "empty or invalid output"
    );
    ensure!(
        r.edit.moved.is_empty() && r.edit.removed.len() == input.face_count(),
        "expected whole-mesh replacement"
    );
    // Reindex only the live corners. Removed input vertices must never be sampled on output.
    let mut out = RawMesh::new("result");
    let mut ids = HashMap::new();
    let mut edges = HashMap::new();
    for face in &r.edit.added_faces {
        let mut q = vec![0; face.len()];
        for (v, &i) in q.iter_mut().zip(face) {
            let i = i as usize;
            let p = if i < input.vertex_count() {
                input.positions()[i]
            } else {
                r.edit.added_points[i - input.vertex_count()]
            };
            *v = *ids
                .entry(p.map(|x| if x == 0. { 0 } else { x.to_bits() }))
                .or_insert_with(|| out.add_vertex(p));
        }
        ensure!(out.add_face(&q), "invalid polygon");
        for i in 0..q.len() {
            let (a, b) = (q[i], q[(i + 1) % q.len()]);

            *edges.entry((a.min(b), a.max(b))).or_insert(0usize) += 1;
        }
    }
    // Count mode has no prescribed edge length. Use the measured median
    // for proximity reporting only, never for classifying an inherited edge.
    let radius = match target {
        QuadTarget::Length(l) => l,
        QuadTarget::Count(_) => {
            let point = |i: u32| DVec3::from_array(out.positions()[i as usize].map(f64::from));
            let mut lengths: Vec<_> = edges
                .keys()
                .filter(|(a, b)| a != b)
                .map(|&(a, b)| point(a).distance(point(b)))
                .collect();
            ensure!(!lengths.is_empty(), "no noncollapsed edges");
            let mid = lengths.len() / 2;
            *lengths.select_nth_unstable_by(mid, f64::total_cmp).1
        }
    };
    let topology = diagnose_edges(input, &r.edit.added_faces, &out, &edges, radius);
    let original = Surface::new(input)?;
    let result = Surface::new(&out)?;
    if std::env::var_os("MF_PATCH_AUDIT").is_some() {
        audit_patches(input, &original, &out, &result, &r.edit.added_faces)?;
    }
    let (forward, reverse, refined_peaks) = {
        let mut peaks = distance::Peaks::default();
        let forward = original.measure(&result, samples, Some(&mut peaks))?;
        let forward_peak = original.refine(&result, peaks.best()?, TOL)?;
        println!(
            "refined input_to_output interval_mm=[{},{}]",
            forward_peak.hit.distance,
            forward_peak.hit.distance + TOL
        );
        for (kind, peak) in [
            ("area", peaks.area),
            ("vertex", peaks.vertex),
            ("refined", Some(forward_peak)),
        ] {
            let p = peak.context("missing forward peak")?;
            println!(
                "input_to_output {kind} input_face={} input_triangle={:?} xyz={:?} output_face={} nearest={:?} distance={}",
                p.face,
                p.triangle,
                p.sample,
                result.face_id(p.hit.triangle),
                p.hit.point,
                p.hit.distance
            );
        }
        let mut peaks = distance::Peaks::default();
        let reverse = result.measure(&original, samples, Some(&mut peaks))?;
        let area = peaks.area.context("missing output sample")?;
        let vertex = peaks.vertex.context("missing output vertex")?;
        let refined = result.refine(&original, peaks.best()?, TOL)?;
        if let Ok(spec) = std::env::var("MF_QUAD_TRACE_FORWARD") {
            let mut fields = spec.split(',');
            let id = fields.next().context("missing face")?.parse::<usize>()?;
            let mut coord =
                || -> Result<f64> { Ok(fields.next().context("missing coordinate")?.parse()?) };
            let q = DVec3::new(coord()?, coord()?, coord()?);
            ensure!(
                result.face_id(forward_peak.hit.triangle) == id
                    && q.distance(forward_peak.sample) < 1e-6,
                "forward witness or nearest face changed"
            );
        }
        let span = dimensions(input);
        println!(
            "raw input_span={span:?} output_span={:?} input_diagonal={} mm_per_unit=1",
            dimensions(&out),
            span.length()
        );
        for (name, p, border) in [
            (
                "forward",
                forward_peak,
                original.boundary_distance(input, forward_peak),
            ),
            ("reverse", refined, result.boundary_distance(&out, refined)),
        ] {
            println!(
                "peak={name} polygon_boundary_distance={border} percent_input_diagonal={} percent_input_z={}",
                100. * p.hit.distance / span.length(),
                100. * p.hit.distance / span.z
            );
        }
        let point = |v: u32| DVec3::from_array(out.positions()[v as usize].map(f64::from));
        for (simple, c) in open_components(&edges) {
            let gap = |p| {
                c.iter()
                    .map(|&(a, b)| segment_distance(p, point(a), point(b)))
                    .fold(f64::INFINITY, f64::min)
            };
            println!(
                "open_component simple={simple} edges={} start={:?} forward_gap={} forward_hit_gap={} reverse_gap={}",
                c.len(),
                point(c[0].0),
                gap(forward_peak.sample),
                gap(forward_peak.hit.point),
                gap(refined.sample)
            );
        }
        if let Ok(id) = std::env::var("MF_QUAD_TRACE_FACE") {
            let expected = id.parse::<usize>()?;
            ensure!(
                refined.face == expected,
                "refined peak moved to face {}, expected {expected}",
                refined.face
            );
        }
        for (kind, p) in [("area", area), ("vertex", vertex), ("refined", refined)] {
            let face = out.face(p.face);
            let edit = &r.edit.added_faces[p.face];
            let source = original.face_id(p.hit.triangle);
            println!(
                "output_to_input {kind} output_face={} output_triangle={:?} xyz={:?} input_face={source} input_vertices={:?} nearest={:?} distance={}",
                p.face,
                p.triangle,
                p.sample,
                input.face(source),
                p.hit.point,
                p.hit.distance
            );
            for (i, &a) in face.iter().enumerate() {
                let b = face[(i + 1) % face.len()];
                let pos = |v: u32| {
                    forge_geom::DVec3::from_array(out.positions()[v as usize].map(f64::from))
                };
                let q = pos(a);
                let h = original.nearest(q)?;
                println!(
                    "  vertex={a} edit_id={} kept={} xyz={q:?} corner_error={} input_face={} edge_to={b} length={} uses={}",
                    edit[i],
                    (edit[i] as usize) < input.vertex_count(),
                    h.distance,
                    original.face_id(h.triangle),
                    q.distance(pos(b)),
                    edges[&(a.min(b), a.max(b))]
                );
            }
        }
        println!(
            "refined output_to_input interval_mm=[{},{}]",
            refined.hit.distance,
            refined.hit.distance + TOL
        );
        (forward, reverse, [forward_peak, refined])
    };
    Ok(report::Metrics {
        quads: r.quads,
        other: r.faces - r.quads,
        triangles: out.triangle_count(),
        topology,
        remesh_seconds,
        refined_peaks: Some(refined_peaks),
        input_edges: r.open_edges,
        output_edges: edges.values().filter(|&&n| n != 2).count(),
        forward,
        reverse,
        seconds: start.elapsed().as_secs_f64(),
    })
}

#[test]
#[ignore = "full-resolution external scans; run sequentially in release mode"]
fn benchmark_matrix() -> Result<()> {
    ensure!(!cfg!(debug_assertions), "use --release");
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
    let version = provenance()?;
    println!("{version}");
    if let Some(build) = std::env::var_os("MF_REPLAY") {
        let length = match build.to_str() {
            Some("121") => 7.643319638555042,
            Some("147") => 7.352604696678261,
            Some("122") => 7.195768447759214,
            _ => anyhow::bail!("MF_REPLAY must be 121, 122 or 147"),
        };
        let (name, n) = MODELS[0];
        let input = forge_io::stl::read_stl(&root.join(name), 1.)?.mesh;
        ensure!(input.triangle_count() == n, "unexpected replay input");
        println!("model={name} replay={build:?} length={length}");
        let m = run_case(&input, QuadTarget::Length(length), SAMPLES)?;
        println!(
            "replay quads={} other={} triangles={} input_edges={} output_edges={} forward_max={} forward_mean={} reverse_max={} reverse_mean={}",
            m.quads,
            m.other,
            m.triangles,
            m.input_edges,
            m.output_edges,
            m.forward.max,
            m.forward.mean,
            m.reverse.max,
            m.reverse.mean
        );
        return Ok(());
    }
    let model = std::env::var("MF_MODEL").unwrap_or_default();
    let selected = std::env::var("MF_TARGET")
        .ok()
        .map(|s| s.parse::<u64>())
        .transpose()?;
    let mut report = report::Report::new(&version)?;
    let mut count = 0;
    let mut failures = 0;
    for (name, n) in MODELS {
        if !name.contains(&model) {
            continue;
        }
        let mesh = forge_io::stl::read_stl(&root.join(name), 1.)
            .with_context(|| name)?
            .mesh;
        ensure!(
            mesh.triangle_count() == n,
            "unexpected input size for {name}"
        );
        for t in TARGETS {
            if selected.is_some_and(|x| x != t) {
                continue;
            }
            count += 1;
            eprintln!("Starting {name} {t}");
            let result = measure(&mesh, t, SAMPLES);
            if !report.record(name, n, t, result)? {
                failures += 1;
            }
        }
    }
    ensure!(count > 0, "no matching cases");
    ensure!(failures == 0, "{failures}/{count} cases failed");
    Ok(())
}

fn plate(z: f32) -> RawMesh {
    let mut mesh = RawMesh::new("plate");
    for p in [[0., 0., z], [1., 0., z], [1., 1., z], [0., 1., z]] {
        mesh.add_vertex(p);
    }
    assert!(mesh.add_face(&[0, 1, 2, 3]));
    mesh
}

#[test]
fn identical_and_offset_surfaces() -> Result<()> {
    let a = plate(0.);
    let b = plate(2.5);
    let x = Surface::new(&a)?;
    let y = Surface::new(&b)?;
    assert_eq!(dimensions(&a), DVec3::X + DVec3::Y);
    let centre = (DVec3::X + DVec3::Y) * 0.5;
    let peak = distance::Peak {
        face: 0,
        triangle: [0, 1, 2],
        sample: centre,
        hit: y.nearest(centre)?,
    };
    assert_eq!(x.boundary_distance(&a, peak), 0.5);
    assert_eq!(
        x.boundary_distance(
            &a,
            distance::Peak {
                sample: DVec3::X * 0.5,
                ..peak
            }
        ),
        0.
    );
    assert!(x.to(&x, 1000)?.max < 1e-12);
    for d in [x.to(&y, 1000)?, y.to(&x, 1000)?] {
        assert!((d.mean - 2.5).abs() < 1e-12 && (d.max - 2.5).abs() < 1e-12);
    }
    Ok(())
}

#[test]
fn missing_feature_and_area_weighting() -> Result<()> {
    let mut full = plate(0.);
    // Extra triangle has half the plate's area, one third of the total.
    for p in [[0., 0., 3.], [1., 0., 3.], [1., 1., 3.]] {
        full.add_vertex(p);
    }
    assert!(full.add_face(&[4, 5, 6]));
    let reduced = plate(0.);
    let a = Surface::new(&full)?;
    let b = Surface::new(&reduced)?;
    let d = a.to(&b, 3000)?;
    assert_eq!(d, a.to(&b, 3000)?);
    assert!((d.max - 3.).abs() < 1e-12 && (d.mean - 1.).abs() < 1e-12);
    assert!(b.to(&a, 3000)?.max < 1e-12);
    Ok(())
}

#[test]
fn invalid_meshes_are_rejected() {
    assert!(Surface::new(&RawMesh::new("empty")).is_err());
    assert!(Surface::new(&plate(f32::NAN)).is_err());
    let mut line = RawMesh::new("degenerate");
    for x in 0..3 {
        line.add_vertex([x as f32, 0., 0.]);
    }
    line.add_face(&[0, 1, 2]);
    assert!(Surface::new(&line).is_err());
}

#[test]
fn remesh_small_sphere() -> Result<()> {
    // Six outward-facing grids on a 10 mm radius sphere.
    use forge_geom::DVec3;
    let mut m = RawMesh::new("sphere");
    let n = 12;
    for axis in 0..3 {
        for sign in [-1., 1.] {
            let a = DVec3::AXES[axis] * sign;
            let b = DVec3::AXES[(axis + 1) % 3];
            let c = a.cross(b);
            let base = m.vertex_count() as u32;
            for j in 0..=n {
                for i in 0..=n {
                    let q = a * n as f64
                        + b * (2. * i as f64 - n as f64)
                        + c * (2. * j as f64 - n as f64);
                    m.add_vertex((q.normalize() * 10.).as_vec3().to_array());
                    if i * j != 0 {
                        let k = base + j * (n + 1) + i;
                        m.add_face(&[k - n - 2, k - n - 1, k]);
                        m.add_face(&[k - n - 2, k, k - 1]);
                    }
                }
            }
        }
    }
    let result = measure(&m, 240, 4096)?;
    assert!(result.quads.abs_diff(240) <= 12, "{} quads", result.quads);
    assert_eq!(result.output_edges, 0);
    assert_eq!(result.topology, [[0; 3]; 3]);
    let [a, b] = result.refined_peaks.unwrap();
    assert!(a.hit.distance >= result.forward.max && b.hit.distance >= result.reverse.max);
    assert!(a.face < m.face_count() && b.face < result.quads + result.other);
    report::check_columns(&result)?;
    for d in [result.forward, result.reverse] {
        assert!(d.max < 1.0 && d.mean < 0.25, "{d:?}");
    }
    Ok(())
}

#[test]
fn peaks_keep_polygon_ids_after_degenerate_triangles() -> Result<()> {
    let mut mesh = RawMesh::new("fan");
    for p in [[0., 0., 1.], [1., 0., 1.], [1., 1., 1.], [0., 1., 3.]] {
        mesh.add_vertex(p);
    }
    mesh.add_face(&[0, 0, 0]);
    mesh.add_face(&[0, 1, 2, 3]);
    let base = plate(0.);
    let source = Surface::new(&mesh)?;
    let target = Surface::new(&base)?;
    let mut peaks = distance::Peaks::default();
    let measured = source.measure(&target, 100, Some(&mut peaks))?;
    assert_eq!(measured, source.to(&target, 100)?);
    let vertex = peaks.vertex.unwrap();
    assert_eq!(vertex.face, 1);
    assert_eq!(vertex.triangle, [0, 2, 3]);
    assert_eq!(vertex.hit.distance, 3.);
    assert_eq!(source.face_id(0), 1);
    assert_eq!(source.face_id(1), 1);
    assert_eq!(peaks.area.unwrap().face, 1);
    Ok(())
}

#[test]
fn refinement_finds_a_gap_between_projected_corners() -> Result<()> {
    let sheet = plate(0.);
    let mut strips = RawMesh::new("two strips");
    for x in [0., 0.75] {
        let b = strips.vertex_count() as u32;
        for p in [
            [x, 0., 0.],
            [x + 0.25, 0., 0.],
            [x + 0.25, 1., 0.],
            [x, 1., 0.],
        ] {
            strips.add_vertex(p);
        }
        strips.add_face(&[b, b + 1, b + 2, b + 3]);
    }
    let source = Surface::new(&sheet)?;
    let target = Surface::new(&strips)?;
    let mut peaks = distance::Peaks::default();
    source.measure(&target, 1, Some(&mut peaks))?;
    let vertex = peaks.vertex.unwrap();
    assert_eq!(vertex.hit.distance, 0.);
    let refined = source.refine(&target, vertex, 0.01)?;
    assert!((refined.hit.distance - 0.25).abs() <= 0.01);
    assert_eq!(refined.face, 0);
    Ok(())
}
