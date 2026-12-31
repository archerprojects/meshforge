//! MeshForge — voxel integration and scan validation | v1.0.0 | Thursday 31 December 2026
use forge_analyse::thickness::thickness_at;
use forge_geom::{DVec3, winding::Winding};
use forge_mesh::raw::RawMesh;
use forge_rebuild::{
    convert,
    extract::{refine::remesh, surface},
};
use std::collections::HashMap;

// Extrude a stepped profile. The flange centred at y=0.5 falls between
// the requested 1 mm grid planes, while the thick block spans several.
fn flange(width: f32, reverse: bool) -> RawMesh {
    let mut m = RawMesh::new("flange");
    let a = 0.5 - width / 2.;
    let b = 0.5 + width / 2.;
    let profile = [
        [-9.5, -3.5],
        [0., -3.5],
        [0., a],
        [5.5, a],
        [5.5, b],
        [0., b],
        [0., 3.5],
        [-9.5, 3.5],
        [-9.5, a],
        [-9.5, b],
    ];
    for z in [-2.5, 2.5] {
        for [x, y] in profile {
            m.add_vertex([x, y, z]);
        }
    }
    let mut add = |mut f: [u32; 4]| {
        if reverse {
            f.reverse();
        }
        assert!(m.add_face(&f));
    };
    for f in [[0, 1, 2, 8], [8, 2, 5, 9], [9, 5, 6, 7], [2, 3, 4, 5]] {
        add([f[3], f[2], f[1], f[0]]);
        add(f.map(|i| i + 10));
    }
    let rim = [0, 1, 2, 3, 4, 5, 6, 7, 9, 8];
    for (&i, &j) in rim.iter().zip(rim.iter().cycle().skip(1)) {
        add([i, j, j + 10, i + 10]);
    }
    m
}

fn closed(m: &RawMesh) {
    let mut edges = HashMap::new();
    for (_, tri) in m.display_triangles() {
        for (&a, &b) in tri.iter().zip(tri.iter().cycle().skip(1)) {
            *edges.entry((a, b)).or_insert(0) += 1;
        }
    }
    assert!(!edges.is_empty());
    for (&(a, b), &n) in &edges {
        assert_eq!(n, 1);
        assert_eq!(edges.get(&(b, a)), Some(&1));
    }
}

#[test]
fn recovers_attached_subvoxel_flange() {
    for reversed in [false, true] {
        let m = flange(0.7, reversed);
        let g = convert::from_mesh(&m, 1.).unwrap();
        let plain = surface(&g).unwrap();
        let tip = DVec3::new(4., 0.5, 0.);
        assert!(!Winding::build(plain.positions(), &plain.triangles()).inside(tip));
        let result = remesh(&m, 1., thickness_at).unwrap();
        assert!(result.thin_faces.values().any(|&d| (d - 0.7).abs() < 1e-5));
        assert!(result.refined_cells > 0);
        let out = result.mesh.unwrap();
        closed(&out);
        let w = Winding::build(out.positions(), &out.triangles());
        assert!(w.inside(tip));
        assert!(w.inside(DVec3::new(-5., 0., 0.)));
        assert!(!w.inside(tip + DVec3::Y));
        let far = |mesh: &RawMesh| {
            mesh.positions()
                .iter()
                .copied()
                .filter(|p| p[0] < -6.)
                .collect::<Vec<_>>()
        };
        assert_eq!(far(&plain), far(&out));
    }
}

#[test]
fn thick_walls_leave_extraction_unchanged() {
    let m = flange(2., false);
    let plain = surface(&convert::from_mesh(&m, 1.).unwrap()).unwrap();
    let r = remesh(&m, 1., thickness_at).unwrap();
    assert!(r.thin_faces.is_empty());
    assert_eq!(r.refined_cells, 0);
    let out = r.mesh.unwrap();
    assert_eq!(plain.positions(), out.positions());
    assert_eq!(plain.triangles(), out.triangles());
}

#[test]
fn unresolved_wall_keeps_warning_even_without_output() {
    let mut m = RawMesh::new("between planes");
    for i in 0..8u32 {
        m.add_vertex([
            if i & 1 == 0 { -2. } else { 2. },
            if i & 2 == 0 { 0.15 } else { 0.35 },
            if i & 4 == 0 { -2. } else { 2. },
        ]);
    }
    for face in [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ] {
        assert!(m.add_face(&face));
    }
    let r = remesh(&m, 1., thickness_at).unwrap();
    assert!(r.mesh.is_none());
    assert_eq!(r.thin_faces.keys().copied().collect::<Vec<_>>(), [2, 3]);
}

// Each ignored case runs in a fresh release test process so VmHWM is
// independent of earlier cases. STL units are read at 1 mm per unit.
use forge_analyse::{compare::compare, statistics::statistics};
use forge_repair::inspect::{Kind, Values, inspect, inspect_with_cavities};
use std::time::Instant;

fn peak_kib() -> Option<usize> {
    std::fs::read_to_string("/proc/self/status")
        .ok()?
        .lines()
        .find_map(|line| line.strip_prefix("VmHWM:"))?
        .split_whitespace()
        .next()?
        .parse()
        .ok()
}

fn audit(label: &str, m: &RawMesh) -> (bool, usize) {
    let stats = statistics(m);
    let report = inspect(
        m,
        &Values {
            min_thickness: 0.,
            ..Values::default()
        },
    );
    let elements = |kind| report.count(kind).1;
    let open = elements(Kind::OpenEdges);
    let over = elements(Kind::OverSharedEdges);
    let fans = elements(Kind::NonManifoldPoints);
    let flipped = elements(Kind::FlippedNormals);
    let duplicate = elements(Kind::DuplicateFaces);
    let zero = elements(Kind::ZeroAreaFaces);
    let crossing = elements(Kind::SelfIntersections);
    let cavities = report.count(Kind::UndrainedCavities).0;
    let closed = stats.volume.is_some() && open == 0 && over == 0 && fans == 0;
    println!(
        "{label} triangles={} size_mm={:?} shells={} cavities={cavities} volume_mm3={:?} closed_manifold={closed} open={open} over={over} nonmanifold_points={fans} flipped={flipped} duplicate={duplicate} zero_area={zero} crossing_elements={crossing}",
        m.triangle_count(),
        stats.size,
        stats.shells,
        stats.volume
    );
    (
        closed && crossing == 0 && flipped == 0 && duplicate == 0 && zero == 0,
        cavities,
    )
}

fn span(m: &RawMesh) -> DVec3 {
    let (lo, hi) = m.bounds().expect("bounds");
    DVec3::from_array(hi.map(f64::from)) - DVec3::from_array(lo.map(f64::from))
}

fn nested_boxes() -> RawMesh {
    let mut hollow = RawMesh::new("cavity");
    for r in [4.5f32, 2.25] {
        let base = hollow.vertex_count() as u32;
        for i in 0..8u32 {
            hollow.add_vertex([0, 1, 2].map(|k| if i & (1u32 << k) != 0 { r } else { -r }));
        }
        for mut face in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            if base != 0 {
                face.reverse();
            }
            assert!(hollow.add_face(&face.map(|i| base + i)));
        }
    }
    hollow
}

#[test]
fn alpha_wrap_fills_enclosed_void_and_tracks_offset() {
    use forge_rebuild::alpha_wrap::wrap;
    let source = nested_boxes();
    for offset in [0.5, 1.] {
        let out = wrap(&source, 1., offset).unwrap();
        closed(&out);
        assert_eq!(statistics(&out).shells, 1);
        assert!(self_intersecting_faces(&out).is_empty());
        assert!(
            (span(&out) - span(&source) - DVec3::splat(2. * offset))
                .abs()
                .max_element()
                < offset * 0.6
        );
    }
    for (r, d) in [(0., 1.), (1., f64::NAN), (1., 0.0001)] {
        assert!(wrap(&source, r, d).is_err());
    }
}

#[test]
fn alpha_wrap_radius_bridges_gap_between_open_sheets() {
    let mut source = RawMesh::new("open");
    for z in [-2., 2.] {
        let base = source.vertex_count() as u32;
        for [x, y] in [[-4., -4.], [4., -4.], [4., 4.], [-4., 4.]] {
            source.add_vertex([x, y, z]);
        }
        assert!(source.add_face(&[0, 1, 2, 3].map(|i| base + i)));
    }
    for (alpha, shells) in [(0.75, 2), (2., 1)] {
        let out = forge_rebuild::alpha_wrap::wrap(&source, alpha, 0.5).unwrap();
        closed(&out);
        assert_eq!(statistics(&out).shells, shells);
        assert!(self_intersecting_faces(&out).is_empty());
    }
}

#[test]
fn cavity_and_flange_spacing_sweep() {
    let hollow = nested_boxes();
    let plate = flange(0.7, false);
    let tip = DVec3::new(4., 0.5, 0.);
    for h in [1., 0.5] {
        let out = remesh(&hollow, h, thickness_at).unwrap().mesh.unwrap();
        closed(&out);
        let w = Winding::build(out.positions(), &out.triangles());
        let error = span(&out) - span(&hollow);
        println!(
            "cavity spacing={h} span_error_mm={error:?} centre={} wall={}",
            w.at(DVec3::ZERO),
            w.at(3.5 * DVec3::X)
        );
        assert!(error.abs().max_element() < h * 0.5);
        assert!(w.at(DVec3::ZERO).abs() < 0.05);
        assert!(w.inside(3.5 * DVec3::X));
        assert_eq!(statistics(&out).shells, 2);
        let plain = surface(&convert::from_mesh(&plate, h).unwrap()).unwrap();
        let r = remesh(&plate, h, thickness_at).unwrap();
        let out = r.mesh.unwrap();
        closed(&out);
        let contains = |m: &RawMesh| Winding::build(m.positions(), &m.triangles()).inside(tip);
        println!(
            "flange width_mm=0.7 spacing={h} plain_tip={} adaptive_tip={} thin_faces={} refined_cells={}",
            contains(&plain),
            contains(&out),
            r.thin_faces.len(),
            r.refined_cells
        );
        assert_eq!(contains(&plain), h < 0.7);
        assert!(contains(&out));
    }
}

/// MF_VOXEL_SCAN=ox|pipe|buffalo MF_VOXEL_DIVISOR=100|200
/// cargo test --release -p meshforge --test voxel scan_validation -- --ignored --nocapture
#[test]
#[ignore = "external STL scans, one release process per case"]
fn scan_validation() -> anyhow::Result<()> {
    use anyhow::{Context, ensure};
    ensure!(!cfg!(debug_assertions), "use --release");
    let (name, expected) = match std::env::var("MF_VOXEL_SCAN")?.as_str() {
        "ox" => ("WallStreetOx.stl", 23372),
        "pipe" => ("spiritmith-breathpipe-07-26l.stl", 76750),
        "buffalo" => ("Bull-Buffalo.stl", 300214),
        _ => anyhow::bail!("unknown scan"),
    };
    let div = std::env::var("MF_VOXEL_DIVISOR")?.parse::<u32>()?;
    ensure!(matches!(div, 100 | 200), "use 100 or 200");
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../..")
        .join(name);
    let input = forge_io::stl::read_stl(&path, 1.)?.mesh;
    ensure!(
        input.triangle_count() == expected,
        "unexpected source triangle count"
    );
    let size = span(&input);
    let h = ((size.length() / f64::from(div) * 1e4).round() / 1e4).clamp(0.001, 1000.);
    println!(
        "MeshForge v0.0.185 scan={name} triangles={expected} diagonal_divisor={div} voxel_mm={h} input_mm={size:?} load_peak_kib={:?}",
        peak_kib()
    );
    let start = Instant::now();
    if std::env::var_os("MF_ALPHA_WRAP").is_some() {
        let out =
            forge_rebuild::alpha_wrap::wrap(&input, 4. * h, 2. * h).map_err(anyhow::Error::msg)?;
        println!(
            "wrap elapsed={:?} peak_kib={:?}",
            start.elapsed(),
            peak_kib()
        );
        let (sealed, cavities) = audit("wrap", &out);
        ensure!(sealed && cavities == 0);
        ensure!(forge_repair::inspect::self_intersecting_faces(&out).is_empty());
        return Ok(());
    }
    let trace = std::env::var_os("MF_VOXEL_TRACE").is_some();
    let mut stages = Stages::default();
    let report = if trace {
        println!("trace enabled: elapsed time and memory include diagnostic work");
        remesh_traced(&input, h, thickness_at, |stage| stages.record(stage))
    } else {
        remesh(&input, h, thickness_at)
    }
    .map_err(anyhow::Error::msg)?;
    println!(
        "engine_seconds={:.3} engine_process_peak_kib={:?} thin_faces={} min_detected_mm={:?} below_half={} refined_cells={}",
        start.elapsed().as_secs_f64(),
        peak_kib(),
        report.thin_faces.len(),
        report.thin_faces.values().copied().reduce(f64::min),
        report.thin_faces.values().filter(|&&d| d < h * 0.5).count(),
        report.refined_cells
    );
    let out = report.mesh.context("no output")?;
    if trace {
        stages.cavities(&input, &out, h);
    }
    if name == "spiritmith-breathpipe-07-26l.stl" {
        check_passages(&input, &out, h)?;
    }
    let delta = span(&out) - size;
    println!(
        "delta_mm={delta:?} delta_pct={:?} max_abs_span_error_voxels={}",
        delta / size * 100.,
        delta.abs().max_element() / h
    );
    let (_, before) = audit("input", &input);
    let (manifold, after) = audit("output", &out);
    for (label, from, to) in [
        ("source_to_output", &input, &out),
        ("output_to_source", &out, &input),
    ] {
        let c = compare(from, to);
        ensure!(
            c.points.iter().all(|d| d.is_finite()),
            "missing comparison samples"
        );
        // Local shape fidelity (M09 acceptance): the mean and the 95th/99th
        // centiles of deviation show how well local detail is retained across
        // the surface, not just the single worst vertex; worst_at points to it.
        println!(
            "{label} vertex_samples={} rms_mm={} mean_abs_mm={} p95_mm={} p99_mm={} max_abs_mm={} worst_at={:?}",
            c.points.len(),
            c.rms,
            c.mean_abs,
            c.p95,
            c.p99,
            c.max_out.max(-c.max_in),
            c.worst_at
        );
    }
    println!(
        "cavity_count_change={} total_peak_kib={:?} elapsed_s={:.3}",
        after as i64 - before as i64,
        peak_kib(),
        start.elapsed().as_secs_f64()
    );
    ensure!(
        manifold,
        "output has invalid topology or intersecting faces"
    );
    ensure!(
        delta.abs().max_element() <= h,
        "span changed by more than one voxel"
    );
    Ok(())
}

use forge_geom::bvh::TriangleBvh;
use forge_rebuild::extract::refine::{Stage, remesh_traced};
use forge_repair::inspect::{Fault, self_intersecting_faces};
use std::collections::BTreeSet;

#[derive(Default)]
struct Stages {
    previous: BTreeSet<u32>,
    uniform: Option<Winding>,
    passes: usize,
}

fn cavity_faults(m: &RawMesh) -> Vec<Fault> {
    inspect(
        m,
        &Values {
            min_thickness: 0.,
            ..Values::default()
        },
    )
    .faults
    .into_iter()
    .filter(|f| f.kind == Kind::UndrainedCavities)
    .collect()
}

fn region(face: &[u32], cut: usize) -> usize {
    match face.iter().filter(|&&v| (v as usize) < cut).count() {
        0 => 2,
        n if n == face.len() => 0,
        _ => 1,
    }
}

impl Stages {
    fn record(&mut self, stage: Stage<'_>) {
        let (pass, cut, m) = match stage {
            Stage::Uniform(Ok(m)) => {
                println!(
                    "uniform faces={} crossing_faces={} cavities={}",
                    m.face_count(),
                    self_intersecting_faces(m).len(),
                    cavity_faults(m).len()
                );
                self.uniform = Some(Winding::build(m.positions(), &m.triangles()));
                return;
            }
            Stage::Uniform(Err(e)) => {
                println!("uniform unavailable: {e}");
                return;
            }
            Stage::Adaptive {
                pass,
                coarse_vertices,
                mesh,
            } => (pass, coarse_vertices, mesh),
        };
        assert_eq!(pass, self.passes);
        self.passes += 1;
        let current: BTreeSet<_> = self_intersecting_faces(m).into_iter().collect();
        let mut boundary = vec![false; m.vertex_count()];
        for (_, tri) in m.display_triangles() {
            if region(&tri, cut) == 1 {
                for v in tri {
                    boundary[v as usize] = true;
                }
            }
        }
        let mut by_region = [0; 3];
        let mut touching = 0;
        for &id in &current {
            let f = m.face(id as usize);
            let class = region(f, cut);
            by_region[class] += 1;
            let adjacent = f.iter().any(|&v| boundary[v as usize]);
            touching += usize::from(adjacent);
            let centre = f
                .iter()
                .map(|&v| DVec3::from_array(m.positions()[v as usize].map(f64::from)))
                .sum::<DVec3>()
                / 3.;
            println!(
                "cross pass={pass} face={id} class={} touches_transition={adjacent} centre={centre:?}",
                ["coarse", "mixed", "fine"][class]
            );
        }
        println!(
            "adaptive pass={pass} crossing_faces={} coarse={} mixed={} fine={} touching_transition={touching} newly_flagged={} cleared={} cavities={}",
            current.len(),
            by_region[0],
            by_region[1],
            by_region[2],
            current.difference(&self.previous).count(),
            self.previous.difference(&current).count(),
            cavity_faults(m).len()
        );
        assert!(
            pass == 0 || current.is_subset(&self.previous),
            "new crossing faces in pass {pass}"
        );
        self.previous = current;
    }

    fn cavities(&self, input: &RawMesh, out: &RawMesh, h: f64) {
        let tri = input.triangles();
        let source = Winding::build(input.positions(), &tri);
        let bvh = TriangleBvh::build(input.positions(), &tri);
        let result = Winding::build(out.positions(), &out.triangles());
        let mut classes = std::collections::BTreeMap::new();
        let mut id = 0;
        inspect_with_cavities(
            out,
            &Values {
                min_thickness: 0.,
                ..Values::default()
            },
            |packed, f, faces| {
                let mut class = "unresolved";
                let mut uniform_state = "unknown";
                let mut evidence = Vec::new();
                let mut p = Vec::with_capacity(3 * faces.len());
                for &face in faces {
                    let corners = packed.face(face as usize);
                    assert_eq!(corners.len(), 3);
                    p.extend(corners.iter().map(|&i| packed.positions()[i as usize]));
                }
                let shell = Winding::build(&p, &(0..p.len() as u32).collect::<Vec<_>>());
                let (lo, hi) = f.bounds;
                let centre = (lo + hi) * 0.5;
                let mut probes = vec![centre, f.anchor];
                for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
                    let d = (hi - lo) * axis * 0.2;
                    probes.extend([centre + d, centre - d]);
                }
                // A concave shell can have its centre outside. Also sample
                // just inside several faces along their inward-to-void normal.
                for t in p.as_chunks::<3>().0.iter().step_by((p.len() / 36).max(1)) {
                    let [a, b, c] = t.map(|v| DVec3::from_array(v.map(f64::from)));
                    probes.push(
                        (a + b + c) / 3.
                            + (b - a).cross(c - a).normalize_or_zero() * f.size() * 0.01,
                    );
                }
                for q in probes {
                    if shell.at(q).abs() < 0.75 || result.at(q).abs() > 0.25 {
                        continue;
                    }
                    let hit = bvh
                        .nearest(input.positions(), &tri, q, f64::INFINITY)
                        .unwrap();
                    evidence.push((
                        source.at(q).abs(),
                        self.uniform.as_ref().map(|w| w.at(q).abs()),
                        hit.distance,
                        hit.triangle,
                    ));
                }
                if !evidence.is_empty() {
                    class = classify(evidence.iter().map(|e| e.0));
                    if self.uniform.is_some() {
                        uniform_state = classify(evidence.iter().filter_map(|e| e.1));
                    }
                }
                *classes.entry(class).or_insert(0usize) += 1;
                let void = evidence.iter().filter(|e| e.0 <= 0.25).count();
                let solid = evidence.iter().filter(|e| e.0 >= 0.75).count();
                let ambiguous = evidence.len() - void - solid;
                println!("probe_counts id={id} void={void} material={solid} ambiguous={ambiguous}");
                let nearest = evidence
                    .iter()
                    .min_by(|x, y| x.2.total_cmp(&y.2))
                    .map(|e| (e.2, e.3));
                println!(
                    "cavity id={id} anchor_mm={:?} diagonal_mm={} diagonal_voxels={} faces={} probes={} source={class} uniform={uniform_state} nearest_input_mm_and_triangle={nearest:?}",
                    f.anchor,
                    f.size(),
                    f.size() / h,
                    f.elements,
                    evidence.len()
                );
                id += 1;
            },
        );
        println!("cavity_evidence {classes:?}");
        assert_eq!(id, cavity_faults(out).len());
        assert!(
            !classes.contains_key("unresolved"),
            "cavity has no interior probes"
        );
    }
}

// Keep a wide uncertainty interval around the production 0.5 threshold.
// Empty source samples can also be part of a channel open to the exterior.
fn classify(values: impl Iterator<Item = f64>) -> &'static str {
    let (mut min, mut max) = (f64::INFINITY, 0f64);
    for v in values {
        min = min.min(v);
        max = max.max(v);
    }
    if !min.is_finite() {
        "unresolved"
    } else if min >= 0.75 {
        "material"
    } else if max <= 0.25 {
        "void"
    } else {
        "mixed_or_uncertain"
    }
}

#[test]
fn diagnostics_preserve_geometry_and_identify_transitions() {
    let input = flange(0.7, false);
    let plain = remesh(&input, 1., thickness_at).unwrap().mesh.unwrap();
    let mut stages = Stages::default();
    let traced = remesh_traced(&input, 1., thickness_at, |stage| {
        if let Stage::Adaptive {
            mesh,
            coarse_vertices,
            ..
        } = &stage
        {
            assert!(
                mesh.display_triangles()
                    .any(|(_, f)| region(&f, *coarse_vertices) == 1)
            );
        }
        stages.record(stage);
    })
    .unwrap()
    .mesh
    .unwrap();
    assert_eq!(stages.passes, 3);
    assert_eq!(traced.positions(), plain.positions());
    assert_eq!(traced.triangles(), plain.triangles());
    assert_eq!(classify([0., 1.].into_iter()), "mixed_or_uncertain");
    assert_eq!(classify([0., 0.1].into_iter()), "void");
    assert_eq!(classify([0.9, 1.].into_iter()), "material");
}

// Millimetre landmarks from cross-sections of the 76,750-triangle
// Breathpipe fixture. Each route starts outside the main bore and ends
// beyond the mouthpiece. Reflect only X to follow the other side wall.
fn passage(side: f64) -> Vec<DVec3> {
    [
        [0., 12., -5.],
        [0., 3., -5.],
        [0., 3., -22.],
        [0., 0., -27.],
        [4.8, -1.2, -27.],
        [6.9, -1.2, -24.],
        [7.2, -1.2, -22.],
        [7.2, -1.2, -18.5],
        [12.5, -1.2, 1.],
        [12.5, -1.2, 3.],
        [12., -1.2, 5.],
        [10.5, -1.2, 7.],
        [7., -0.5, 9.],
        [4., 0.5, 12.],
        [0., 1.8, 14.],
        [0., 2.6, 19.],
        [0., 2.4, 23.],
        [0., 1., 25.],
        [0., -1., 26.5],
        [0., -4., 27.4],
        [0., -8., 27.6],
        [0., -13., 26.4],
        [0., -16., 25.7],
    ]
    .map(|[x, y, z]| DVec3::new(side * x, y, z))
    .to_vec()
}

// Distance to the surface is 1-Lipschitz. Subtract half the sample
// interval to bound clearance everywhere between adjacent samples.
fn clearance(mesh: &RawMesh, tri: &[u32], tree: &TriangleBvh, path: &[DVec3]) -> (f64, DVec3) {
    let mut minimum = (f64::INFINITY, DVec3::ZERO);
    for pair in path.windows(2) {
        let length = pair[0].distance(pair[1]);
        let steps = (length / 0.05).ceil().max(1.) as usize;
        for i in 0..=steps {
            let q = pair[0].lerp(pair[1], i as f64 / steps as f64);
            let d = tree
                .nearest(mesh.positions(), tri, q, 10.)
                .map_or(10., |hit| hit.distance);
            let lower = d - length / (2. * steps as f64);
            if lower < minimum.0 {
                minimum = (lower, q);
            }
        }
    }
    minimum
}

fn check_passages(input: &RawMesh, out: &RawMesh, h: f64) -> anyhow::Result<()> {
    let a = input.triangles();
    let b = out.triangles();
    let before = TriangleBvh::build(input.positions(), &a);
    let after = TriangleBvh::build(out.positions(), &b);
    let mut ok = true;
    for side in [-1., 1.] {
        let path = passage(side);
        let src = clearance(input, &a, &before, &path);
        let dst = clearance(out, &b, &after, &path);
        println!(
            "tube side={side} source_clearance_lower_mm={src:?} output_clearance_lower_mm={dst:?}"
        );
        let mut worst = 0f64;
        for z in -22..=4 {
            let z = f64::from(z);
            let pair = path.windows(2).find(|w| w[0].z <= z && z < w[1].z).unwrap();
            let q = pair[0].lerp(pair[1], (z - pair[0].z) / (pair[1].z - pair[0].z));
            for axis in [DVec3::X, DVec3::Y] {
                let span = |tree: &TriangleBvh, m: &RawMesh, t: &[u32]| -> anyhow::Result<f64> {
                    let hit = |d| {
                        tree.ray_cast(m.positions(), t, q, d)
                            .map(|r| r.t)
                            .ok_or_else(|| anyhow::anyhow!("missing tube wall at {q:?}"))
                    };
                    Ok(hit(axis)? + hit(-axis)?)
                };
                let error = (span(&before, input, &a)? - span(&after, out, &b)?).abs();
                worst = worst.max(error);
            }
        }
        println!(
            "tube side={side} sections=27 max_chord_error_mm={worst} error_voxels={}",
            worst / h
        );
        ok &= src.0 > 0. && dst.0 > 0. && worst <= h;
    }
    anyhow::ensure!(ok, "tube path or cross-section needs review");
    Ok(())
}

#[test]
fn complete_cavity_faces_survive_the_overlay_limit() {
    use forge_repair::inspect::MAX_SEGMENTS;
    let mesh = surface(&convert::from_mesh(&nested_boxes(), 0.5).unwrap()).unwrap();
    let mut count = 0;
    let report = inspect_with_cavities(
        &mesh,
        &Values {
            min_thickness: 0.,
            ..Values::default()
        },
        |m, f, faces| {
            assert_eq!(faces.len(), f.elements as usize);
            assert!(faces.len() * 3 > MAX_SEGMENTS);
            assert_eq!(f.segments.len(), MAX_SEGMENTS);
            let tri: Vec<_> = faces
                .iter()
                .flat_map(|&i| m.face(i as usize).iter().copied())
                .collect();
            assert!(Winding::build(m.positions(), &tri).at(DVec3::ZERO).abs() > 0.95);
            count += 1;
        },
    );
    assert_eq!(count, 1);
    assert_eq!(report.count(Kind::UndrainedCavities).0, count);
}

#[test]
fn passage_clearance_rejects_a_plug_between_samples() {
    let m = nested_boxes();
    let t = m.triangles();
    let tree = TriangleBvh::build(m.positions(), &t);
    assert!(clearance(&m, &t, &tree, &[DVec3::ZERO, DVec3::X]).0 > 1.);
    assert!(clearance(&m, &t, &tree, &[DVec3::ZERO, 6.02 * DVec3::X]).0 <= 0.);
}
