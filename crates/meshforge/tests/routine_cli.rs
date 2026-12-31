//! MeshForge — command-line routine checks | v1.0.0 | Thursday 31 December 2026
use forge_io::Format;
use forge_mesh::test_meshes::flipped_boxes;
use std::{
    fs,
    path::PathBuf,
    process::{Command, Output},
};

struct Fixture(PathBuf);

impl Fixture {
    fn new() -> Self {
        let path = std::env::temp_dir().join(format!(
            "mf routine {}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&path).unwrap();
        let dir = Self(path);
        fs::write(
            dir.0.join("Fix faces.toml"),
            r#"
format_version = 1
name = "Fix faces"
[[steps]]
selected_only = true
[steps.repair]
tool = "orient"
"#,
        )
        .unwrap();
        forge_io::write(
            &dir.0.join("in.obj"),
            Format::Obj,
            &flipped_boxes(10.),
            1.,
            None,
            None,
        )
        .unwrap();
        dir
    }

    fn run(&self, args: &[&str]) -> Output {
        self.invoke("--routine", args)
    }

    fn invoke(&self, mode: &str, args: &[&str]) -> Output {
        Command::new(env!("CARGO_BIN_EXE_meshforge"))
            .env_remove("DISPLAY")
            .env_remove("WAYLAND_DISPLAY")
            .current_dir(&self.0)
            .arg(mode)
            .args(args)
            .output()
            .unwrap()
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn headless_repair_reopens_and_protects_original_and_outputs() {
    let dir = Fixture::new();
    let original = fs::read(dir.0.join("in.obj")).unwrap();
    let input = forge_io::open(&dir.0.join("in.obj"), 1.).unwrap().mesh;
    assert!(!forge_repair::orient::orient(&input, None).edit.is_empty());
    for name in ["out.obj", "pair.gltf"] {
        let args = ["Fix faces.toml", "in.obj", name];
        let result = dir.run(&args);
        assert!(result.status.success(), "{result:?}");
        let path = dir.0.join(name);
        let out = forge_io::open(&path, 1.).unwrap().mesh;
        assert!(out.live_face_count() >= 12);
        assert!(forge_repair::orient::orient(&out, None).edit.is_empty());
        let saved = fs::read(&path).unwrap();
        assert_eq!(dir.run(&args).status.code(), Some(1));
        assert_eq!(fs::read(path).unwrap(), saved);
    }
    assert_eq!(
        dir.run(&["Fix faces.toml", "in.obj", "in.obj"])
            .status
            .code(),
        Some(1)
    );
    assert_eq!(fs::read(dir.0.join("in.obj")).unwrap(), original);
}

#[test]
fn failures_do_not_publish_or_clobber_buffers() {
    let dir = Fixture::new();
    fs::write(dir.0.join("out.bin"), b"keep").unwrap();
    fs::write(dir.0.join("bad.toml"), "bad").unwrap();
    fs::write(dir.0.join("scan.xyz"), "0 0 0\n1 1 1\n2 0 1\n").unwrap();
    for args in [
        &["Fix faces.toml", "in.obj", "out.gltf"][..],
        &["bad.toml", "in.obj", "out.obj"],
        &["Fix faces.toml", "scan.xyz", "out.obj"],
        &["Fix faces.toml", "missing.obj", "out.obj"],
        &["Fix faces.toml", "in.obj", "out.xyz"],
        &["Fix faces.toml"],
    ] {
        let result = dir.run(args);
        assert_eq!(result.status.code(), Some(1));
        assert!(!result.stderr.is_empty());
    }
    assert_eq!(fs::read(dir.0.join("out.bin")).unwrap(), b"keep");
    assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 5);
}

#[test]
fn batch_matches_single_file_runs_and_skips_non_mesh_entries() {
    let dir = Fixture::new();
    let src = dir.0.join("source");
    fs::create_dir_all(src.join("nested")).unwrap();
    fs::copy(dir.0.join("in.obj"), src.join("A part.OBJ")).unwrap();
    fs::write(src.join("nested/bad.obj"), "bad").unwrap();
    fs::write(src.join("notes.txt"), "ignore").unwrap();
    fs::write(src.join("scan.e57"), "ignore").unwrap();
    #[cfg(unix)]
    std::os::unix::fs::symlink(src.join("A part.OBJ"), src.join("link.obj")).unwrap();
    forge_io::write(
        &src.join("B.stl"),
        Format::Stl,
        &flipped_boxes(10.),
        1.,
        None,
        None,
    )
    .unwrap();
    let result = dir.invoke("--batch", &["Fix faces.toml", "source", "results/new"]);
    assert!(result.status.success(), "{result:?}");
    assert!(String::from_utf8_lossy(&result.stdout).contains("2 succeeded, 0 failed"));
    let progress = String::from_utf8_lossy(&result.stderr);
    assert!(progress.contains("[1/2] source/A part.OBJ"));
    assert!(progress.contains("[2/2] source/B.stl"));
    let out = dir.0.join("results/new");
    assert_eq!(fs::read_dir(&out).unwrap().count(), 4);
    for name in ["A part.OBJ", "B.stl"] {
        let single = format!("single-{name}");
        assert!(
            dir.run(&["Fix faces.toml", &format!("source/{name}"), &single])
                .status
                .success()
        );
        assert_eq!(
            fs::read(out.join(name)).unwrap(),
            fs::read(dir.0.join(single)).unwrap()
        );
    }
}

#[test]
fn batch_continues_after_errors_and_keeps_existing_files() {
    let dir = Fixture::new();
    let out = dir.0.join("out");
    fs::create_dir(&out).unwrap();
    fs::write(dir.0.join("a.obj"), "invalid").unwrap();
    fs::copy(dir.0.join("in.obj"), dir.0.join("z.obj")).unwrap();
    fs::write(out.join("in.obj"), "keep").unwrap();
    fs::write(out.join("b.bin"), "keep").unwrap();
    fs::write(dir.0.join("b.gltf"), "{}").unwrap();
    let original = fs::read(dir.0.join("in.obj")).unwrap();
    let result = dir.invoke("--batch", &["Fix faces.toml", ".", "out"]);
    assert_eq!(result.status.code(), Some(1));
    assert!(
        String::from_utf8_lossy(&result.stdout).contains("1 succeeded, 3 failed"),
        "{result:?}"
    );
    assert!(String::from_utf8_lossy(&result.stderr).contains("Refusing to overwrite out/b.bin"));
    assert!(forge_io::open(&out.join("z.obj"), 1.).is_ok());
    assert_eq!(fs::read(out.join("in.obj")).unwrap(), b"keep");
    assert_eq!(fs::read(out.join("b.bin")).unwrap(), b"keep");
    assert_eq!(fs::read(dir.0.join("z.obj")).unwrap(), original);
    assert_eq!(fs::read_dir(out).unwrap().count(), 7);
}

#[test]
fn batch_rejects_input_alias_empty_folder_and_invalid_routine() {
    let dir = Fixture::new();
    fs::create_dir(dir.0.join("empty")).unwrap();
    fs::write(dir.0.join("bad.toml"), "bad").unwrap();
    for args in [
        ["Fix faces.toml", ".", "empty/.."],
        ["Fix faces.toml", "empty", "out"],
        ["bad.toml", ".", "out"],
        ["Fix faces.toml", "in.obj", "out"],
    ] {
        assert_eq!(dir.invoke("--batch", &args).status.code(), Some(1));
    }
    assert!(!dir.0.join("out").exists());
}

#[test]
fn reports_track_fixes_remaining_faults_and_failed_retries() {
    let dir = Fixture::new();
    fs::write(
        dir.0.join("open.obj"),
        "v 0 0 0\nv 10 0 0\nv 0 10 0\nf 1 2 3\n",
    )
    .unwrap();
    let args = ["Fix faces.toml", ".", "reports"];
    let result = dir.invoke("--batch", &args);
    assert!(result.status.success(), "{result:?}");
    let out = dir.0.join("reports");
    let read = |name: &str| fs::read_to_string(out.join(name)).unwrap();
    let report = read("in.obj.report.txt");
    assert!(report.contains("Object 1 — Orient"), "{report}");
    let flipped = report
        .lines()
        .find(|l| l.starts_with("Flipped Normals"))
        .unwrap();
    let counts: Vec<_> = flipped.split_whitespace().skip(2).collect();
    assert_ne!(counts[0], "0");
    assert_eq!(counts[1], "0");
    let open = read("open.obj.report.txt");
    let row = open.lines().find(|l| l.starts_with("Open Edges")).unwrap();
    assert_ne!(row.split_whitespace().last(), Some("0"));
    assert!(!open.contains("Doubled Surface"));
    assert_eq!(dir.invoke("--batch", &args).status.code(), Some(1));
    assert_eq!(read("in.obj.report.txt"), report);
    let retry = read("in.obj.report-1.txt");
    assert!(retry.contains("Failed") && retry.contains("Refusing to overwrite"));
    assert!(!retry.contains("Saved and reopened"));
}

#[test]
fn bad_input_reports_failure_without_stopping_the_next_file() {
    let dir = Fixture::new();
    fs::write(dir.0.join("bad.obj"), "invalid").unwrap();
    let result = dir.invoke("--batch", &["Fix faces.toml", ".", "reports"]);
    assert_eq!(result.status.code(), Some(1));
    let out = dir.0.join("reports");
    let bad = fs::read_to_string(out.join("bad.obj.report.txt")).unwrap();
    assert!(
        bad.contains("Failed")
            && bad.contains("bad.obj")
            && bad.contains("Remaining faults unavailable")
    );
    assert!(!out.join("bad.obj").exists());
    assert!(out.join("in.obj").exists());
    assert!(out.join("in.obj.report.txt").exists());
}

#[test]
fn cli_batch_matches_direct_repairs_and_inspector_for_each_file() {
    use forge_mesh::history::History;
    use forge_repair::{
        inspect::{self, Kind},
        orient, planar,
    };
    let dir = Fixture::new();
    let src = dir.0.join("source");
    let out = dir.0.join("results");
    fs::create_dir(&src).unwrap();
    let routine = dir.0.join("Fix faces.toml");
    let mut recipe = fs::read_to_string(&routine).unwrap();
    recipe.push_str(
        r#"
[[steps]]
selected_only = false
[steps.repair]
tool = "planar"
flatten = false
distance_mm = 0.01
non_flat_degrees = 0.01
"#,
    );
    fs::write(&routine, &recipe).unwrap();
    let mut bent = flipped_boxes(20.);
    bent.set_position(0, [-30., -10., 1.]);
    let input = src.join("bent.obj");
    forge_io::write(&input, Format::Obj, &bent, 1., None, None).unwrap();
    let open = src.join("open.ply");
    let mut triangle = forge_mesh::raw::RawMesh::new("Open");
    for point in [[0., 0., 0.], [10., 0., 0.], [0., 10., 0.]] {
        triangle.add_vertex(point);
    }
    triangle.add_face(&[0, 1, 2]);
    forge_io::write(&open, Format::Ply, &triangle, 1., None, None).unwrap();
    let inputs = [input, open].map(|path| {
        let bytes = fs::read(&path).unwrap();
        (path, bytes)
    });
    let result = dir.invoke("--batch", &["Fix faces.toml", "source", "results"]);
    assert!(result.status.success(), "{result:?}");
    assert_eq!(fs::read_to_string(routine).unwrap(), recipe);
    for (path, bytes) in inputs {
        assert_eq!(fs::read(&path).unwrap(), bytes);
        let name = path.file_name().unwrap().to_str().unwrap();
        let format = Format::of(&path).unwrap();
        let mut mesh = forge_io::open(&path, 1.).unwrap().mesh;
        let before = inspect::inspect(&mesh, &Default::default());
        let mut history = History::default();
        let edit = orient::orient(&mesh, None).edit;
        assert_eq!(edit.is_empty(), name == "open.ply");
        history.apply(&mut mesh, edit);
        let edit = planar::make_planar(&mesh, planar::Mode::Split, 0.01, 0.01, None).edit;
        assert_eq!(edit.is_empty(), name == "open.ply");
        history.apply(&mut mesh, edit);
        let manual = dir.0.join(name);
        forge_io::write(&manual, format, &mesh, 1., None, None).unwrap();
        assert_eq!(
            fs::read(out.join(name)).unwrap(),
            fs::read(&manual).unwrap()
        );
        let reopened = forge_io::open(&manual, 1.).unwrap().mesh;
        let after = inspect::inspect(&reopened, &Default::default());
        if name == "open.ply" {
            assert!(after.count(Kind::OpenEdges).0 > 0);
        }
        let report = fs::read_to_string(out.join(format!("{name}.report.txt"))).unwrap();
        for kind in Kind::ALL {
            if matches!(
                kind,
                Kind::DoubledSurface | Kind::NotHollowed | Kind::ThickWalls
            ) {
                continue;
            }
            let row = report
                .lines()
                .find_map(|l| l.strip_prefix(kind.name()))
                .unwrap();
            let counts: Vec<usize> = row.split_whitespace().map(|s| s.parse().unwrap()).collect();
            assert_eq!(
                counts,
                [before.count(kind).0, after.count(kind).0],
                "{name} {}",
                kind.name()
            );
        }
    }
}
