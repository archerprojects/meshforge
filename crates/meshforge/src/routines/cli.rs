//! MeshForge — headless routine execution (M17) | v1.0.0 | Thursday 31 December 2026
use super::{Routine, report};
use anyhow::{Context, Result, ensure};
use forge_io::{Format, Opened};
use forge_mesh::{history::History, raw::RawMesh};
use std::{ffi::OsString, fs, path::Path, time::SystemTime};

const USAGE: &str = "Usage: meshforge --routine ROUTINE.toml INPUT OUTPUT
       meshforge --batch ROUTINE.toml INPUT_DIR OUTPUT_DIR
Batch processes regular mesh files directly in INPUT_DIR in filename order.
Each batch input gets a .report.txt file in the output directory.
Use a separate output directory. Existing files are never replaced.
Run saved Fuse steps on every mesh object. Unitless coordinates use millimetres.
OUTPUT must be a new mesh file. A .gltf also requires a new .bin beside it.
Exit 0 on success, 1 on error.";

/// Handle headless requests before resolving desktop paths or starting winit.
pub(crate) fn dispatch(mut args: impl Iterator<Item = OsString>) -> Option<Result<()>> {
    let flag = args.next()?;
    if flag == "--help" || flag == "-h" {
        println!("{USAGE}");
        return Some(Ok(()));
    }
    if flag != "--routine" && flag != "--batch" {
        return None;
    }
    let paths: Vec<_> = args.collect();
    if paths.len() == 1 && paths[0] == "--help" {
        println!("{USAGE}");
        return Some(Ok(()));
    }
    let [routine, input, output] = paths.as_slice() else {
        return Some(Err(anyhow::anyhow!(USAGE)));
    };
    Some(run(
        Path::new(routine),
        Path::new(input),
        Path::new(output),
        flag == "--batch",
    ))
}

fn repair(routine: &Routine, mesh: &mut RawMesh, mut log: Option<&mut report::Log>) -> Result<()> {
    let active = mesh.active_object();
    let mut populated = vec![false; mesh.object_count()];
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        populated[mesh.object_of(f) as usize] = true;
    }
    ensure!(populated.contains(&true), "Fuse requires a mesh with faces");
    for (object, used) in populated.into_iter().enumerate() {
        if used {
            mesh.set_active_object(object as u32);
            routine
                .replay(mesh, |m, _, edit, record| {
                    if let Some(log) = log.as_deref_mut() {
                        log.changes
                            .push(format!("Object {} — {}", object + 1, record.summary()));
                    }
                    History::default().apply(m, edit);
                })
                .with_context(|| format!("Object {}", object + 1))?;
        }
    }
    mesh.set_active_object(active);
    ensure!(mesh.live_face_count() > 0, "Routine removed all faces");
    Ok(())
}

fn require_new(path: &Path) -> Result<()> {
    match fs::symlink_metadata(path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
        Ok(_) => anyhow::bail!("Refusing to overwrite {}", path.display()),
    }
}

fn run(routine: &Path, input: &Path, output: &Path, batch: bool) -> Result<()> {
    let routine =
        Routine::load(routine).with_context(|| format!("Loading {}", routine.display()))?;
    if batch {
        let summary = super::batch::process(
            input,
            output,
            &routine,
            |index, total, path| eprintln!("[{index}/{total}] {}", path.display()),
            |path, error| eprintln!("Failed {} — {error:#}", path.display()),
        )?;
        println!(
            "Batch complete — {} succeeded, {} failed",
            summary.succeeded, summary.failed
        );
        ensure!(summary.failed == 0, "Batch finished with failures");
    } else {
        run_file(&routine, input, output, None)?;
        println!("{} → {}", routine.name, output.display());
    }
    Ok(())
}

pub(super) fn run_file(
    routine: &Routine,
    input: &Path,
    output: &Path,
    mut log: Option<&mut report::Log>,
) -> Result<()> {
    let format = Format::of(output)
        .filter(|f| !f.import_only())
        .context("Choose a writable mesh extension for OUTPUT")?;
    require_new(output)?;
    if format == Format::Gltf {
        require_new(&output.with_extension("bin"))?;
    }
    let mut opened =
        forge_io::open(input, 1.).with_context(|| format!("Opening {}", input.display()))?;
    if !opened.dropped.is_empty() {
        eprintln!("Import omitted {}", opened.dropped.join(", "));
    }
    if let Some(log) = log.as_deref_mut() {
        log.start(&opened);
    }
    repair(routine, &mut opened.mesh, log).with_context(|| format!("Running {}", routine.name))?;
    publish(output, format, &opened).with_context(|| format!("Saving {}", output.display()))?;
    Ok(())
}

// The GUI writer replaces destinations and uses .part files. Isolate those
// writes, then link completed files into new names only, even under contention.
fn publish(output: &Path, format: Format, opened: &Opened) -> Result<()> {
    let stamp = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)?
        .as_nanos();
    let stage = output.with_file_name(format!(".meshforge-{}-{stamp}", std::process::id()));
    let model = stage.join(output.file_name().context("Missing output filename")?);
    fs::create_dir(&stage)?;
    let result = (|| -> Result<()> {
        forge_io::write(
            &model,
            format,
            &opened.mesh,
            1.,
            opened.blend.as_ref(),
            opened.suite.as_ref(),
        )?;
        let bin = output.with_extension("bin");
        if format == Format::Gltf {
            fs::hard_link(model.with_extension("bin"), &bin)?;
        }
        if let Err(e) = fs::hard_link(&model, output) {
            if format == Format::Gltf {
                fs::remove_file(bin).context("Failed to roll back glTF buffer")?;
            }
            return Err(e.into());
        }
        Ok(())
    })();
    if let Err(e) = fs::remove_dir_all(&stage) {
        eprintln!("Failed to clean {}: {e}", stage.display());
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{fuse::Step, routines::Recorded, settings::Settings};
    use forge_mesh::scope;

    #[test]
    fn repairs_each_object_without_merging_or_changing_the_active_object() {
        let mut mesh = forge_mesh::test_meshes::flipped_boxes(10.);
        let other = mesh.insert_object(1, "Other".into());
        for face in 6..12 {
            mesh.set_object_of(face, other);
        }
        mesh.set_active_object(0);
        let routine = Routine {
            format_version: 1,
            name: "Orient".into(),
            steps: vec![Recorded::capture(
                Step::Orient,
                &Settings::default(),
                false,
                true,
                None,
            )],
        };
        repair(&routine, &mut mesh, None).unwrap();
        assert_eq!(mesh.active_object(), 0);
        assert_eq!(mesh.object_count(), 2);
        for object in [0, other] {
            let part = scope::extract(&mesh, object).unwrap();
            assert_eq!(part.mesh().live_face_count(), 6);
            assert!(
                forge_repair::orient::orient(part.mesh(), None)
                    .edit
                    .is_empty()
            );
        }
    }
}
