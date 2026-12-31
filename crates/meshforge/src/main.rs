//! # meshforge
//!
//! MeshForge — application entry point | v1.0.0 | Thursday 31 December 2026
//!
//! The MeshForge application: the window, the canvas, the Operations Bar and
//! its panels, Operation Inputs, settings, keymaps, autosave, the file
//! dialogs, Routines and the command line. It ties the `forge-` crates
//! together and holds no geometry code of its own.
//!
//! Initialises logging and the XDG directories, then hands control to the
//! winit event loop driven by [`app::App`].
//!
//! A mesh file named on the command line (`meshforge part.stl`, as a
//! double-click gives it) opens at start, in millimetres where the file
//! names no unit; if it cannot be read, start-up stops with the reason.
//!
//! For development, `--test-mesh <triangles>` opens a generated wavy surface
//! of at least that many triangles, `--test-mesh box` a box of quads, and
//! `--test-mesh crack` a box cracked round its middle, 0.005 mm apart with
//! T-vertices, for Zip, `--test-mesh flipped` two boxes, one with two faces
//! wound wrong and one inside out, for Orient, and `--test-mesh hole` a
//! sphere 20 mm across with its top cut away, for Faired fill, and
//! `--test-mesh bent` a box of quads with one corner pushed 1 mm out, for
//! Make Planar Faces, `--test-mesh flange` a block with a thin flange, for
//! Hollow, `--test-mesh sheet` an open curved sheet with a hole, for Thicken
//! Shell, and `--test-mesh overlap` two 10 mm boxes crossing,
//! for Resolve Self-Intersections; no file is read.
//!
//! Logging: `RUST_LOG` overrides the default filter, e.g.
//! `RUST_LOG=debug meshforge` or `RUST_LOG=debug flatpak run io.github.archerprojects.MeshForge`.

mod app;
mod autosave;
mod brush;
mod canvas;
mod commands;
mod erase;
mod faults;
mod features;
mod files;
mod fixplan;
mod fuse;
mod gpu;
mod guides;
mod hollow;
mod icons;
mod keys;
mod merge_flat;
mod mirror;
mod outline;
mod panel_layout;
mod paths;
mod pivot;
mod planecut;
mod portal;
mod recent;
mod remesh;
mod routines;
mod select;
mod settings;
mod shell;
mod surface_check;
mod theme;
mod thicken;
mod vgroups;

use anyhow::Context as _;
use winit::event_loop::{ControlFlow, EventLoop};

/// Reverse-DNS application ID. Used as the Flatpak ID, the Wayland `app_id`, the X11
/// `WM_CLASS`, and the desktop-file / icon name, so the compositor can match the
/// running window to its desktop entry.
pub const APP_ID: &str = "io.github.archerprojects.MeshForge";

/// Human-readable application name shown in the window title and About dialog.
pub const APP_NAME: &str = "MeshForge";

/// Default log filter: our crates at `info`, the noisy GPU stack at `warn`.
const DEFAULT_LOG_FILTER: &str = "info,wgpu_core=warn,wgpu_hal=warn,naga=warn";

fn main() -> anyhow::Result<()> {
    env_logger::Builder::from_env(env_logger::Env::default().default_filter_or(DEFAULT_LOG_FILTER))
        .init();

    log::info!("{APP_NAME} {} starting", env!("CARGO_PKG_VERSION"));

    if let Some(result) = routines::cli::dispatch(std::env::args_os().skip(1)) {
        return result;
    }

    let paths = paths::AppPaths::resolve().context("resolving XDG directories")?;
    paths.log();

    let test_mesh = start_mesh_arg(std::env::args().skip(1))?;

    let event_loop = EventLoop::new().context("creating the winit event loop")?;
    // Reactive rendering: sleep until input arrives or egui requests a repaint.
    event_loop.set_control_flow(ControlFlow::Wait);

    let mut app = app::App::new(paths, test_mesh);
    event_loop
        .run_app(&mut app)
        .context("running the winit event loop")?;

    app.exit_result()
}

/// The mesh to open at start: a file named on the command line, or one
/// asked for with `--test-mesh <triangles | box | crack | flipped | hole | bent |
/// overlap | flange | sheet>`.
fn start_mesh_arg(
    mut args: impl Iterator<Item = String>,
) -> anyhow::Result<Option<app::StartMesh>> {
    use forge_mesh::test_meshes::{
        bent_box, cracked_box, curved_sheet, flanged_block, flipped_boxes, holed_sphere,
        overlapping_boxes, quad_box, wavy_surface,
    };
    while let Some(arg) = args.next() {
        if !arg.starts_with("--") {
            let path = std::path::Path::new(&arg);
            let opened =
                forge_io::open(path, 1.0).with_context(|| format!("opening {}", path.display()))?;
            log::info!(
                "opened {} ({} faces)",
                path.display(),
                opened.mesh.face_count()
            );
            return Ok(Some((Some(path.to_path_buf()), opened.mesh, opened.suite)));
        }
        if arg != "--test-mesh" {
            continue;
        }
        let value = args.next().unwrap_or_default();
        let mesh = if value == "box" {
            quad_box(20.0)
        } else if value == "crack" {
            cracked_box(20.0, 0.005)
        } else if value == "flipped" {
            flipped_boxes(20.0)
        } else if value == "hole" {
            holed_sphere(20.0)
        } else if value == "bent" {
            bent_box(20.0, 1.0)
        } else if value == "overlap" {
            overlapping_boxes(10.0)
        } else if value == "flange" {
            flanged_block()
        } else if value == "sheet" {
            curved_sheet()
        } else {
            let triangles: usize = value.parse().with_context(|| {
                format!(
                    "--test-mesh takes a triangle count, box, crack, flipped, hole, bent, overlap, flange or sheet, not {value:?}"
                )
            })?;
            wavy_surface(triangles)
        };
        log::info!(
            "test mesh: {} ({} points, {} faces)",
            mesh.name,
            mesh.vertex_count(),
            mesh.face_count()
        );
        return Ok(Some((None, mesh, None)));
    }
    Ok(None)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(list: &[&str]) -> impl Iterator<Item = String> {
        list.iter()
            .map(|s| (*s).to_owned())
            .collect::<Vec<_>>()
            .into_iter()
    }

    #[test]
    fn test_mesh_option() {
        assert!(start_mesh_arg(args(&[])).unwrap().is_none());
        let (_, m, _) = start_mesh_arg(args(&["--test-mesh", "box"]))
            .unwrap()
            .unwrap();
        assert_eq!(m.face_count(), 6);
        let (_, m, _) = start_mesh_arg(args(&["--test-mesh", "overlap"]))
            .unwrap()
            .unwrap();
        assert_eq!(m.face_count(), 24);
        let (_, m, _) = start_mesh_arg(args(&["--test-mesh", "crack"]))
            .unwrap()
            .unwrap();
        assert_eq!(m.face_count(), 30);
        let (_, m, _) = start_mesh_arg(args(&["--test-mesh", "flipped"]))
            .unwrap()
            .unwrap();
        assert_eq!(m.face_count(), 12);
        let (_, m, _) = start_mesh_arg(args(&["--test-mesh", "hole"]))
            .unwrap()
            .unwrap();
        assert!(m.face_count() > 1000);
        let (_, m, _) = start_mesh_arg(args(&["--test-mesh", "bent"]))
            .unwrap()
            .unwrap();
        assert_eq!(m.face_count(), 6);
        let (_, m, _) = start_mesh_arg(args(&["--test-mesh", "100"]))
            .unwrap()
            .unwrap();
        assert!(m.face_count() >= 100);
        assert!(start_mesh_arg(args(&["--test-mesh", "lots"])).is_err());
        assert!(start_mesh_arg(args(&["/no/such/file.stl"])).is_err());
    }
}
