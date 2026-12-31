//! MeshForge — Voxel and point-cloud operations | v1.0.0 | Thursday 31 December 2026
//!
//! SculptWerks 2c9798e surface-to-volume spacing and worker pattern,
//! adapted to MeshForge's active object and single-edit history.
//! Only the renderer sees the preview. Saving and autosave read the source.

use super::{Command, Shell, number, thousands_of};
use forge_analyse::thickness::thickness_at;
use forge_mesh::{
    history::{Edit, History},
    raw::RawMesh,
    scope,
};
use forge_rebuild::extract::refine::remesh;
use std::sync::mpsc::{self, Receiver, TryRecvError};

type ResultPreview = Result<Preview, String>;
struct Preview {
    display: RawMesh,
    edit: Edit,
    warning: Option<String>,
}

#[derive(Default)]
pub(super) struct Tool {
    pub(super) open: bool,
    pub(super) mode: Option<Command>,
    offset: f64,
    minimum: usize,
    size: f64,
    source: Option<(u64, u64)>,
    worker: Option<Receiver<ResultPreview>>,
    edit: Option<Edit>,
    warning: Option<String>,
}

fn initial_size(m: &RawMesh) -> f64 {
    let mut lo = forge_geom::DVec3::INFINITY;
    let mut hi = -lo;
    for (f, tri) in m.display_triangles() {
        if m.object_of(f) != m.active_object() {
            continue;
        }
        for i in tri {
            let p = forge_geom::DVec3::from_array(m.positions()[i as usize].map(f64::from));
            lo = lo.min(p);
            hi = hi.max(p);
        }
    }
    let size = lo.distance(hi) / 200.;
    if size.is_finite() && size > 0. {
        super::round4(size).clamp(0.001, 1000.)
    } else {
        1.
    }
}

fn preview(mut mesh: RawMesh, size: f64, offset: Option<f64>) -> ResultPreview {
    let id = mesh.active_object();
    if mesh.object_locked(id) || !mesh.object_visible(id) {
        return Err("Select A Visible, Unlocked Object".into());
    }
    let scoped = scope::scope_target(&mesh)
        .map(|o| scope::extract(&mesh, o).ok_or("Active Object Has No Faces"))
        .transpose()?;
    let work = scoped.as_ref().map_or(&mesh, |s| s.mesh());
    let (out, warning) = if let Some(offset) = offset {
        let out = forge_rebuild::alpha_wrap::wrap(work, size, offset)?;
        let stats = forge_analyse::statistics::statistics(&out);
        if stats.volume.is_none()
            || !forge_repair::inspect::self_intersecting_faces(&out).is_empty()
        {
            return Err("Invalid Wrap · Adjust Radius Or Offset".into());
        }
        let warning =
            (stats.shells > 1).then(|| format!("{} Separate Shells", thousands_of(stats.shells)));
        (out, warning)
    } else {
        let report = remesh(work, size, thickness_at)?;
        let warning = report
            .thin_faces
            .values()
            .copied()
            .reduce(f64::min)
            .map(|min| {
                let risk = if min < size * 0.5 {
                    " · Below Refined Spacing"
                } else {
                    ""
                };
                format!(
                    "{} Thin Faces · Min {:.4} mm · {} Cells Refined{risk}",
                    thousands_of(report.thin_faces.len()),
                    min,
                    thousands_of(report.refined_cells)
                )
            });
        let out = report.mesh.ok_or_else(|| {
            format!(
                "{}No Surface · Reduce Voxel Size",
                warning
                    .as_ref()
                    .map_or(String::new(), |w| format!("{w} · "))
            )
        })?;
        if forge_analyse::statistics::statistics(&out).volume.is_none() {
            return Err("Voxel Surface Is Open · Reduce Voxel Size".into());
        }
        let crossings = forge_repair::inspect::self_intersecting_faces(&out).len();
        if crossings != 0 {
            return Err(format!(
                "Voxel Surface Has {crossings} Intersecting Faces · Reduce Voxel Size"
            ));
        }
        (out, warning)
    };
    if mesh.vertex_count() + out.vertex_count() > u32::MAX as usize
        || mesh.face_count() + out.face_count() > u32::MAX as usize
        || mesh.corner_count() + out.corner_count() > u32::MAX as usize
    {
        return Err("Too Many Elements · Increase Voxel Size".into());
    }
    let base = work.vertex_count() as u32;
    let edit = Edit {
        removed: (0..work.face_count())
            .filter(|&f| work.is_live(f))
            .map(|f| f as u32)
            .collect(),
        added_points: out.positions().to_vec(),
        added_faces: out
            .display_triangles()
            .map(|(_, tri)| tri.map(|i| base + i).to_vec())
            .collect(),
        ..Edit::default()
    };
    drop(out);
    let edit = match scoped {
        Some(s) => s.lift(&mesh, &edit),
        None => edit,
    };
    // Render the very same operation that Apply will commit.
    History::default().apply(&mut mesh, edit.clone());
    Ok(Preview {
        display: mesh,
        edit,
        warning,
    })
}

fn point_preview(mesh: &RawMesh, size: f64, tool: Command, minimum: usize) -> ResultPreview {
    let outliers = tool == Command::RemoveOutliers;
    let mut warning = None;
    let display = if tool == Command::ScreenedPoisson {
        let surface = forge_rebuild::poisson::reconstruct(mesh, size)?;
        let stats = forge_analyse::statistics::statistics(&surface);
        if stats.volume.is_none() {
            return Err("Surface Is Open · Adjust Cell Size Or Check Normals".into());
        }
        if stats.shells > 1 {
            warning = Some(format!(
                "{} Separate Shells · Inspect Before Applying",
                thousands_of(stats.shells)
            ));
        }
        surface
    } else if tool == Command::EstimateNormals {
        let (display, components) = forge_rebuild::points::estimate_normals(mesh, size)?;
        if components > 1 {
            warning = Some(format!(
                "{} Separately Oriented Patches",
                thousands_of(components)
            ));
        }
        display
    } else if outliers {
        forge_rebuild::points::remove_outliers(mesh, size, minimum)?
    } else {
        forge_rebuild::points::simplify(mesh, size)?
    };
    if matches!(tool, Command::SimplifyPoints | Command::RemoveOutliers)
        && display.vertex_count() == mesh.vertex_count()
    {
        return Err(if outliers {
            "No Outliers Found"
        } else {
            "No Points Removed · Increase Cell Size"
        }
        .into());
    }
    let edit = Edit {
        cloud: Some(Box::new(display.clone())),
        ..Default::default()
    };
    Ok(Preview {
        display,
        edit,
        warning,
    })
}

impl Shell {
    pub(super) fn open_voxel(&mut self) {
        // Other tools keep provisional geometry on the undo stack.
        if self.has_pending_preview() {
            self.message = Some(("Apply Or Cancel The Current Preview First".into(), self.now));
            return;
        }
        self.voxel.open = true;
        if self.voxel.mode == Some(Command::AlphaWrap) {
            let h = self.canvas.mesh().map_or(1., initial_size);
            self.voxel.size = (4. * h).min(1000.);
            self.voxel.offset = (2. * h).min(1000.);
            return;
        }
        if self.voxel.mode.is_some() {
            self.voxel.minimum = 3;
            let estimating = self.voxel.mode == Some(Command::EstimateNormals);
            let poisson = self.voxel.mode == Some(Command::ScreenedPoisson);
            let samples = self.canvas.mesh().map_or(1, RawMesh::vertex_count).max(1) as f64;
            self.voxel.size = self
                .canvas
                .mesh()
                .and_then(RawMesh::bounds)
                .map(|(lo, hi)| {
                    let distance = forge_geom::DVec3::from_array(lo.map(f64::from))
                        .distance(forge_geom::DVec3::from_array(hi.map(f64::from)));
                    super::round4(if poisson {
                        distance / (samples.sqrt() * 0.6).clamp(10., 96.)
                    } else if estimating {
                        distance * 1.6 / samples.sqrt()
                    } else {
                        distance / 200.
                    })
                    .clamp(0.001, 1000.)
                })
                .unwrap_or(1.);
            return;
        }
        self.voxel.size = self
            .settings
            .voxel_size
            .filter(|s| s.is_finite() && *s > 0.)
            .unwrap_or_else(|| self.canvas.mesh().map_or(1., initial_size))
            .clamp(0.001, 1000.);
    }

    pub(super) fn cancel_voxel(&mut self) {
        self.canvas.voxel_preview(None);
        self.voxel.source = None;
        self.voxel.edit = None;
        self.voxel.warning = None;
        // Drain a cancelled worker before allowing another large allocation.
    }

    pub(super) fn reset_voxel(&mut self) {
        self.cancel_voxel();
        self.voxel.open = false;
        self.voxel.mode = None;
    }

    fn start_voxel(&mut self, ctx: &egui::Context) {
        if self.voxel.worker.is_some() {
            return;
        }
        self.cancel_voxel();
        let Some(mesh) = self.canvas.mesh().cloned() else {
            return;
        };
        let size = self.voxel.size;
        let tool = self.voxel.mode;
        let offset = self.voxel.offset;
        let minimum = self.voxel.minimum;
        let (tx, rx) = mpsc::channel();
        let wake = ctx.clone();
        self.voxel.worker = Some(rx);
        self.voxel.source = Some(self.model_state());
        std::thread::spawn(move || {
            let _ = tx.send(if tool == Some(Command::AlphaWrap) {
                preview(mesh, size, Some(offset))
            } else if let Some(tool) = tool {
                point_preview(&mesh, size, tool, minimum)
            } else {
                preview(mesh, size, None)
            });
            wake.request_repaint();
        });
    }

    pub(super) fn poll_voxel(&mut self, ctx: &egui::Context) {
        if self.voxel.source.is_some_and(|s| s != self.model_state()) {
            self.cancel_voxel();
        }
        let Some(rx) = &self.voxel.worker else { return };
        let result = match rx.try_recv() {
            Err(TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(250));
                return;
            }
            Err(TryRecvError::Disconnected) => Err("Voxel Worker Stopped".into()),
            Ok(result) => result,
        };
        self.voxel.worker = None;
        if self.voxel.source.is_none() {
            return;
        }
        match result {
            Ok(p) => {
                self.voxel.warning = p.warning;
                self.voxel.edit = Some(p.edit);
                self.canvas.voxel_preview(Some(p.display));
            }
            Err(e) => {
                self.voxel.source = None;
                self.voxel.warning = Some(e);
            }
        }
    }

    fn apply_voxel(&mut self, ctx: &egui::Context) {
        if self.voxel.source != Some(self.model_state()) {
            self.cancel_voxel();
            return;
        }
        let Some(edit) = self.voxel.edit.take() else {
            return;
        };
        self.cancel_voxel();
        let history = &mut self.history;
        if self.canvas.edit_mesh(|mesh| {
            history.apply(mesh, edit);
            true
        }) {
            self.mesh_edited();
            self.say(
                if self.voxel.mode == Some(Command::ScreenedPoisson) {
                    "Surface Reconstructed"
                } else if self.voxel.mode == Some(Command::AlphaWrap) {
                    "Alpha Wrap Applied"
                } else if self.voxel.mode == Some(Command::EstimateNormals) {
                    "Point Normals Estimated"
                } else if self.voxel.mode == Some(Command::RemoveOutliers) {
                    "Outliers Removed"
                } else if self.voxel.mode.is_some() {
                    "Points Simplified"
                } else {
                    "Voxel Applied"
                }
                .into(),
                ctx,
            );
        }
    }

    pub(super) fn voxel_inputs(&mut self, ui: &mut egui::Ui) {
        let wrap = self.voxel.mode == Some(Command::AlphaWrap);
        let points = !wrap && self.voxel.mode.is_some();
        let outliers = self.voxel.mode == Some(Command::RemoveOutliers);
        let estimating = self.voxel.mode == Some(Command::EstimateNormals);
        let poisson = self.voxel.mode == Some(Command::ScreenedPoisson);
        ui.label(if wrap {
            "Alpha Wrap"
        } else if poisson {
            "Screened Poisson"
        } else if estimating {
            "Estimate Normals"
        } else if outliers {
            "Remove Outliers"
        } else if points {
            "Simplify Points"
        } else {
            "Voxel"
        });
        if points {
            let Some(m) = self
                .canvas
                .mesh()
                .filter(|m| m.face_count() == 0 && m.vertex_count() > 0)
            else {
                ui.weak("Open A Point Cloud Without Faces");
                return;
            };
            ui.label(format!("{} Points", thousands_of(m.vertex_count())));
            if poisson && m.point_normals().is_empty() {
                ui.weak("Apply Estimate Normals First");
                return;
            }
            if estimating && !m.point_normals().is_empty() {
                ui.weak("Normals Present · Preview To Recalculate");
            }
        }
        if self.canvas.mesh().is_none() {
            ui.weak("Open A Mesh");
            return;
        }
        let busy = self.voxel.worker.is_some();
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            ui.label(if wrap {
                "Alpha Radius (mm)"
            } else if outliers || estimating {
                "Radius (mm)"
            } else if points {
                "Cell Size (mm)"
            } else {
                "Voxel Size (mm)"
            });
            if ui
                .add_enabled(
                    !busy,
                    number(&mut self.voxel.size).range(0.001..=1000.).speed(0.),
                )
                .on_hover_text(if wrap {
                    "Larger Balls Bridge Wider Gaps"
                } else if poisson {
                    "Smaller Cells Keep More Detail And Use More Memory"
                } else if estimating {
                    "Fit A Plane To Samples Within This Radius"
                } else if outliers {
                    "Count Other Samples Within This Radius"
                } else if points {
                    "Larger Cells Keep Fewer Samples"
                } else {
                    "Smaller Voxels Keep More Detail And Use More Memory"
                })
                .changed()
            {
                self.cancel_voxel();
                if !points && !wrap {
                    self.settings.voxel_size = Some(self.voxel.size);
                    self.settings.save(&self.paths.config);
                }
            }
        });
        if wrap {
            ui.horizontal(|ui| {
                ui.label("Offset (mm)");
                if ui
                    .add_enabled(
                        !busy,
                        number(&mut self.voxel.offset)
                            .range(0.001..=1000.)
                            .speed(0.),
                    )
                    .on_hover_text("Approximate Outward Distance · Smaller Values Use More Memory")
                    .changed()
                {
                    self.cancel_voxel();
                }
            });
        }
        if outliers {
            ui.horizontal(|ui| {
                ui.label("Min Neighbours");
                if ui
                    .add_enabled(
                        !busy,
                        egui::DragValue::new(&mut self.voxel.minimum).range(1..=1024),
                    )
                    .changed()
                {
                    self.cancel_voxel();
                }
            });
        }
        ui.weak(if wrap {
            "Active Object · Approximate Offset · Fills Enclosed Cavities"
        } else if poisson {
            "Uses Oriented Normals · Apply Replaces The Cloud With A Mesh"
        } else if estimating {
            "Cyan Lines Show Sampled Normals · Open Sheets Have No Fixed Outside"
        } else if outliers {
            "Whole Cloud · Remove Sparse Samples"
        } else if points {
            "Whole Cloud · First Sample Per Cell"
        } else {
            "Active Object · Refines Thin Walls Locally"
        });
        if let Some(w) = &self.voxel.warning {
            ui.colored_label(ui.visuals().warn_fg_color, w);
        }
        if let Some(edit) = &self.voxel.edit {
            if let Some(m) = &edit.cloud {
                if poisson {
                    ui.label(format!(
                        "Preview · {} Triangles",
                        thousands_of(m.face_count())
                    ));
                } else {
                    if estimating {
                        ui.label(format!("{} Normals", thousands_of(m.point_normals().len())));
                    } else if let Some(source) = self.canvas.mesh() {
                        ui.label(format!(
                            "{} To Remove",
                            thousands_of(source.vertex_count().saturating_sub(m.vertex_count()))
                        ));
                    }
                    ui.label(format!(
                        "Preview · {} Points",
                        thousands_of(m.vertex_count())
                    ));
                }
            } else {
                ui.label(format!(
                    "Preview · {} Triangles",
                    thousands_of(edit.added_faces.len())
                ));
            }
        } else if busy {
            ui.spinner();
            ui.weak(if self.voxel.source.is_some() {
                "Rebuilding…"
            } else {
                "Discarding Preview…"
            });
        }
        ui.horizontal(|ui| {
            if ui
                .add_enabled(!busy, egui::Button::new("Preview"))
                .clicked()
            {
                self.start_voxel(&ctx);
            }
            if ui
                .add_enabled(self.voxel.edit.is_some(), egui::Button::new("Apply"))
                .clicked()
            {
                self.apply_voxel(&ctx);
            }
            if ui
                .add_enabled(
                    self.voxel.source.is_some() || self.voxel.warning.is_some(),
                    egui::Button::new("Cancel"),
                )
                .clicked()
            {
                self.cancel_voxel();
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        commands::{Command, command},
        paths::AppPaths,
    };

    fn scene() -> RawMesh {
        let mut m = RawMesh::new("scene");
        for p in [[20., 0., 0.], [21., 0., 0.], [20., 1., 0.]] {
            m.add_vertex(p);
        }
        assert!(m.add_face(&[0, 1, 2]));
        m.insert_object(1, "active".into());
        m.set_active_object(1);
        for i in 0..8u32 {
            m.add_vertex([0, 1, 2].map(|k| if i & (1u32 << k) != 0 { 2.5 } else { -2.5 }));
        }
        for face in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            assert!(m.add_face(&face.map(|i| i + 3)));
        }
        m
    }

    /// MF_E57_SCAN points to cry-inc/e57 testdata/bunnyFloat.e57,
    /// SHA256 ed48ac81e9e79c00a14950f6d00c8f93b0a7df0b400a01e85d488d9ddea11660.
    /// The scanner source stays read-only. Run with --release --ignored.
    #[test]
    #[ignore = "external public E57 sample"]
    fn scanner_e57_recovery_poisson_and_reopen() -> anyhow::Result<()> {
        use crate::autosave::{Autosave, Meta};
        use forge_analyse::statistics::statistics;
        use forge_io::{Format, open, write};
        use std::{
            fs,
            time::{Duration, Instant},
        };
        let path = std::path::PathBuf::from(std::env::var("MF_E57_SCAN")?);
        let source = open(&path, 1.)?.mesh;
        assert_eq!(source.face_count(), 0);
        assert!(source.vertex_count() > 29000);
        println!(
            "E57 valid={} bounds_mm={:?}",
            source.vertex_count(),
            source.bounds()
        );
        let mut cloud =
            forge_rebuild::points::remove_outliers(&source, 3., 3).map_err(anyhow::Error::msg)?;
        let mut history = History::default();
        let normals =
            point_preview(&cloud, 5., Command::EstimateNormals, 0).map_err(anyhow::Error::msg)?;
        history.apply(&mut cloud, normals.edit);
        assert_eq!(cloud, normals.display);
        assert_eq!(cloud.point_normals().len(), cloud.vertex_count());
        println!(
            "filtered={} normal_warning={:?}",
            cloud.vertex_count(),
            normals.warning
        );
        let dir = std::env::temp_dir().join(format!(
            "meshforge-e57-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)?
                .as_nanos()
        ));
        fs::create_dir(&dir)?;
        struct Scratch(std::path::PathBuf);
        impl Drop for Scratch {
            fn drop(&mut self) {
                let _ = fs::remove_dir_all(&self.0);
            }
        }
        let _scratch = Scratch(dir.clone());
        let mut session = Autosave::start(&dir);
        let meta = Meta {
            source: Some(path),
            format: Some("e57".into()),
            mm_per_unit: 1000.,
            ..Default::default()
        };
        assert!(session.write(cloud.clone(), meta.clone(), None));
        let start = Instant::now();
        loop {
            if let Some(result) = session.poll() {
                result.map_err(anyhow::Error::msg)?;
                break;
            }
            anyhow::ensure!(
                start.elapsed() < Duration::from_secs(30),
                "autosave timed out"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
        drop(session);
        let recovery = Autosave::start(&dir);
        let copies = recovery.crashed();
        assert_eq!(copies.len(), 1);
        assert_eq!(copies[0].meta, meta);
        assert_eq!(copies[0].meta.source_format(), Some(Format::E57));
        let mut recovered = open(&copies[0].model, 1.)?.mesh;
        assert_eq!(recovered.positions(), cloud.positions());
        // PLY normalizes directions in f64 before storing them as f32.
        assert_eq!(recovered.point_normals().len(), cloud.point_normals().len());
        let max_delta = recovered
            .point_normals()
            .iter()
            .flatten()
            .zip(cloud.point_normals().iter().flatten())
            .map(|(a, b)| (a - b).abs())
            .fold(0f32, f32::max);
        println!("recovered maximum normal component change={max_delta}");
        assert!(max_delta <= f32::EPSILON);
        let before = recovered.clone();
        let mut h = History::default();
        let preview = point_preview(&recovered, 2.5, Command::ScreenedPoisson, 0)
            .map_err(anyhow::Error::msg)?;
        assert_eq!(recovered, before);
        h.apply(&mut recovered, preview.edit);
        assert_eq!(recovered, preview.display);
        let stats = statistics(&recovered);
        println!(
            "Poisson triangles={} shells={} size_mm={:?} volume={:?}",
            recovered.triangle_count(),
            stats.shells,
            stats.size,
            stats.volume
        );
        assert_eq!(stats.shells, 1);
        assert!(stats.volume.is_some_and(|v| v > 0.));
        assert!(forge_repair::inspect::self_intersecting_faces(&recovered).is_empty());
        assert!(h.undo(&mut recovered));
        assert_eq!(recovered, before);
        assert!(h.redo(&mut recovered));
        assert_eq!(recovered, preview.display);
        let output = dir.join("reconstructed.ply");
        write(&output, Format::Ply, &recovered, 1., None, None)?;
        let reopened = open(&output, 1.)?.mesh;
        // Export numbers vertices in first-use order. Compare each oriented
        // triangle in physical coordinates independently of that numbering.
        assert_eq!(reopened.vertex_count(), recovered.vertex_count());
        assert_eq!(reopened.triangle_count(), recovered.triangle_count());
        for ((_, a), (_, b)) in recovered
            .display_triangles()
            .zip(reopened.display_triangles())
        {
            assert_eq!(
                a.map(|v| recovered.positions()[v as usize]),
                b.map(|v| reopened.positions()[v as usize])
            );
        }
        assert_eq!(statistics(&reopened).volume, stats.volume);
        recovery.forget(&copies[0]);
        assert!(recovery.crashed().is_empty());
        Ok(())
    }

    #[test]
    fn poisson_preview_closes_translated_sphere_and_undo_restores_oriented_cloud() {
        assert_eq!(command("Screened Poisson"), Some(Command::ScreenedPoisson));
        let mut m = RawMesh::new("sphere");
        let mut normals = Vec::new();
        for i in 0..512 {
            let z = 1. - (2. * i as f64 + 1.) / 512.;
            let r = (1. - z * z).sqrt();
            let (s, c) = (i as f64 * 2.399963229728653).sin_cos();
            let n = forge_geom::DVec3::new(r * c, r * s, z);
            normals.push(n.as_vec3().to_array());
            m.add_vertex(
                (n * 5. + forge_geom::DVec3::new(13., -21., 3.))
                    .as_vec3()
                    .to_array(),
            );
        }
        assert!(m.set_point_normals(normals));
        let original = m.clone();
        let preview = point_preview(&m, 1., Command::ScreenedPoisson, 0).unwrap();
        assert_eq!(original, m);
        let stats = forge_analyse::statistics::statistics(&preview.display);
        assert_eq!(stats.shells, 1);
        assert!(stats.size.iter().all(|d| (d - 10.).abs() < 1.), "{stats:?}");
        assert!((stats.volume.unwrap() - 523.6).abs() < 80., "{stats:?}");
        assert!(forge_repair::inspect::self_intersecting_faces(&preview.display).is_empty());
        let mut history = History::default();
        history.apply(&mut m, preview.edit);
        assert_eq!(m, preview.display);
        assert!(history.undo(&mut m));
        assert_eq!(m, original);
        assert!(history.redo(&mut m));
        assert_eq!(m, preview.display);
    }

    #[test]
    fn estimate_normals_preview_preserves_samples_and_undo_redo() {
        assert_eq!(command("Estimate Normals"), Some(Command::EstimateNormals));
        let mut m = RawMesh::new("plane");
        for p in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [1., 1., 0.]] {
            m.add_vertex(p);
        }
        let old = m.clone();
        let preview = point_preview(&m, 2., Command::EstimateNormals, 3).unwrap();
        assert_eq!(old, m);
        assert_eq!(preview.display.point_normals(), &[[0., 0., 1.]; 4]);
        let mut history = History::default();
        history.apply(&mut m, preview.edit);
        assert_eq!(m, preview.display);
        assert!(history.undo(&mut m));
        assert_eq!(m, old);
        assert!(history.redo(&mut m));
        assert_eq!(m, preview.display);
    }
    #[test]
    fn locked_and_empty_active_objects_cannot_replace_other_objects() {
        let mut m = scene();
        assert_eq!(initial_size(&m), 0.0433);
        m.set_object_locked(1, true);
        assert!(preview(m.clone(), 1., None).is_err());
        m.insert_object(2, "empty".into());
        m.set_active_object(2);
        assert!(preview(m, 1., None).is_err());
    }

    #[test]
    fn preview_cancel_apply_undo_and_stale_results() {
        assert_eq!(command("Voxel"), Some(Command::Voxel));
        exercise_preview(Command::Voxel);
    }

    #[test]
    fn alpha_wrap_preview_cancel_apply_undo_and_stale_results() {
        assert_eq!(command("Alpha Wrap"), Some(Command::AlphaWrap));
        exercise_preview(Command::AlphaWrap);
    }

    fn exercise_preview(cmd: Command) {
        let root = std::env::temp_dir().join(format!(
            "meshforge-voxel-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&root).unwrap();
        let mut shell = Shell::new(
            AppPaths {
                config: root.clone(),
                data: root.clone(),
                state: root.clone(),
            },
            None,
        );
        let ctx = egui::Context::default();
        shell.show_mesh(scene());
        shell.run(cmd);
        shell.voxel.offset = 0.8;
        shell.voxel.size = 1.;
        let original = shell.canvas.mesh().unwrap().triangles();
        let wait = |shell: &mut Shell| {
            let started = std::time::Instant::now();
            while shell.voxel.worker.is_some() {
                assert!(started.elapsed().as_secs() < 30);
                shell.poll_voxel(&ctx);
                std::thread::sleep(std::time::Duration::from_millis(3));
            }
        };
        shell.start_voxel(&ctx);
        wait(&mut shell);
        assert!(shell.voxel.edit.is_some());
        assert_eq!(shell.canvas.mesh().unwrap().triangles(), original);
        assert!(!shell.history.can_undo());
        shell.cancel_voxel();
        assert!(!shell.history.can_redo());
        shell.start_voxel(&ctx);
        wait(&mut shell);
        shell.apply_voxel(&ctx);
        let m = shell.canvas.mesh().unwrap();
        assert!(m.is_live(0));
        assert_eq!(m.face(0), [0, 1, 2]);
        assert!((7..m.face_count()).all(|i| m.object_of(i) == 1));
        let applied = m.triangles();
        assert_ne!(applied, original);
        shell.run(Command::Undo);
        assert_eq!(shell.canvas.mesh().unwrap().triangles(), original);
        assert!(!shell.history.can_undo());
        shell.run(Command::Redo);
        assert_eq!(shell.canvas.mesh().unwrap().triangles(), applied);
        shell.show_mesh(scene());
        shell.run(cmd);
        shell.voxel.offset = 0.8;
        shell.voxel.size = 1.;
        shell.start_voxel(&ctx);
        shell.canvas.edit_mesh(|_| true);
        wait(&mut shell);
        assert!(shell.voxel.edit.is_none());
        assert!(!shell.history.can_undo());
        drop(shell);
        std::fs::remove_dir_all(root).unwrap();
    }
}
