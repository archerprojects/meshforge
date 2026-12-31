//! MeshForge — Run Routine (M17) | v1.0.0 | Thursday 31 December 2026
use super::{Recorded, Repair, Routine, Step};
use anyhow::{Context, ensure};
use forge_mesh::{
    history::{Edit, History},
    raw::RawMesh,
    scope,
};
use forge_repair::{improve, inspect, planar};
use std::{
    fs,
    path::{Path, PathBuf},
};

impl Recorded {
    fn valid(&self) -> bool {
        let distance = |v: f64| (0.0..=100.).contains(&v);
        let degenerate = |v: f64| (0.0..=1.).contains(&v);
        let hole = |v: f64| (0.0..=100_000.).contains(&v);
        self.selection_limit_mm
            .is_none_or(|v| v.is_finite() && v >= 0.)
            && match self.repair {
                Repair::Weld { distance_mm } | Repair::Zip { distance_mm } => distance(distance_mm),
                Repair::Degenerate { distance_mm } => degenerate(distance_mm),
                Repair::RemoveSmall { small_percent } | Repair::Split { small_percent } => {
                    distance(small_percent)
                }
                Repair::Fill { max_hole_mm, .. } => max_hole_mm.is_none_or(hole),
                Repair::Orient => true,
                Repair::Improve {
                    fold_mm,
                    needle_mm,
                    needle_ratio,
                } => {
                    distance(fold_mm)
                        && distance(needle_mm)
                        && (1.0..=10_000.).contains(&needle_ratio)
                }
                Repair::Planar {
                    distance_mm,
                    non_flat_degrees,
                    ..
                } => distance(distance_mm) && (0.0..=90.).contains(&non_flat_degrees),
                Repair::Resolve {
                    weld_mm,
                    degenerate_mm,
                } => distance(weld_mm) && degenerate(degenerate_mm),
            }
    }

    // Whole-object replay never uses the original mesh's fault boxes.
    fn apply_to(&self, m: &RawMesh) -> anyhow::Result<(Step, Edit)> {
        Ok(match self.repair {
            Repair::Weld { distance_mm } => {
                (Step::Weld, forge_repair::weld::weld(m, distance_mm, None))
            }
            Repair::Degenerate { distance_mm } => (
                Step::Degenerate,
                forge_repair::degenerate::degenerate(m, distance_mm, None).0,
            ),
            Repair::RemoveSmall { small_percent } => (
                Step::RemoveSmall,
                forge_repair::components::remove_small(m, small_percent, None),
            ),
            Repair::Split { small_percent } => (
                Step::Split,
                forge_repair::split::split(m, small_percent, None),
            ),
            Repair::Zip { distance_mm } => {
                (Step::Zip, forge_repair::zip::zip(m, distance_mm, None).edit)
            }
            Repair::Fill {
                faired,
                max_hole_mm,
            } => (
                Step::Fill,
                match max_hole_mm {
                    Some(limit) => crate::fixplan::fill_up_to(
                        m,
                        &inspect::Values {
                            min_thickness: 0.,
                            ..Default::default()
                        },
                        limit,
                        faired,
                    ),
                    None => forge_repair::fill::fill(m, None, faired).edit,
                },
            ),
            Repair::Orient => (Step::Orient, forge_repair::orient::orient(m, None).edit),
            Repair::Improve {
                fold_mm,
                needle_mm,
                needle_ratio,
            } => (
                Step::Improve,
                improve::improve(
                    m,
                    improve::Limits {
                        fold: fold_mm,
                        needle: needle_mm,
                        ratio: needle_ratio,
                    },
                    None,
                )
                .edit,
            ),
            Repair::Planar {
                flatten,
                distance_mm,
                non_flat_degrees,
            } => (
                Step::Planar,
                planar::make_planar(
                    m,
                    if flatten {
                        planar::Mode::Flatten
                    } else {
                        planar::Mode::Split
                    },
                    distance_mm,
                    non_flat_degrees,
                    None,
                )
                .edit,
            ),
            Repair::Resolve {
                weld_mm,
                degenerate_mm,
            } => (
                Step::Resolve,
                forge_repair::resolve::resolve(m, None, weld_mm, degenerate_mm)
                    .map_err(anyhow::Error::msg)?
                    .edit,
            ),
        })
    }
}

impl Routine {
    pub(crate) fn load(path: &Path) -> anyhow::Result<Self> {
        let routine: Self = toml::from_str(&fs::read_to_string(path)?)?;
        ensure!(
            routine.format_version == 1,
            "Unsupported routine format {}",
            routine.format_version
        );
        ensure!(
            !routine.name.trim().is_empty() && !routine.steps.is_empty(),
            "Routine name or steps missing"
        );
        for (i, s) in routine.steps.iter().enumerate() {
            ensure!(s.valid(), "Invalid settings at step {}", i + 1);
        }
        Ok(routine)
    }

    /// Calculate all edits on a private copy. A failed step discards the run.
    pub(crate) fn execute(self, mut work: RawMesh) -> anyhow::Result<Vec<(Step, Edit, Recorded)>> {
        let mut edits = Vec::new();
        self.replay(&mut work, |mesh, step, edit, record| {
            History::default().apply(mesh, edit.clone());
            edits.push((step, edit, record));
        })?;
        Ok(edits)
    }

    // Each caller owns a disposable mesh until every step has succeeded.
    // Headless runs need no second copy of the edits for GUI undo.
    pub(super) fn replay(
        &self,
        work: &mut RawMesh,
        mut apply: impl FnMut(&mut RawMesh, Step, Edit, Recorded),
    ) -> anyhow::Result<()> {
        let object = work.active_object();
        ensure!(
            work.object_visible(object) && !work.object_locked(object),
            "Choose a visible unlocked object"
        );
        for (i, mut record) in self.steps.iter().cloned().enumerate() {
            ensure!(record.valid(), "Invalid settings at step {}", i + 1);
            ensure!(
                (0..work.face_count()).any(|f| work.is_live(f) && work.object_of(f) == object),
                "Active object has no faces at step {}",
                i + 1
            );
            let scoped = if scope::scope_target(work).is_some() {
                Some(scope::extract(work, object).context("Active object unavailable")?)
            } else {
                None
            };
            let m = scoped.as_ref().map_or(&*work, scope::Scoped::mesh);
            let (step, mut edit) = record
                .apply_to(m)
                .with_context(|| format!("Step {} · {}", i + 1, record.summary()))?;
            if edit.is_empty() {
                continue;
            }
            if let Some(s) = scoped {
                edit = s.lift(work, &edit);
            }
            if edit.is_empty() {
                continue;
            }
            record.selected_only = false;
            record.selection_limit_mm = None;
            apply(work, step, edit, record);
        }
        Ok(())
    }
}

fn list(data: &Path) -> std::io::Result<Vec<PathBuf>> {
    let entries = match fs::read_dir(data.join("routines")) {
        Ok(entries) => entries,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(vec![]),
        Err(e) => return Err(e),
    };
    let mut paths = Vec::new();
    for entry in entries {
        let entry = entry?;
        if entry.file_type()?.is_file() && entry.path().extension().is_some_and(|ext| ext == "toml")
        {
            paths.push(entry.path());
        }
    }
    paths.sort();
    Ok(paths)
}

#[derive(Default)]
pub(crate) struct RunDialog {
    open: bool,
    files: Vec<PathBuf>,
    selected: Option<usize>,
    routine: Option<Routine>,
    error: Option<String>,
}

impl RunDialog {
    pub(crate) fn is_open(&self) -> bool {
        self.open
    }
    pub(super) fn open(data: &Path) -> Self {
        let mut dialog = Self {
            open: true,
            ..Default::default()
        };
        match list(data) {
            Ok(files) => {
                dialog.files = files;
                if !dialog.files.is_empty() {
                    dialog.select(0);
                }
            }
            Err(e) => dialog.error = Some(e.to_string()),
        }
        dialog
    }

    fn select(&mut self, i: usize) {
        self.selected = Some(i);
        self.error = None;
        self.routine = match Routine::load(&self.files[i]) {
            Ok(r) => Some(r),
            Err(e) => {
                self.error = Some(e.to_string());
                None
            }
        };
    }

    pub(super) fn selector(&mut self, ui: &mut egui::Ui) {
        if self.files.is_empty() && self.error.is_none() {
            ui.label("No routines saved. Apply Fuse repairs, then choose Save Routine.");
        }
        if let Some(current) = self.selected {
            let mut selected = current;
            let label = |path: &Path| {
                path.file_stem()
                    .unwrap_or_default()
                    .to_string_lossy()
                    .into_owned()
            };
            egui::ComboBox::from_label("Routine")
                .selected_text(label(&self.files[current]))
                .show_ui(ui, |ui| {
                    for (i, path) in self.files.iter().enumerate() {
                        ui.selectable_value(&mut selected, i, label(path));
                    }
                });
            if selected != current {
                self.select(selected);
            }
        }
        if let Some(e) = &self.error {
            ui.colored_label(ui.visuals().error_fg_color, e);
        }
    }

    pub(super) fn selected(&self) -> Option<&Routine> {
        self.routine.as_ref()
    }

    pub(crate) fn window(
        &mut self,
        ctx: &egui::Context,
        target: Result<&RawMesh, &str>,
    ) -> Option<Routine> {
        if !self.open {
            return None;
        }
        let mut open = true;
        let mut cancel = false;
        let mut run = false;
        egui::Window::new("Run Routine").open(&mut open).default_width(430.).show(ctx,|ui|{
            self.selector(ui);
            match target{
                Ok(m)=>{ui.label(format!("Active object · {}",m.object_label(m.active_object())));}
                Err(reason)=>{ui.weak(reason);}
            }
            let mut expanded=false;
            if let Some(r)=&self.routine{
                egui::ScrollArea::vertical().max_height(240.).show(ui,|ui|{
                    for (i,s) in r.steps.iter().enumerate(){
                        expanded|=s.selected_only;
                        ui.label(format!("{}. {}{}",i+1,s.summary(),if s.selected_only{" · Selection → Fix All"}else{""}));
                    }
                });
                if expanded{ui.colored_label(ui.visuals().warn_fg_color,"The original selections were not saved. These steps will affect all matching faults on the active object.");}
                ui.weak("Each repair that changes the mesh adds one undo step. The source file stays unchanged.");
            }
            ui.horizontal(|ui|{
                run=ui.add_enabled(target.is_ok()&&self.routine.is_some(),egui::Button::new(if expanded{"Run with Fix All"}else{"Run"})).clicked();
                cancel=ui.button("Cancel").clicked();
            });
        });
        self.open = open && !cancel && !run;
        if run { self.routine.take() } else { None }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{routines::save_named, settings::Settings};
    use forge_mesh::test_meshes::{flipped_boxes, quad_box};
    fn dir() -> PathBuf {
        std::env::temp_dir().join(format!(
            "meshforge-run-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ))
    }
    fn routine(steps: Vec<Recorded>) -> Routine {
        Routine {
            name: "Trial".into(),
            format_version: 1,
            steps,
        }
    }
    #[test]
    fn lists_saved_routines_and_rejects_bad_files_without_losing_other_choices() {
        let dir = dir();
        assert!(list(&dir).unwrap().is_empty());
        let steps = Step::ALL
            .map(|s| Recorded::capture(s, &Settings::default(), false, false, None))
            .to_vec();
        let good = save_named(&dir, "Valid", steps.clone()).unwrap();
        let bad = dir.join("routines/Bad.toml");
        fs::write(&bad, "bad = [").unwrap();
        fs::write(dir.join("routines/ignore.tmp"), "").unwrap();
        let mut d = RunDialog::open(&dir);
        assert_eq!(d.files, vec![bad.clone(), good.clone()]);
        assert!(d.error.is_some() && d.routine.is_none());
        d.select(1);
        assert!(d.error.is_none());
        let r = d.routine.unwrap();
        assert_eq!(r.steps, steps);
        for (s, expected) in r.steps.iter().zip(Step::ALL) {
            assert_eq!(s.apply_to(&quad_box(4.)).unwrap().0, expected);
        }
        let mut invalid = r;
        invalid.format_version = 2;
        fs::write(&bad, toml::to_string(&invalid).unwrap()).unwrap();
        assert!(Routine::load(&bad).is_err());
        invalid.format_version = 1;
        invalid.steps[0].repair = Repair::Weld {
            distance_mm: f64::NAN,
        };
        fs::write(&bad, toml::to_string(&invalid).unwrap()).unwrap();
        assert!(Routine::load(&bad).is_err());
        fs::remove_dir_all(dir).unwrap();
    }
    #[test]
    fn replay_scopes_to_active_object_and_changes_only_once() {
        let mut mesh = flipped_boxes(10.);
        let other = mesh.insert_object(1, "Other".into());
        for i in 6..12 {
            mesh.set_object_of(i, other);
        }
        mesh.set_active_object(0);
        let step = Recorded::capture(Step::Orient, &Settings::default(), false, true, None);
        let edits = routine(vec![step.clone(), step.clone()])
            .execute(mesh.clone())
            .unwrap();
        assert_eq!(edits.len(), 1);
        let (_, edit, record) = &edits[0];
        assert!(!record.selected_only);
        assert_eq!(
            *edit,
            scope::scoped_edit(&mesh, |m| forge_repair::orient::orient(m, None).edit)
        );
        assert!(edit.removed.iter().all(|&i| i < 6));
        mesh.set_object_locked(0, true);
        assert!(routine(vec![step.clone()]).execute(mesh.clone()).is_err());
        mesh.set_object_locked(0, false);
        mesh.set_object_visible(0, false);
        assert!(routine(vec![step]).execute(mesh).is_err());
    }
    #[test]
    fn replay_preserves_chain_fill_limit_and_rejects_partial_runs() {
        let mut m = quad_box(10.);
        m.set_removed(1, true);
        let mut settings = Settings {
            max_hole_size: 1.,
            ..Default::default()
        };
        let small = Recorded::chain(Step::Fill, &settings);
        assert!(routine(vec![small]).execute(m.clone()).unwrap().is_empty());
        settings.max_hole_size = 100.;
        let large = Recorded::chain(Step::Fill, &settings);
        let edits = routine(vec![large.clone()]).execute(m.clone()).unwrap();
        assert_eq!(edits.len(), 1);
        let mut invalid = large.clone();
        invalid.repair = Repair::Zip { distance_mm: -1. };
        assert!(routine(vec![large, invalid]).execute(m.clone()).is_err());
        assert_eq!(m.live_face_count(), 5);
    }
}
