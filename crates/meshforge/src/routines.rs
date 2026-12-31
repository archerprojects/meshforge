//! MeshForge — Save and Run Routine (M17) | v1.0.0 | Thursday 31 December 2026
//! Only repair parameters are portable. Mesh indices, selection boxes and
//! undo payloads stay in the current document.
mod batch;
pub(crate) use batch::BatchDialog;
pub(crate) mod cli;
mod report;
mod run;
use crate::{fuse::Step, settings::Settings};
use forge_mesh::history::History;
pub(crate) use run::RunDialog;
use serde::{Deserialize, Serialize};
use std::{
    collections::HashMap,
    fs,
    io::Write,
    path::{Path, PathBuf},
};

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "tool", rename_all = "snake_case", deny_unknown_fields)]
enum Repair {
    Weld {
        distance_mm: f64,
    },
    Degenerate {
        distance_mm: f64,
    },
    RemoveSmall {
        small_percent: f64,
    },
    Split {
        small_percent: f64,
    },
    Zip {
        distance_mm: f64,
    },
    Fill {
        faired: bool,
        max_hole_mm: Option<f64>,
    },
    Orient,
    Improve {
        fold_mm: f64,
        needle_mm: f64,
        needle_ratio: f64,
    },
    Planar {
        flatten: bool,
        distance_mm: f64,
        non_flat_degrees: f64,
    },
    Resolve {
        weld_mm: f64,
        degenerate_mm: f64,
    },
}

/// Parameters at the time the operation began, including background jobs.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub(crate) struct Recorded {
    selected_only: bool,
    selection_limit_mm: Option<f64>,
    repair: Repair,
}

impl Recorded {
    pub(crate) fn capture(
        step: Step,
        s: &Settings,
        split_only: bool,
        selected_only: bool,
        selection_limit_mm: Option<f64>,
    ) -> Self {
        let repair = match step {
            Step::Weld => Repair::Weld {
                distance_mm: s.weld_distance,
            },
            Step::Degenerate => Repair::Degenerate {
                distance_mm: s.degenerate_distance,
            },
            Step::RemoveSmall => Repair::RemoveSmall {
                small_percent: s.inspect.small_percent,
            },
            Step::Split => Repair::Split {
                small_percent: s.inspect.small_percent,
            },
            Step::Zip => Repair::Zip {
                distance_mm: s.zip_distance,
            },
            Step::Fill => Repair::Fill {
                faired: s.fill_faired,
                max_hole_mm: None,
            },
            Step::Orient => Repair::Orient,
            Step::Improve => Repair::Improve {
                fold_mm: s.fold_distance,
                needle_mm: s.needle_distance,
                needle_ratio: s.inspect.needle_ratio,
            },
            Step::Planar => Repair::Planar {
                flatten: !split_only && s.planar_flatten,
                distance_mm: s.planar_distance,
                non_flat_degrees: s.inspect.non_flat_degrees,
            },
            Step::Resolve => Repair::Resolve {
                weld_mm: s.weld_distance,
                degenerate_mm: s.degenerate_distance,
            },
        };
        Self {
            selected_only,
            selection_limit_mm,
            repair,
        }
    }

    pub(crate) fn chain(step: Step, s: &Settings) -> Self {
        let mut record = Self::capture(step, s, true, false, None);
        match &mut record.repair {
            Repair::Fill { max_hole_mm, .. } => *max_hole_mm = Some(s.max_hole_size),
            Repair::Planar { distance_mm, .. } => *distance_mm = 0.,
            _ => {}
        }
        record
    }

    fn summary(&self) -> String {
        match self.repair {
            Repair::Weld { distance_mm } => format!("Weld · {distance_mm} mm"),
            Repair::Degenerate { distance_mm } => format!("Degenerate · {distance_mm} mm"),
            Repair::RemoveSmall { small_percent } => {
                format!("Remove Small Components · {small_percent}%")
            }
            Repair::Split { small_percent } => format!("Split · {small_percent}%"),
            Repair::Zip { distance_mm } => format!("Zip · {distance_mm} mm"),
            Repair::Fill {
                faired,
                max_hole_mm,
            } => format!(
                "Fill · {}{}",
                if faired { "Faired" } else { "Flat" },
                max_hole_mm.map_or_else(String::new, |v| format!(" · up to {v} mm"))
            ),
            Repair::Orient => "Orient".into(),
            Repair::Improve {
                fold_mm,
                needle_mm,
                needle_ratio,
            } => format!(
                "Improve Triangles · Fold {fold_mm} mm · Needle {needle_mm} mm · Ratio {needle_ratio}"
            ),
            Repair::Planar {
                flatten,
                distance_mm,
                non_flat_degrees,
            } => {
                if flatten {
                    format!("Make Planar Faces · {distance_mm} mm · {non_flat_degrees}°")
                } else {
                    format!("Split Non-Planar Faces · {non_flat_degrees}°")
                }
            }
            Repair::Resolve {
                weld_mm,
                degenerate_mm,
            } => format!(
                "Resolve Self-Intersections · Weld {weld_mm} mm · Degenerate {degenerate_mm} mm"
            ),
        }
    }
}

#[derive(Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub(crate) struct Routine {
    format_version: u32,
    pub(crate) name: String,
    steps: Vec<Recorded>,
}

/// One recording per open document. The history determines ordering and
/// which records still belong to the current branch.
#[derive(Default)]
pub(crate) struct Recorder {
    pub(crate) run: RunDialog,
    records: HashMap<u64, Recorded>,
    name: String,
    error: Option<String>,
    open: bool,
}

impl Recorder {
    pub(crate) fn record(&mut self, h: &History, record: Recorded) {
        self.records.insert(h.changes(), record);
    }

    pub(crate) fn steps(&self, h: &History) -> Vec<Recorded> {
        h.applied_ids()
            .filter_map(|id| self.records.get(&id).cloned())
            .collect()
    }

    pub(crate) fn menu(&mut self, ui: &mut egui::Ui, data: &Path) {
        if ui.button("Run Routine…").clicked() {
            self.open = false;
            self.run = RunDialog::open(data);
            ui.close();
        }
        if ui.button("Save Routine…").clicked() {
            self.run = RunDialog::default();
            self.open = true;
            self.error = None;
            ui.close();
        }
    }

    pub(crate) fn window(
        &mut self,
        ctx: &egui::Context,
        h: &History,
        data: &Path,
        busy: bool,
    ) -> Option<String> {
        if !self.open {
            return None;
        }
        let steps = self.steps(h);
        let mut cancel = false;
        let mut save = false;
        egui::Window::new("Save Routine")
            .open(&mut self.open)
            .default_width(400.)
            .show(ctx, |ui| {
                ui.label("Routine name");
                if ui.text_edit_singleline(&mut self.name).changed() {
                    self.error = None;
                }
                ui.label(format!("Applied Fuse repairs · {}", steps.len()));
                if steps.is_empty() {
                    ui.weak("Apply a Fuse repair to record a step. Other edits are excluded.");
                }
                egui::ScrollArea::vertical()
                    .max_height(240.)
                    .show(ui, |ui| {
                        for (i, step) in steps.iter().enumerate() {
                            let scope = if step.selected_only {
                                " · Selection"
                            } else {
                                ""
                            };
                            ui.label(format!("{}. {}{}", i + 1, step.summary(), scope));
                        }
                    });
                if steps.iter().any(|s| s.selected_only) {
                    ui.colored_label(
                        ui.visuals().warn_fg_color,
                        "Selected regions are specific to this mesh. Running the routine uses Fix All.",
                    );
                }
                if busy {
                    ui.weak("Waiting for the running repair to finish…");
                }
                if let Some(reason) = &self.error {
                    ui.colored_label(ui.visuals().error_fg_color, reason);
                }
                ui.horizontal(|ui| {
                    save = ui
                        .add_enabled(
                            !busy && !steps.is_empty() && !self.name.trim().is_empty(),
                            egui::Button::new("Save"),
                        )
                        .clicked();
                    cancel = ui.button("Cancel").clicked();
                });
            });
        if cancel {
            self.open = false;
        }
        if save {
            match save_named(data, &self.name, steps) {
                Ok(path) => {
                    self.open = false;
                    self.name.clear();
                    return Some(format!("Routine saved · {}", path.display()));
                }
                Err(e) => self.error = Some(e.to_string()),
            }
        }
        None
    }
}

pub(crate) fn save_named(data: &Path, name: &str, steps: Vec<Recorded>) -> anyhow::Result<PathBuf> {
    let name = name.trim();
    anyhow::ensure!(!steps.is_empty(), "No completed Fuse repairs to save");
    anyhow::ensure!(
        !name.is_empty()
            && !name.starts_with('.')
            && name.len() <= 200
            && !name.contains(['/', '\\'])
            && !name.chars().any(char::is_control),
        "Choose a short file name without path separators or control characters"
    );
    let routine = Routine {
        format_version: 1,
        name: name.into(),
        steps,
    };
    let text = toml::to_string_pretty(&routine)?;
    let dir = data.join("routines");
    fs::create_dir_all(&dir)?;
    let path = dir.join(format!("{name}.toml"));
    // Publish the fully written file without replacing an existing name.
    let tmp = dir.join(format!(
        ".{}.{}.tmp",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)?
            .as_nanos()
    ));
    let mut file = fs::File::create_new(&tmp)?;
    let result = (|| -> std::io::Result<()> {
        file.write_all(text.as_bytes())?;
        file.sync_all()?;
        fs::hard_link(&tmp, &path)
    })();
    if let Err(e) = fs::remove_file(&tmp) {
        log::warn!("Routine temporary file cleanup: {e}");
    }
    if let Err(e) = result {
        if e.kind() == std::io::ErrorKind::AlreadyExists {
            anyhow::bail!("A routine with this name already exists. Choose another name.")
        }
        return Err(e.into());
    }
    Ok(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::Edit, test_meshes::quad_box};

    fn test_dir() -> PathBuf {
        std::env::temp_dir().join(format!(
            "meshforge-routines-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ))
    }

    #[test]
    fn every_fuse_operation_round_trips_in_order_without_overwrite() {
        let dir = test_dir();
        let s = Settings {
            weld_distance: 0.031,
            planar_flatten: true,
            ..Default::default()
        };
        let steps: Vec<_> = Step::ALL
            .map(|step| Recorded::capture(step, &s, false, true, Some(0.25)))
            .into();
        let path = save_named(&dir, "  Repair 甲  ", steps.clone()).unwrap();
        assert_eq!(path, dir.join("routines/Repair 甲.toml"));
        let text = fs::read_to_string(&path).unwrap();
        let saved: Routine = toml::from_str(&text).unwrap();
        assert_eq!(
            saved,
            Routine {
                format_version: 1,
                name: "Repair 甲".into(),
                steps
            }
        );
        assert_eq!(saved.steps[0].repair, Repair::Weld { distance_mm: 0.031 });
        assert!(save_named(&dir, "Repair 甲", vec![saved.steps[1].clone()]).is_err());
        assert_eq!(fs::read_to_string(&path).unwrap(), text);
        assert_eq!(fs::read_dir(dir.join("routines")).unwrap().count(), 1);
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn invalid_names_and_empty_runs_write_nothing() {
        let dir = test_dir();
        let step = Recorded::chain(Step::Orient, &Settings::default());
        for name in [
            "",
            "  ",
            ".",
            "..",
            "../outside",
            "a/b",
            "a\\b",
            "x\ny",
            "/tmp/file",
        ] {
            assert!(save_named(&dir, name, vec![step.clone()]).is_err());
        }
        assert!(save_named(&dir, "Empty", vec![]).is_err());
        assert!(!dir.exists());
    }

    #[test]
    fn save_preserves_mesh_and_history_and_excludes_abandoned_branches() {
        let dir = test_dir();
        let mut mesh = quad_box(2.);
        let mut h = History::default();
        let mut r = Recorder::default();
        let mut s = Settings::default();
        let mut apply =
            |h: &mut History, m: &mut forge_mesh::raw::RawMesh, f, step, s: &Settings| {
                h.apply(
                    m,
                    Edit {
                        removed: vec![f],
                        ..Default::default()
                    },
                );
                r.record(h, Recorded::capture(step, s, false, false, None));
            };
        apply(&mut h, &mut mesh, 0, Step::Weld, &s);
        let distance = s.weld_distance;
        s.weld_distance += 1.;
        h.apply(
            &mut mesh,
            Edit {
                toggled: vec![3],
                ..Default::default()
            },
        );
        apply(&mut h, &mut mesh, 1, Step::Zip, &s);
        assert!(h.undo(&mut mesh));
        let before = mesh.clone();
        let changes = h.changes();
        let path = save_named(&dir, "Pass one", r.steps(&h)).unwrap();
        let saved: Routine = toml::from_str(&fs::read_to_string(path).unwrap()).unwrap();
        assert_eq!(saved.steps.len(), 1);
        assert_eq!(
            saved.steps[0].repair,
            Repair::Weld {
                distance_mm: distance
            }
        );
        assert_eq!(mesh, before);
        assert_eq!(h.changes(), changes);
        assert!(h.redo(&mut mesh));
        assert_eq!(r.steps(&h).len(), 2);
        assert!(h.undo(&mut mesh));
        h.apply(
            &mut mesh,
            Edit {
                removed: vec![2],
                ..Default::default()
            },
        );
        r.record(&h, Recorded::chain(Step::Orient, &s));
        assert!(!h.can_redo());
        assert_eq!(r.steps(&h)[1].repair, Repair::Orient);
        h.clear();
        assert!(r.steps(&h).is_empty());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn chain_preserves_hole_limit_and_forces_split_mode() {
        let s = Settings {
            planar_flatten: true,
            max_hole_size: 3.75,
            ..Default::default()
        };
        assert_eq!(
            Recorded::chain(Step::Fill, &s).repair,
            Repair::Fill {
                faired: s.fill_faired,
                max_hole_mm: Some(3.75)
            }
        );
        assert!(matches!(
            Recorded::chain(Step::Planar, &s).repair,
            Repair::Planar {
                flatten: false,
                distance_mm: 0.,
                ..
            }
        ));
        assert!(matches!(
            Recorded::capture(Step::Planar, &s, true, true, Some(2.)).repair,
            Repair::Planar { flatten: false, .. }
        ));
    }
}
