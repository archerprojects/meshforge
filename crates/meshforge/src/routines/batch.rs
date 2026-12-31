//! MeshForge — sequential routine batches (M17) | v1.0.0 | Thursday 31 December 2026
use super::{Routine, RunDialog, cli, report};
use crate::portal;
use anyhow::{Context, Result, ensure};
use forge_io::Format;
use std::sync::mpsc;
use std::{fs, path::Path};

#[derive(Default)]
pub(super) struct Summary {
    pub succeeded: usize,
    pub failed: usize,
}

/// Snapshot only names so each mesh can be dropped before opening the next.
/// Symlinks, subdirectories and import-only scan formats are excluded.
pub(super) fn process(
    input: &Path,
    output: &Path,
    routine: &Routine,
    mut progress: impl FnMut(usize, usize, &Path),
    mut failure: impl FnMut(&Path, &anyhow::Error),
) -> Result<Summary> {
    let mut names = Vec::new();
    for entry in fs::read_dir(input).with_context(|| format!("Reading {}", input.display()))? {
        let entry = entry?;
        if entry.file_type()?.is_file()
            && Format::of(&entry.path()).is_some_and(|f| !f.import_only())
        {
            names.push(entry.file_name());
        }
    }
    ensure!(
        !names.is_empty(),
        "No supported mesh files in {}",
        input.display()
    );
    names.sort_unstable();
    fs::create_dir_all(output).with_context(|| format!("Creating {}", output.display()))?;
    ensure!(
        input.canonicalize()? != output.canonicalize()?,
        "Choose a separate output directory"
    );
    let mut summary = Summary::default();
    for (i, name) in names.iter().enumerate() {
        let source = input.join(name);
        progress(i + 1, names.len(), &source);
        let dest = output.join(name);
        match report::record(&routine.name, &source, &dest, |log| {
            cli::run_file(routine, &source, &dest, Some(log))
        }) {
            Ok(()) => summary.succeeded += 1,
            Err(error) => {
                summary.failed += 1;
                failure(&source, &error);
            }
        }
    }
    Ok(summary)
}

// This belongs to the application, not the document recorder. Opening a
// different mesh never drops a running job or its results.
enum Update {
    Folder(usize, Option<String>),
    Progress(usize, usize, String),
    Failure(String),
    Finished(Result<Summary, String>),
}

#[derive(Default)]
pub(crate) struct BatchDialog {
    pub(crate) parent: String,
    open: bool,
    picker: RunDialog,
    pub(crate) folders: [String; 2],
    events: Option<mpsc::Receiver<Update>>,
    progress: Option<(usize, usize, String)>,
    pub(crate) status: String,
    errors: Vec<String>,
}

impl BatchDialog {
    pub(crate) fn open(&mut self, data: &Path) {
        if self.events.is_none() {
            self.picker = RunDialog::open(data);
        }
        self.open = true;
    }

    pub(crate) fn running(&self) -> bool {
        self.events.is_some() && self.progress.is_some()
    }

    fn browse(&mut self, index: usize, ctx: &egui::Context) {
        let parent = self.parent.clone();
        let request = portal::Request {
            title: ["Choose input folder", "Choose output folder"][index].into(),
            directory: true,
            ..Default::default()
        };
        let (tx, rx) = mpsc::channel();
        self.events = Some(rx);
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let event = match portal::open_file(&parent, &request) {
                Ok(None) => Update::Folder(index, None),
                Ok(Some(p)) => match p.path.into_os_string().into_string() {
                    Ok(path) => Update::Folder(index, Some(path)),
                    Err(_) => Update::Finished(Err("Choose a folder with a UTF-8 path".into())),
                },
                Err(e) => Update::Finished(Err(format!(
                    "Folder picker unavailable ({e:?}). Type the path instead."
                ))),
            };
            let _ = tx.send(event);
            ctx.request_repaint();
        });
    }

    pub(crate) fn start(&mut self, ctx: &egui::Context) {
        if self.events.is_some() || self.folders.iter().any(|s| s.trim().is_empty()) {
            return;
        }
        let Some(routine) = self.picker.selected() else {
            return;
        };
        let routine = Routine {
            format_version: routine.format_version,
            name: routine.name.clone(),
            steps: routine.steps.clone(),
        };
        let [input, output] = self.folders.clone();
        let (tx, rx) = mpsc::channel();
        self.events = Some(rx);
        self.errors.clear();
        self.status.clear();
        self.progress = Some((0, 0, "Reading folder…".into()));
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let send = |event| {
                let _ = tx.send(event);
                ctx.request_repaint();
            };
            let result = process(
                Path::new(&input),
                Path::new(&output),
                &routine,
                |i, total, path| send(Update::Progress(i, total, path.display().to_string())),
                |path, err| send(Update::Failure(format!("{} — {err:#}", path.display()))),
            );
            send(Update::Finished(result.map_err(|e| format!("{e:#}"))));
        });
    }

    pub(crate) fn poll(&mut self) {
        while let Some(rx) = &self.events {
            match rx.try_recv() {
                Ok(Update::Progress(i, total, path)) => self.progress = Some((i, total, path)),
                Ok(Update::Failure(message)) => self.errors.push(message),
                Ok(Update::Folder(index, path)) => {
                    if let Some(path) = path {
                        self.folders[index] = path;
                    }
                    self.events = None;
                }
                Ok(Update::Finished(result)) => {
                    self.status = match result {
                        Ok(s) => format!(
                            "{} succeeded, {} failed · {}",
                            s.succeeded, s.failed, self.folders[1]
                        ),
                        Err(e) => e,
                    };
                    self.progress = None;
                    self.events = None;
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.status = "Batch worker stopped unexpectedly".into();
                    self.progress = None;
                    self.events = None;
                }
            }
        }
    }

    pub(crate) fn window(&mut self, ctx: &egui::Context) {
        self.poll();
        if !self.open {
            return;
        }
        let mut open = true;
        let busy = self.events.is_some();
        let mut window = egui::Window::new("Run Batch")
            .default_width(490.)
            .resizable(true);
        if !busy {
            window = window.open(&mut open);
        }
        window.show(ctx,|ui|{
            ui.add_enabled_ui(!busy,|ui|{
                self.picker.selector(ui);
                ui.label("Fix All on each object. Only files directly in the input folder are processed.");
                for (index,label) in ["Input folder","Output folder"].iter().enumerate(){
                    ui.label(*label);
                    ui.horizontal(|ui|{
                        let width=(ui.available_width()-90.).max(100.);
                        ui.add(egui::TextEdit::singleline(&mut self.folders[index]).desired_width(width));
                        if ui.button("Browse…").clicked(){self.browse(index,ctx);}
                    });
                }
                ui.weak("Use separate folders. Existing files are kept. Each input gets a text report.");
                let ready=self.picker.selected().is_some() && self.folders.iter().all(|s|!s.trim().is_empty());
                if ui.add_enabled(ready,egui::Button::new("Run Batch")).clicked(){self.start(ctx);}
            });
            if let Some((i,total,path))=&self.progress{
                if *total>0{
                    let fraction=i.saturating_sub(1) as f32 / *total as f32;
                    let label=format!("Processing {i} of {total}");
                    ui.add(egui::ProgressBar::new(fraction).text(label));
                }
                ui.label(path);
            }
            if !self.status.is_empty(){ui.label(&self.status);}
            if !self.errors.is_empty(){
                egui::ScrollArea::vertical().max_height(160.).show(ui,|ui|{
                    for error in &self.errors{ui.colored_label(ui.visuals().error_fg_color,error);}
                });
            }
        });
        self.open = open;
        if busy {
            ctx.request_repaint_after(std::time::Duration::from_millis(250));
        }
    }
}
