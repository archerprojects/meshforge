//! MeshForge — the File menu | v1.0.0 | Thursday 31 December 2026
//!
//! **Blender's `.blend`** (0.0.37) opens as the other formats do, after the
//! unit question; when it holds several mesh objects MeshForge asks which
//! one to open (Overwatch, Monday 9 November 2026: "fixing a geometry, not
//! the whole scene"). The object's name and transform are kept with the
//! current file, so Save writes them back.
//!
//! MeshForge has no format of its own (production notes §2 item 16): it
//! opens a mesh from its own file, saves numbered copies beside it and
//! exports to other formats.
//!
//! * **New** clears the canvas: no mesh and no current file ("Untitled"),
//!   the view back to its start.
//! * **Open…** picks a file in the desktop's dialog (STL, OBJ, PLY, glTF,
//!   GLB, 3MF). A file that names no unit (STL, OBJ, PLY) asks for one first: Blender (m),
//!   Print (mm) or Custom, the last choice kept. A file holding what
//!   MeshForge does not keep (UVs, materials, colours, textures) says so.
//! * **Save As PLY** converts an imported XYZ or E57 document on successful save.
//!   Export leaves the source document and its unsaved state unchanged.
//! * **Save** writes the next numbered copy beside the file,
//!   `name-MF01.ext`, `-MF02` and on, in the file's format and unit; the
//!   original is never overwritten. A folder that cannot be written falls
//!   back to Save As….
//! * **Save As…** writes a chosen name in the same format and unit.
//! * **Export…** opens the save dialog with every format to choose from
//!   (STL, OBJ, PLY, GLB, glTF, 3MF), the current one first. The list entry
//!   left chosen decides the format, and the name's extension is put right
//!   to match (`ox.stl` with GLB chosen writes `ox.glb`); if the dialog does
//!   not say which entry was chosen, the extension typed decides, else the
//!   current format. STL, OBJ and PLY are written in the current file's
//!   unit, glTF in metres and 3MF in millimetres.
//!
//! **Unsaved changes.** New, Open…, Open Recent and Quit (and closing the
//! window) each put the work away, so with unsaved changes they ask first:
//! Save Changes To <file>? — Save (the next numbered copy, then on),
//! Don't Save, or Cancel. A mesh with no file of its own offers only
//! Don't Save and Cancel.
//!
//! The dialogs are the desktop portal's (`portal.rs`). Dialogs, reading and
//! writing run on worker threads that wake the window when done; their
//! results arrive through [`Files::poll`].
//!
//! Known limits: no edits exist yet, so nothing is unsaved and the question
//! is not seen yet; files are read whole.

use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, Sender, channel};

use egui::{Button, Ui};
use forge_io::{FileError, Format, Opened};
use forge_mesh::raw::RawMesh;

use crate::portal::{self, Failure, Filter, Picked};
use crate::settings::{FileUnits, Units};

/// The file the shown mesh came from or was last written to.
#[derive(Debug, Clone)]
pub struct Current {
    /// Its path.
    pub path: PathBuf,
    /// Its format.
    pub format: Format,
    /// Millimetres per unit in the file.
    pub mm_per_unit: f64,
    /// From a `.blend`: the object's name and transform, for Save.
    pub blend: Option<forge_io::blend::BlendObject>,
    /// The suite's shared extension the file carried (SD-MF-021): kept for
    /// the session, written back to glTF and GLB.
    pub suite: Option<forge_io::suite::Suite>,
}

/// What a finished worker hands back.
enum Done {
    /// A file was picked (or not) for `Purpose`, or the dialog failed.
    Picked(Purpose, Result<Option<Picked>, String>),
    /// A file was read.
    Read(PathBuf, f64, Result<Box<Opened>, String>),
    /// A `.blend` holds several mesh objects: which to open.
    Choose(PathBuf, f64, Vec<String>),
    /// A `.glb` another suite application wrote (SD-MF-010): ask where.
    Owned(PathBuf, f64, &'static str),
    /// The file was handed to the desktop's Open With chooser, or not.
    Handed(PathBuf, Result<(), String>),
    /// A file was written, and whether a failure was a refused folder.
    Written(PathBuf, Format, f64, Result<(), (String, bool)>),
}

/// What a picked file is for.
enum Purpose {
    Open,
    SaveAs,
    Export(Vec<Format>),
    /// Export Canvas Image (SD-MF-007).
    Image,
}

/// What waits behind the save-changes question.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Pending {
    /// File → New.
    New,
    /// File → Open….
    Open,
    /// File → Open Recent, this file.
    Recent(PathBuf),
    /// Quit, or the window closing.
    Quit,
}

/// What the shell must do after [`Files::poll`].
pub enum Event {
    /// Show this mesh.
    Show(Box<RawMesh>),
    /// Say this on the status line.
    Message(String),
    /// Put this file at the top of Open Recent.
    Recent(PathBuf),
    /// Clear the canvas: no mesh, the view back to its start.
    Clear,
    /// Export Canvas Image… was chosen: open its window.
    ImageWindow,
    /// Write the canvas image to this file, JPG if `true`, else PNG.
    ExportImage(PathBuf, bool),
    /// Quit.
    Quit,
}

/// The File menu's state.
pub struct Files {
    /// The current file, if a mesh came from one.
    pub current: Option<Current>,
    /// Whether the shown mesh is as last opened or saved: nothing unsaved.
    pub saved: bool,
    /// The object origin, mm, in the mesh's own space, set by the shell
    /// each frame: a `.blend` written takes it (SD-MF-012 part two).
    pub origin: [f64; 3],
    /// The current mesh revision `(canvas revision, history changes)`, set by
    /// the shell each frame (like `origin`); every write records it (F01).
    pub revision: (u64, u64),
    send: Sender<Done>,
    receive: Receiver<Done>,
    /// The mesh revision the running write is of (set from `revision` when
    /// the write starts), so a save completing after a newer edit is not
    /// mistaken for the current state (F01).
    writing: Option<(u64, u64)>,
    /// The running write is a scan→PLY conversion (Save As PLY).
    converting: bool,
    /// A worker is running.
    busy: bool,
    /// A file naming no unit, being read at 1 mm per unit so its unit can
    /// be asked with its size in view.
    unit_read: Option<PathBuf>,
    /// A file read at 1 mm per unit, waiting for its unit: the dialog shows
    /// the size each choice gives (Overwatch, Thursday 12 November 2026).
    ask_unit: Option<(PathBuf, Box<Opened>)>,
    /// A glTF or GLB write waiting on the newer-format question: path,
    /// format, unit (SD-MF-021).
    confirm_newer: Option<(PathBuf, Format, f64)>,
    /// The newer-format question was answered Save for this file.
    newer_ok: bool,
    /// A `.blend` waiting for its object to be chosen: path, unit, names.
    ask_object: Option<(PathBuf, f64, Vec<String>)>,
    /// Another suite application's `.glb`, waiting for where it opens:
    /// path, unit, that application's name (SD-MF-010).
    ask_owner: Option<(PathBuf, f64, &'static str)>,
    /// A `.glb` to open here without asking again.
    owner_cleared: Option<PathBuf>,
    /// The warning about what an opened file held that is not kept.
    warning: Option<String>,
    /// The portal's name for the main window, so dialogs stay over it.
    parent: String,
    /// The save-changes question, and what waits behind it.
    asking: Option<Pending>,
    /// What runs once the save the question asked for is written.
    after_save: Option<Pending>,
    /// Events raised outside [`Files::poll`], handed out by it.
    queued: Vec<Event>,
}

impl Files {
    /// No file yet.
    pub fn new() -> Self {
        let (send, receive) = channel();
        Self {
            current: None,
            saved: true,
            send,
            receive,
            busy: false,
            writing: None,
            converting: false,
            origin: [0.0; 3],
            revision: (0, 0),
            unit_read: None,
            ask_unit: None,
            confirm_newer: None,
            newer_ok: false,
            ask_object: None,
            ask_owner: None,
            owner_cleared: None,
            warning: None,
            parent: String::new(),
            asking: None,
            after_save: None,
            queued: Vec::new(),
        }
    }

    /// Sets the window the dialogs open over ([`portal::parent_of`]).
    pub fn set_dialog_parent(&mut self, parent: String) {
        self.parent = parent;
    }

    /// The File menu's items. `mesh` is the shown mesh, if any.
    pub fn menu(&mut self, ui: &mut Ui, mesh: Option<&RawMesh>, recent: &[PathBuf]) {
        let idle = !self.busy;
        if ui
            .add_enabled(idle && mesh.is_some(), Button::new("New"))
            .on_hover_text("Clears The Canvas")
            .clicked()
        {
            self.ask_then(ui.ctx(), mesh, Pending::New);
            ui.close();
        }
        if ui.add_enabled(idle, Button::new("Open…")).clicked() {
            self.ask_then(ui.ctx(), mesh, Pending::Open);
            ui.close();
        }
        ui.add_enabled_ui(idle && !recent.is_empty(), |ui| {
            ui.menu_button("Open Recent", |ui| {
                for path in recent {
                    let name = path.file_name().map_or_else(
                        || path.display().to_string(),
                        |n| n.to_string_lossy().into_owned(),
                    );
                    if ui
                        .button(name)
                        .on_hover_text(path.display().to_string())
                        .clicked()
                    {
                        self.ask_then(ui.ctx(), mesh, Pending::Recent(path.clone()));
                        ui.close();
                    }
                }
            });
        });
        ui.separator();
        let can_save = idle && self.can_save(mesh);
        let import_only = self.is_import_only();
        if ui
            .add_enabled(can_save, Button::new(self.save_label("Save")))
            .on_hover_text(self.save_tip())
            .clicked()
            && let Some(mesh) = mesh
        {
            self.save(ui.ctx(), mesh);
            ui.close();
        }
        if !import_only && ui.add_enabled(can_save, Button::new("Save As…")).clicked() {
            self.pick(ui.ctx(), Purpose::SaveAs);
            ui.close();
        }
        if ui
            .add_enabled(idle && mesh.is_some(), Button::new("Export…"))
            .clicked()
        {
            let listed = export_order(self.current.as_ref().map(|c| c.format), mesh);
            self.pick(ui.ctx(), Purpose::Export(listed));
            ui.close();
        }
        if ui
            .add_enabled(idle, Button::new("Export Canvas Image…"))
            .clicked()
        {
            self.queued.push(Event::ImageWindow);
            ui.close();
        }
        ui.separator();
        if ui.button("Quit").clicked() {
            self.quit(ui.ctx(), mesh);
        }
    }

    /// Export Canvas Image's save dialog (SD-MF-007): PNG or JPG.
    pub fn pick_image(&mut self, ctx: &egui::Context) {
        self.pick(ctx, Purpose::Image);
    }

    /// Quit, or the window closing: asks first if anything is unsaved.
    pub fn quit(&mut self, ctx: &egui::Context, mesh: Option<&RawMesh>) {
        self.ask_then(ctx, mesh, Pending::Quit);
    }

    /// Whether the shown mesh has changes not yet saved.
    fn unsaved(&self, mesh: Option<&RawMesh>) -> bool {
        mesh.is_some() && !self.saved
    }

    /// Runs `pending` at once, or asks the save-changes question first if
    /// anything is unsaved.
    fn ask_then(&mut self, ctx: &egui::Context, mesh: Option<&RawMesh>, pending: Pending) {
        if self.unsaved(mesh) {
            self.asking = Some(pending);
        } else {
            self.run(ctx, pending);
        }
    }

    /// Carries out what waited behind the question.
    fn run(&mut self, ctx: &egui::Context, pending: Pending) {
        match pending {
            Pending::New => {
                self.current = None;
                self.saved = true;
                self.queued.push(Event::Clear);
            }
            Pending::Open => self.pick(ctx, Purpose::Open),
            Pending::Recent(path) => self.chosen(ctx, path),
            Pending::Quit => self.queued.push(Event::Quit),
        }
        ctx.request_repaint();
    }

    fn is_import_only(&self) -> bool {
        self.current
            .as_ref()
            .is_some_and(|c| c.format.import_only())
    }

    pub fn save_label(&self, normal: &'static str) -> &'static str {
        if self.is_import_only() {
            "Save As PLY…"
        } else {
            normal
        }
    }

    pub fn save_tip(&self) -> &'static str {
        if self.is_import_only() {
            "Save A PLY Copy And Continue Editing It"
        } else {
            "Writes The Next Numbered Copy Beside The File"
        }
    }

    pub fn can_save(&self, mesh: Option<&RawMesh>) -> bool {
        !self.busy && mesh.is_some() && self.current.is_some()
    }

    /// XYZ and E57 are import only. Choose a PLY destination before changing documents.
    pub fn save(&mut self, ctx: &egui::Context, mesh: &RawMesh) {
        if self.busy {
            return;
        }
        let Some(current) = self.current.clone() else {
            return;
        };
        if current.format.import_only() {
            self.pick(ctx, Purpose::SaveAs);
            return;
        }
        let path = forge_io::next_save_path(&current.path);
        self.write(ctx, path, current.format, current.mm_per_unit, mesh);
    }

    /// Opens `path` at start (named on the command line), already read.
    pub fn opened_at_start(
        &mut self,
        path: &Path,
        mm_per_unit: f64,
        suite: Option<forge_io::suite::Suite>,
    ) {
        if let Some(format) = Format::of(path) {
            self.current = Some(Current {
                path: path.to_path_buf(),
                format,
                mm_per_unit,
                blend: None,
                suite,
            });
            self.saved = true;
        }
    }

    /// The desktop's file dialog, on a worker.
    fn pick(&mut self, ctx: &egui::Context, purpose: Purpose) {
        let send = self.send.clone();
        let ctx = ctx.clone();
        let current = self.current.clone();
        let parent = self.parent.clone();
        self.busy = true;
        std::thread::spawn(move || {
            let picked = match purpose {
                Purpose::Open => {
                    let exts: Vec<&str> = Format::readable().map(Format::extension).collect();
                    let request = portal::Request {
                        title: "Open".into(),
                        filters: vec![Filter::extensions(
                            "Meshes and Point Clouds (STL, OBJ, PLY, XYZ, E57, glTF, GLB, 3MF, Blend)",
                            &exts,
                        )],
                        folder: current
                            .as_ref()
                            .and_then(|c| c.path.parent().map(Into::into)),
                        ..portal::Request::default()
                    };
                    portal::open_file(&parent, &request)
                }
                Purpose::SaveAs => match current {
                    Some(c) => {
                        let (format, suggested) = if c.format.import_only() {
                            (
                                Format::Ply,
                                forge_io::next_save_path(&c.path.with_extension("ply")),
                            )
                        } else {
                            (c.format, forge_io::next_save_path(&c.path))
                        };
                        let request = portal::Request {
                            title: if c.format.import_only() {
                                "Save As PLY"
                            } else {
                                "Save As"
                            }
                            .into(),
                            filters: vec![filter_of(format)],
                            name: suggested
                                .file_name()
                                .map(|n| n.to_string_lossy().into_owned()),
                            folder: suggested.parent().map(Into::into),
                            ..portal::Request::default()
                        };
                        portal::save_file(&parent, &request)
                    }
                    None => Ok(None),
                },
                Purpose::Image => {
                    let request = portal::Request {
                        title: "Export Canvas Image".into(),
                        filters: vec![
                            Filter::extensions("PNG Image (.png)", &["png"]),
                            Filter::extensions("JPG Image (.jpg)", &["jpg", "jpeg"]),
                        ],
                        name: Some(
                            current
                                .as_ref()
                                .and_then(|c| c.path.file_stem())
                                .map_or_else(
                                    || "canvas.png".to_owned(),
                                    |s| format!("{}.png", s.to_string_lossy()),
                                ),
                        ),
                        folder: current
                            .as_ref()
                            .and_then(|c| c.path.parent().map(Into::into)),
                        ..portal::Request::default()
                    };
                    portal::save_file(&parent, &request)
                }
                Purpose::Export(ref listed) => {
                    let request = portal::Request {
                        title: "Export".into(),
                        filters: listed.iter().copied().map(filter_of).collect(),
                        name: current.as_ref().and_then(|c| {
                            c.path.file_stem().map(|s| {
                                format!("{}.{}", s.to_string_lossy(), listed[0].extension())
                            })
                        }),
                        folder: current
                            .as_ref()
                            .and_then(|c| c.path.parent().map(Into::into)),
                        ..portal::Request::default()
                    };
                    portal::save_file(&parent, &request)
                }
            };
            let picked = picked.map_err(|e| match e {
                Failure::NoPortal => "No File Dialog: Install xdg-desktop-portal".to_owned(),
                Failure::Other(why) => format!("File Dialog Failed: {why}"),
            });
            let _ = send.send(Done::Picked(purpose, picked));
            ctx.request_repaint();
        });
    }

    /// A file chosen to open: ask its unit if it names none, else read it.
    fn chosen(&mut self, ctx: &egui::Context, path: PathBuf) {
        match Format::of(&path) {
            Some(f) if f.has_unit() => self.read(ctx, path, 1.0),
            _ => {
                self.unit_read = Some(path.clone());
                self.read(ctx, path, 1.0);
            }
        }
    }

    /// Recovered work (SD-MF-006): it belongs to `source` (read as
    /// `format` at `mm_per_unit`), and is unsaved, so Save writes the next
    /// numbered copy beside that file.
    pub fn recovered(
        &mut self,
        source: Option<PathBuf>,
        format: Option<Format>,
        mm_per_unit: f64,
        suite: Option<forge_io::suite::Suite>,
    ) {
        self.current = match (source, format) {
            (Some(path), Some(format)) => Some(Current {
                path,
                format,
                mm_per_unit,
                blend: None,
                suite,
            }),
            _ => None,
        };
        self.saved = false;
    }

    /// Hands `path` to the desktop portal's Open With chooser, on a worker
    /// (SD-MF-010).
    fn hand_over(&mut self, ctx: &egui::Context, path: PathBuf) {
        let send = self.send.clone();
        let ctx = ctx.clone();
        let parent = self.parent.clone();
        std::thread::spawn(move || {
            let result = portal::open_with(&parent, &path).map_err(|e| match e {
                portal::Failure::NoPortal => "No Open With: Install xdg-desktop-portal".to_owned(),
                portal::Failure::Other(why) => format!("Open With Failed: {why}"),
            });
            let _ = send.send(Done::Handed(path, result));
            ctx.request_repaint();
        });
    }

    /// Reads `path` on a worker; for a `.blend`, mesh object `object`, or,
    /// with `None`, asks which when it holds several.
    fn read(&mut self, ctx: &egui::Context, path: PathBuf, mm_per_unit: f64) {
        self.read_object(ctx, path, mm_per_unit, None);
    }

    /// See [`Self::read`].
    fn read_object(
        &mut self,
        ctx: &egui::Context,
        path: PathBuf,
        mm_per_unit: f64,
        object: Option<String>,
    ) {
        let send = self.send.clone();
        let ctx = ctx.clone();
        self.busy = true;
        // The owner check (SD-MF-010): another suite application's `.glb`
        // asks first, unless the answer was Open Here.
        let check_owner = Format::of(&path) == Some(Format::Glb)
            && self.owner_cleared.take().as_ref() != Some(&path);
        std::thread::spawn(move || {
            let owned = check_owner
                .then(|| {
                    forge_io::owner::owner(&path)
                        .ok()
                        .and_then(|o| o.app_name())
                })
                .flatten();
            let done = if let Some(app) = owned {
                Done::Owned(path, mm_per_unit, app)
            } else if Format::of(&path) == Some(Format::Blend) {
                match (&object, forge_io::blend::mesh_objects(&path)) {
                    (None, Ok(names)) if names.len() > 1 => Done::Choose(path, mm_per_unit, names),
                    (_, Err(e)) => Done::Read(path, mm_per_unit, Err(e.to_string())),
                    _ => {
                        let result =
                            forge_io::blend::read_blend(&path, mm_per_unit, object.as_deref())
                                .map(Box::new)
                                .map_err(|e| e.to_string());
                        Done::Read(path, mm_per_unit, result)
                    }
                }
            } else {
                let result = forge_io::open(&path, mm_per_unit)
                    .map(Box::new)
                    .map_err(|e| e.to_string());
                Done::Read(path, mm_per_unit, result)
            };
            let _ = send.send(done);
            ctx.request_repaint();
        });
    }

    /// Writes `mesh` to `path` on a worker.
    fn write(
        &mut self,
        ctx: &egui::Context,
        path: PathBuf,
        format: Format,
        mm_per_unit: f64,
        mesh: &RawMesh,
    ) {
        // A newer suite format: asked before writing glTF or GLB over it.
        let suite = self.current.as_ref().and_then(|c| c.suite.clone());
        if matches!(format, Format::Gltf | Format::Glb)
            && suite.as_ref().is_some_and(forge_io::suite::Suite::newer)
            && !self.newer_ok
        {
            self.confirm_newer = Some((path, format, mm_per_unit));
            return;
        }
        let send = self.send.clone();
        let ctx = ctx.clone();
        let mut mesh = mesh.clone();
        // A .blend written back takes the object's name and transform; a
        // moved origin shifts the points and the object's location the
        // other way, so the part stays where it was (SD-MF-012 part two).
        // The session's mesh and the carried transform are left as they
        // are, so a second save gives the same file.
        let mut object = self.current.as_ref().and_then(|c| c.blend.clone());
        let origin = self.origin;
        if format == Format::Blend && origin != [0.0; 3] {
            for v in 0..mesh.vertex_count() {
                let p = mesh.positions()[v];
                mesh.set_position(v, [0, 1, 2].map(|k| (f64::from(p[k]) - origin[k]) as f32));
            }
            let offset = origin.map(|o| o / mm_per_unit);
            object = Some(object.unwrap_or_default().with_origin(offset));
        }
        self.writing = Some(self.revision);
        self.busy = true;
        std::thread::spawn(move || {
            // glTF replacement must never corrupt the previous export's buffer
            // (F05): its writer publishes a fresh buffer and swaps the JSON
            // atomically. Other formats are single-file atomic already.
            let written = if format == Format::Gltf {
                forge_io::write_gltf_replace(&path, &mesh, suite.as_ref())
            } else {
                forge_io::write(
                    &path,
                    format,
                    &mesh,
                    mm_per_unit,
                    object.as_ref(),
                    suite.as_ref(),
                )
            };
            let result = written.map_err(|e| {
                let refused = matches!(&e, FileError::Io(io) if io.kind() == std::io::ErrorKind::PermissionDenied);
                (e.to_string(), refused)
            });
            let _ = send.send(Done::Written(path, format, mm_per_unit, result));
            ctx.request_repaint();
        });
    }

    /// Takes finished work and says what the shell must do.
    pub fn poll(
        &mut self,
        ctx: &egui::Context,
        mesh: Option<&RawMesh>,
        state: (u64, u64),
    ) -> Vec<Event> {
        let mut events = std::mem::take(&mut self.queued);
        self.revision = state;
        while let Ok(done) = self.receive.try_recv() {
            self.busy = false;
            match done {
                Done::Picked(_, Ok(None)) => self.after_save = None,
                Done::Picked(_, Err(why)) => {
                    self.after_save = None;
                    events.push(Event::Message(why));
                }
                Done::Picked(Purpose::Open, Ok(Some(p))) => self.chosen(ctx, p.path),
                Done::Picked(Purpose::SaveAs, Ok(Some(p))) => {
                    if let (Some(c), Some(mesh)) = (self.current.clone(), mesh) {
                        if c.format.import_only() {
                            // Never redirect a chosen source path to an unconfirmed overwrite.
                            let append = p.path.extension().is_none();
                            let path = if append {
                                p.path.with_extension("ply")
                            } else {
                                p.path
                            };
                            if Format::of(&path) != Some(Format::Ply) || (append && path.exists()) {
                                self.after_save = None;
                                events.push(Event::Message("Choose A .ply Filename".into()));
                                continue;
                            }
                            self.converting = true;
                            self.write(ctx, path, Format::Ply, c.mm_per_unit, mesh);
                        } else {
                            let path = with_extension(p.path, c.format);
                            self.write(ctx, path, c.format, c.mm_per_unit, mesh);
                        }
                    } else {
                        self.after_save = None;
                    }
                }
                Done::Picked(Purpose::Image, Ok(Some(p))) => {
                    // The typed extension decides, else the list entry.
                    let ext = p
                        .path
                        .extension()
                        .map(|e| e.to_string_lossy().to_lowercase());
                    let jpg = match ext.as_deref() {
                        Some("jpg" | "jpeg") => true,
                        Some("png") => false,
                        _ => p.filter == Some(1),
                    };
                    let path = if ext
                        .as_deref()
                        .is_some_and(|e| ["png", "jpg", "jpeg"].contains(&e))
                    {
                        p.path
                    } else {
                        p.path.with_extension(if jpg { "jpg" } else { "png" })
                    };
                    events.push(Event::ExportImage(path, jpg));
                }
                Done::Picked(Purpose::Export(listed), Ok(Some(p))) => {
                    let current = self.current.as_ref();
                    let path = p.path;
                    // Do not silently redirect a conflicting name to a different
                    // destination whose overwrite the portal never confirmed.
                    if listed == [Format::Ply]
                        && Format::of(&path).is_some_and(|f| f != Format::Ply)
                    {
                        events.push(Event::Message(
                            "Point Clouds Require A .ply Filename".into(),
                        ));
                        continue;
                    }
                    let format = export_format(&listed, p.filter, &path).unwrap_or(listed[0]);
                    log::info!(
                        "export: list entry {:?}, name {}, format {}",
                        p.filter,
                        path.display(),
                        format.name()
                    );
                    let mm = match (format.has_unit(), current) {
                        (false, Some(c)) => c.mm_per_unit,
                        _ => 1.0,
                    };
                    if let Some(mesh) = mesh {
                        self.write(ctx, with_extension(path, format), format, mm, mesh);
                    }
                }
                Done::Read(path, _, Ok(opened)) if self.unit_read.as_ref() == Some(&path) => {
                    self.unit_read = None;
                    self.ask_unit = Some((path, opened));
                }
                Done::Read(path, mm, Ok(opened)) => {
                    let name = file_name(&path);
                    let count = if forge_io::is_point_cloud(&opened.mesh) {
                        format!("{} Points", opened.mesh.vertex_count())
                    } else {
                        format!("{} Triangles", opened.mesh.triangle_count())
                    };
                    events.push(Event::Message(format!("Opened {name}: {count}")));
                    if let Some(app) = opened.made_by {
                        events.push(Event::Message(format!(
                            "{name} Was Made By {app}: Hidden Faces, Hidden Edges And Switched-Off Layers Are Not In It, Its Groups Come As One Mesh, Points Are Read At f32"
                        )));
                    }
                    if !opened.dropped.is_empty() && Format::of(&path) == Some(Format::E57) {
                        let mut notes = Vec::new();
                        for item in &opened.dropped {
                            notes.push(match *item {
                                "missing scan poses" => "Scans without a pose use their original coordinates. Check alignment.",
                                "separate scan boundaries" => "Scans were combined into one cloud.",
                                "samples without valid positions" => "Samples without valid positions were skipped.",
                                "extra scanner attributes" => "Only sample positions were imported.",
                                "images" => "Images were skipped.",
                                _ => "Coordinate reference metadata was omitted. No reprojection was applied.",
                            });
                        }
                        self.warning = Some(format!("{name} · {}", notes.join(" ")));
                    } else if !opened.dropped.is_empty() {
                        self.warning = Some(format!(
                            "{name} Holds {}. MeshForge Keeps Geometry Only; They Are Not In What It Saves.",
                            title_list(&opened.dropped)
                        ));
                    }
                    if let Some(format) = Format::of(&path) {
                        self.current = Some(Current {
                            path: path.clone(),
                            format,
                            mm_per_unit: mm,
                            blend: opened.blend.clone(),
                            suite: opened.suite.clone(),
                        });
                    }
                    self.newer_ok = false;
                    // SUITE_shared (SD-MF-021): what the bottom line says.
                    if let Some(suite) = &opened.suite {
                        if suite.mixed {
                            events.push(Event::Message(format!(
                                "{name}'s Parts Use Different Profiles: The Part Has None"
                            )));
                        } else if let Some(p) = suite.part() {
                            events.push(Event::Message(format!("{name}: Profile {}", p.name)));
                        }
                        if suite.newer() {
                            events.push(Event::Message(format!(
                                "{name} Was Made With A Newer Suite Format (Version {}): MeshForge Reads What It Knows",
                                suite.version()
                            )));
                        }
                    }
                    self.saved = true;
                    events.push(Event::Recent(path));
                    events.push(Event::Show(Box::new(opened.mesh)));
                }
                Done::Choose(path, mm, names) => self.ask_object = Some((path, mm, names)),
                Done::Owned(path, mm, app) => self.ask_owner = Some((path, mm, app)),
                Done::Handed(path, Ok(())) => events.push(Event::Message(format!(
                    "{} Handed To The Desktop's Open With",
                    file_name(&path)
                ))),
                Done::Handed(_, Err(why)) => events.push(Event::Message(why)),
                Done::Read(path, _, Err(why)) => {
                    self.unit_read = None;
                    events.push(Event::Message(format!(
                        "Couldn't Open {}: {why}",
                        file_name(&path)
                    )));
                }
                Done::Written(path, format, mm, Ok(())) => {
                    let converting = std::mem::take(&mut self.converting);
                    let written = self.writing.take();
                    // Stale: an edit arrived while the write ran, so what was
                    // written is not the current state. A conversion is also
                    // stale if the document is no longer the import-only scan.
                    let stale = written.is_some_and(|r| r != state)
                        || (converting && !self.is_import_only());
                    if converting && stale {
                        // Keep editing the scan and keep recovery; re-raise the
                        // question for the newer work instead of switching away.
                        if let Some(pending) = self.after_save.take() {
                            self.asking = Some(pending);
                        }
                        events.push(Event::Message(format!(
                            "Saved {} · Newer Changes Unsaved",
                            file_name(&path)
                        )));
                        continue;
                    }
                    let mut text = if self.is_import_only() && !converting {
                        format!(
                            "Exported {} · {} Remains Open",
                            file_name(&path),
                            self.current.as_ref().map_or("Scan", |c| c.format.name())
                        )
                    } else {
                        format!("Saved {}", file_name(&path))
                    };
                    if !format.keeps_polygons()
                        && let Some(mesh) = mesh
                        && mesh.triangle_count() != mesh.live_face_count()
                    {
                        text.push_str(&format!(
                            " · {} Keeps Triangles Only: Quads Were Split",
                            format.name()
                        ));
                    }
                    if !format.keeps_groups()
                        && let Some(mesh) = mesh
                        && !mesh.vertex_groups().is_empty()
                    {
                        text.push_str(" · Vertex Groups Kept In GLB Only");
                    }
                    let is_current_format =
                        self.current.as_ref().is_some_and(|c| c.format == format);
                    let marks_saved = is_current_format || converting;
                    if converting {
                        events.push(Event::Recent(path.clone()));
                    }
                    if marks_saved {
                        let blend = self.current.as_ref().and_then(|c| c.blend.clone());
                        let suite = self.current.as_ref().and_then(|c| c.suite.clone());
                        self.current = Some(Current {
                            path: path.clone(),
                            format,
                            mm_per_unit: mm,
                            blend,
                            suite,
                        });
                        // Acknowledge saved only for the revision actually written.
                        self.saved = !stale;
                    }
                    events.push(Event::Message(text));
                    if marks_saved && stale {
                        // Newer edits outran the write: stay dirty, keep
                        // recovery, and defer the pending close/replacement by
                        // re-raising the unsaved-changes question.
                        if let Some(pending) = self.after_save.take() {
                            self.asking = Some(pending);
                        }
                        events.push(Event::Message(format!(
                            "{} Saved · Newer Changes Unsaved",
                            file_name(&path)
                        )));
                    } else if self.saved
                        && let Some(pending) = self.after_save.take()
                    {
                        self.run(ctx, pending);
                    }
                }
                Done::Written(path, _, _, Err((why, refused))) => {
                    self.writing = None;
                    self.converting = false;
                    if refused
                        && self
                            .current
                            .as_ref()
                            .is_none_or(|c| !c.format.import_only())
                    {
                        events.push(Event::Message(format!(
                            "Can't Write In {}: Choose Where To Save",
                            path.parent()
                                .map_or_else(String::new, |d| d.display().to_string())
                        )));
                        self.pick(ctx, Purpose::SaveAs);
                    } else {
                        self.after_save = None;
                        events.push(Event::Message(format!(
                            "Couldn't Save {}: {why}",
                            file_name(&path)
                        )));
                    }
                }
            }
        }
        events.append(&mut self.queued);
        events
    }

    /// The save-changes question, the unit question and the opening
    /// warning, over the canvas. `mesh` is the shown mesh, if any.
    pub fn windows(
        &mut self,
        ctx: &egui::Context,
        units: &mut FileUnits,
        mesh: Option<&RawMesh>,
    ) -> bool {
        let mut changed = false;
        if let Some(pending) = self.asking.clone() {
            let name = self
                .current
                .as_ref()
                .map_or_else(|| "Untitled".to_owned(), |c| file_name(&c.path));
            let can_save = self.can_save(mesh);
            let mut answer = None;
            egui::Window::new("Unsaved Changes")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(if self.is_import_only() {
                        format!("Save Changes From {name} As PLY?")
                    } else {
                        format!("Save Changes To {name}?")
                    });
                    ui.horizontal(|ui| {
                        if can_save
                            && ui
                                .button(self.save_label("Save"))
                                .on_hover_text(self.save_tip())
                                .clicked()
                        {
                            answer = Some(Answer::Save);
                        }
                        if ui.button("Don't Save").clicked() {
                            answer = Some(Answer::DontSave);
                        }
                        if ui.button("Cancel").clicked() {
                            answer = Some(Answer::Cancel);
                        }
                    });
                });
            if let Some(answer) = answer {
                self.asking = None;
                match answer {
                    Answer::Save => {
                        if let Some(mesh) = mesh {
                            self.after_save = Some(pending);
                            self.save(ctx, mesh);
                        }
                    }
                    Answer::DontSave => {
                        self.saved = true;
                        self.run(ctx, pending);
                    }
                    Answer::Cancel => {}
                }
            }
        }
        if let Some((path, format, mm)) = self.confirm_newer.clone() {
            let mut answer = None;
            egui::Window::new("Newer Suite Format")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(
                        "Made With A Newer Suite Format: Fields MeshForge Does Not Know Are Kept, Others May Change. Save Anyway?",
                    );
                    ui.horizontal(|ui| {
                        if ui.button("Save").clicked() {
                            answer = Some(true);
                        }
                        if ui.button("Cancel").clicked() {
                            answer = Some(false);
                        }
                    });
                });
            if let Some(save) = answer {
                self.confirm_newer = None;
                if save && let Some(mesh) = mesh {
                    self.newer_ok = true;
                    self.write(ctx, path, format, mm, mesh);
                } else {
                    self.after_save = None;
                }
            }
        }
        if let Some((path, opened)) = self.ask_unit.take() {
            let mut go = None;
            let size = file_size(&opened.mesh);
            egui::Window::new("Open")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(format!("{} Names No Unit. Its Unit:", file_name(&path)));
                    changed |= unit_choice(ui, units);
                    ui.add_space(4.0);
                    for (choice, k) in [
                        ("Blender (m)", FileUnits::Blender.mm_per_unit()),
                        ("Print (mm)", FileUnits::Print.mm_per_unit()),
                    ] {
                        ui.label(format!("{choice}: Opens At {}", size_text(size, k)));
                    }
                    if let FileUnits::Custom(u) = *units {
                        ui.label(format!(
                            "Custom ({}): Opens At {}",
                            u.symbol(),
                            size_text(size, u.mm())
                        ));
                    }
                    ui.horizontal(|ui| {
                        if ui.button("Open").clicked() {
                            go = Some(true);
                        }
                        if ui.button("Cancel").clicked() {
                            go = Some(false);
                        }
                    });
                });
            match go {
                None => self.ask_unit = Some((path, opened)),
                Some(false) => {}
                Some(true) => {
                    // Read once at 1 mm per unit; scaled here as the
                    // readers scale, then taken as any read file is.
                    let mm = units.mm_per_unit();
                    let mut opened = opened;
                    scale(&mut opened.mesh, mm);
                    let result = if Format::of(&path) == Some(Format::Xyz)
                        && opened
                            .mesh
                            .positions()
                            .iter()
                            .flatten()
                            .any(|x| !x.is_finite())
                    {
                        Err("XYZ coordinates exceed the selected unit range".into())
                    } else {
                        Ok(opened)
                    };
                    let _ = self.send.send(Done::Read(path, mm, result));
                    ctx.request_repaint();
                }
            }
        }
        if let Some((path, mm, names)) = self.ask_object.clone() {
            let mut chosen: Option<Option<String>> = None;
            egui::Window::new("Open Which Object?")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(format!(
                        "{} Holds {} Mesh Objects",
                        file_name(&path),
                        names.len()
                    ));
                    for name in &names {
                        if ui.button(name).clicked() {
                            chosen = Some(Some(name.clone()));
                        }
                    }
                    if ui.button("Cancel").clicked() {
                        chosen = Some(None);
                    }
                });
            if let Some(choice) = chosen {
                self.ask_object = None;
                if let Some(name) = choice {
                    self.read_object(ctx, path, mm, Some(name));
                }
            }
        }
        if let Some((path, mm, app)) = self.ask_owner.clone() {
            let mut chosen: Option<Option<bool>> = None;
            egui::Window::new("Open")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(owner_question(app));
                    ui.horizontal(|ui| {
                        if ui
                            .button(format!("Open In {app}"))
                            .on_hover_text("The Desktop's Open With Chooser")
                            .clicked()
                        {
                            chosen = Some(Some(true));
                        }
                        if ui
                            .button("Open Here")
                            .on_hover_text("Its Viewer Layer; The Original Is Never Overwritten")
                            .clicked()
                        {
                            chosen = Some(Some(false));
                        }
                        if ui.button("Cancel").clicked() {
                            chosen = Some(None);
                        }
                    });
                });
            if let Some(choice) = chosen {
                self.ask_owner = None;
                match choice {
                    Some(true) => self.hand_over(ctx, path),
                    Some(false) => {
                        self.owner_cleared = Some(path.clone());
                        self.read(ctx, path, mm);
                    }
                    None => {}
                }
            }
        }
        if let Some(text) = self.warning.clone() {
            egui::Window::new("Not Kept")
                .collapsible(false)
                .resizable(false)
                .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
                .show(ctx, |ui| {
                    ui.label(text);
                    if ui.button("OK").clicked() {
                        self.warning = None;
                    }
                });
        }
        changed
    }
}

/// A reply to the save-changes question.
#[derive(Clone, Copy)]
enum Answer {
    Save,
    DontSave,
    Cancel,
}

/// The unit choice: Blender (m), Print (mm) or Custom with its unit.
/// Returns whether it changed.
fn unit_choice(ui: &mut Ui, units: &mut FileUnits) -> bool {
    let before = *units;
    ui.horizontal(|ui| {
        ui.selectable_value(units, FileUnits::Blender, "Blender (m)");
        ui.selectable_value(units, FileUnits::Print, "Print (mm)");
        let custom = matches!(units, FileUnits::Custom(_));
        if ui.selectable_label(custom, "Custom").clicked() && !custom {
            *units = FileUnits::Custom(Units::Mm);
        }
    });
    if let FileUnits::Custom(unit) = units {
        ui.horizontal(|ui| {
            ui.label("Unit");
            for u in Units::ALL {
                ui.selectable_value(unit, u, u.symbol());
            }
        });
    }
    *units != before
}

/// The box size of `mesh` as read at 1 mm per unit: its file numbers.
fn file_size(mesh: &RawMesh) -> [f64; 3] {
    mesh.bounds().map_or([0.0; 3], |(lo, hi)| {
        [0, 1, 2].map(|i| f64::from(hi[i]) - f64::from(lo[i]))
    })
}

/// `size` (file numbers) at `mm_per_unit`, in mm: "237.6 × 145.6 × 144.9 mm".
fn size_text(size: [f64; 3], mm_per_unit: f64) -> String {
    let [x, y, z] = size.map(|v| v * mm_per_unit);
    format!("{x:.1} × {y:.1} × {z:.1} mm")
}

/// Scales every point of `mesh` by `mm_per_unit`, as the readers do.
fn scale(mesh: &mut RawMesh, mm_per_unit: f64) {
    if mm_per_unit == 1.0 {
        return;
    }
    mesh.scale_positions(mm_per_unit as f32);
}

/// Point-only scans export as PLY. For meshes, list the current format first.
fn export_order(first: Option<Format>, mesh: Option<&RawMesh>) -> Vec<Format> {
    if mesh.map_or_else(
        || first.is_some_and(Format::import_only),
        forge_io::is_point_cloud,
    ) {
        return vec![Format::Ply];
    }
    let first = first.filter(|f| !f.import_only()).unwrap_or(Format::Stl);
    std::iter::once(first)
        .chain(Format::ALL.into_iter().filter(|f| *f != first))
        .collect()
}

/// The dialog's list entry for `format`.
fn filter_of(format: Format) -> Filter {
    Filter::extensions(
        format!("{} (.{})", format.name(), format.extension()),
        &[format.extension()],
    )
}

/// The format Export writes: the list entry left chosen, else the typed
/// extension; `None` when neither says.
fn export_format(listed: &[Format], entry: Option<usize>, path: &Path) -> Option<Format> {
    entry
        .and_then(|i| listed.get(i).copied())
        .or_else(|| Format::of(path).filter(|f| listed.contains(f)))
}

/// `path` with `format`'s extension: kept if it has it, put in place of
/// another format's, added otherwise. The extension repeated is written
/// once: Cinnamon's file dialog adds the list entry's extension to a name
/// that has it already (`raven.stl.stl`, Thursday 12 November 2026).
fn with_extension(path: PathBuf, format: Format) -> PathBuf {
    match Format::of(&path) {
        Some(f) if f == format => {
            let mut path = path;
            while Format::of(&path.with_extension("")) == Some(format) {
                path = path.with_extension("");
            }
            return path;
        }
        Some(_) => return path.with_extension(format.extension()),
        None => {}
    }
    // A name typed with a trailing dot ("ox.") takes the extension once.
    let text = path.to_string_lossy();
    PathBuf::from(format!(
        "{}.{}",
        text.trim_end_matches('.'),
        format.extension()
    ))
}

/// `path`'s file name, as shown.
fn file_name(path: &Path) -> String {
    path.file_name().map_or_else(
        || path.display().to_string(),
        |n| n.to_string_lossy().into_owned(),
    )
}

/// "UVs, Materials And Colours".
fn title_list(items: &[&str]) -> String {
    let cap = |s: &str| {
        let mut c = s.chars();
        c.next()
            .map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
    };
    let words: Vec<String> = items.iter().map(|s| cap(s)).collect();
    match words.split_last() {
        Some((last, rest)) if !rest.is_empty() => format!("{} And {last}", rest.join(", ")),
        _ => words.join(""),
    }
}

/// The question for another suite application's file (SD-MF-010, as
/// SculptWerks asks it).
fn owner_question(app: &str) -> String {
    format!("This Is A {app} File. Open It In {app}, Or Open Its Viewer Layer Here?")
}

#[cfg(test)]
mod tests {

    #[test]
    fn the_owner_question_names_the_app() {
        assert_eq!(
            super::owner_question("SketchSmith"),
            "This Is A SketchSmith File. Open It In SketchSmith, Or Open Its Viewer Layer Here?"
        );
    }
    use super::*;

    #[test]
    fn extensions_and_lists() {
        assert_eq!(
            with_extension(PathBuf::from("a/ox"), Format::Obj),
            PathBuf::from("a/ox.obj")
        );
        assert_eq!(
            with_extension(PathBuf::from("a/ox."), Format::Stl),
            PathBuf::from("a/ox.stl")
        );
        assert_eq!(
            with_extension(PathBuf::from("ox.OBJ"), Format::Obj),
            PathBuf::from("ox.OBJ")
        );
        assert_eq!(
            with_extension(PathBuf::from("a/ox.stl"), Format::Glb),
            PathBuf::from("a/ox.glb")
        );
        assert_eq!(
            with_extension(PathBuf::from("a/ox.v2"), Format::Ply),
            PathBuf::from("a/ox.v2.ply")
        );
        assert_eq!(
            with_extension(PathBuf::from("a/raven.stl.stl"), Format::Stl),
            PathBuf::from("a/raven.stl")
        );
        assert_eq!(
            with_extension(PathBuf::from("ox.OBJ.obj"), Format::Obj),
            PathBuf::from("ox.OBJ")
        );
        assert_eq!(
            with_extension(PathBuf::from("v2.stl.stl.stl"), Format::Stl),
            PathBuf::from("v2.stl")
        );
        assert_eq!(
            with_extension(PathBuf::from("notes.ply.stl"), Format::Stl),
            PathBuf::from("notes.ply.stl")
        );
        assert_eq!(title_list(&["UVs", "materials"]), "UVs And Materials");
        assert_eq!(title_list(&["colours"]), "Colours");
        assert_eq!(FileUnits::Blender.mm_per_unit(), 1000.0);
        assert_eq!(FileUnits::Custom(Units::In).mm_per_unit(), 25.4);
    }

    /// Every event `files` hands out now.
    fn drain(files: &mut Files, ctx: &egui::Context) -> Vec<&'static str> {
        files
            .poll(ctx, None, (0, 0))
            .iter()
            .map(|e| match e {
                Event::Clear => "clear",
                Event::Quit => "quit",
                Event::Show(_) => "show",
                Event::Message(_) => "message",
                Event::Recent(_) => "recent",
                Event::ImageWindow => "image window",
                Event::ExportImage(..) => "export image",
            })
            .collect()
    }

    #[test]
    fn new_and_quit_run_at_once_with_nothing_unsaved() {
        let ctx = egui::Context::default();
        let mesh = forge_mesh::test_meshes::quad_box(1.0);
        let mut f = Files::new();
        f.current = Some(Current {
            path: PathBuf::from("/t/ox.stl"),
            format: Format::Stl,
            mm_per_unit: 1.0,
            blend: None,
            suite: None,
        });
        f.ask_then(&ctx, Some(&mesh), Pending::New);
        assert!(f.asking.is_none());
        assert!(f.current.is_none() && f.saved);
        assert_eq!(drain(&mut f, &ctx), ["clear"]);
        f.quit(&ctx, Some(&mesh));
        assert_eq!(drain(&mut f, &ctx), ["quit"]);
    }

    #[test]
    fn unsaved_changes_ask_first() {
        let ctx = egui::Context::default();
        let mesh = forge_mesh::test_meshes::quad_box(1.0);
        let mut f = Files::new();
        f.saved = false;
        f.quit(&ctx, Some(&mesh));
        assert_eq!(f.asking, Some(Pending::Quit));
        assert!(
            drain(&mut f, &ctx).is_empty(),
            "nothing runs until answered"
        );
        // No mesh shown: nothing to lose, so no question.
        f.asking = None;
        f.ask_then(&ctx, None, Pending::New);
        assert!(f.asking.is_none());
        assert_eq!(drain(&mut f, &ctx), ["clear"]);
    }

    fn edited_xyz() -> (Files, RawMesh) {
        let mut files = Files::new();
        files.opened_at_start(Path::new("scan.xyz"), 10., None);
        files.saved = false;
        let mut cloud = RawMesh::new("scan");
        for p in [[10., 20., 30.], [10., 20., 30.], [-10., 0., 0.]] {
            cloud.add_vertex(p);
        }
        (files, cloud)
    }

    #[test]
    fn xyz_save_as_switches_to_ply_only_after_success() {
        check_scan_save("scan.xyz", 10.);
    }

    #[test]
    fn e57_save_as_ply_keeps_millimetres() {
        check_scan_save("scan.e57", 1.);
    }

    fn check_scan_save(source: &str, mm: f64) {
        let (mut files, cloud) = edited_xyz();
        files.opened_at_start(Path::new(source), mm, None);
        files.saved = false;
        let ctx = egui::Context::default();
        assert!(files.can_save(Some(&cloud)));
        assert_eq!(files.save_label("Save"), "Save As PLY…");
        let dir = std::env::temp_dir().join(format!(
            "meshforge-xyz-save-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&dir).unwrap();
        let path = dir.join("scan.ply");
        files.after_save = Some(Pending::Quit);
        files
            .send
            .send(Done::Picked(
                Purpose::SaveAs,
                Ok(Some(Picked {
                    path: path.clone(),
                    filter: Some(0),
                })),
            ))
            .unwrap();
        let start = std::time::Instant::now();
        let mut events = files.poll(&ctx, Some(&cloud), (1, 2));
        while files.busy {
            assert!(start.elapsed().as_secs() < 10);
            assert!(!files.saved && files.is_import_only());
            std::thread::yield_now();
            events.extend(files.poll(&ctx, Some(&cloud), (1, 2)));
        }
        assert!(events.iter().any(|e| matches!(e, Event::Quit)));
        assert!(
            events
                .iter()
                .any(|e| matches!(e,Event::Recent(p) if p==&path))
        );
        assert!(files.saved);
        let current = files.current.unwrap();
        assert_eq!(current.format, Format::Ply);
        assert_eq!(current.path, path);
        assert_eq!(current.mm_per_unit, mm);
        assert_eq!(
            forge_io::open(&path, mm).unwrap().mesh.positions(),
            cloud.positions()
        );
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn cancelled_failed_and_stale_xyz_saves_keep_unsaved_work_open() {
        let ctx = egui::Context::default();
        for done in [
            Done::Picked(Purpose::SaveAs, Ok(None)),
            Done::Picked(
                Purpose::SaveAs,
                Ok(Some(Picked {
                    path: "scan.xyz".into(),
                    filter: Some(0),
                })),
            ),
            Done::Written(
                "scan.ply".into(),
                Format::Ply,
                10.,
                Err(("full".into(), false)),
            ),
            Done::Written("scan.ply".into(), Format::Ply, 10., Ok(())),
        ] {
            let (mut files, cloud) = edited_xyz();
            files.after_save = Some(Pending::Quit);
            if matches!(done, Done::Written(..)) {
                files.converting = true;
                files.writing = Some((1, 2));
            }
            files.send.send(done).unwrap();
            let events = files.poll(&ctx, Some(&cloud), (1, 3));
            assert!(!events.iter().any(|e| matches!(e, Event::Quit)));
            assert!(files.is_import_only() && !files.saved && !files.busy);
            assert!(files.after_save.is_none() && !files.converting && files.writing.is_none());
        }
    }

    #[test]
    fn save_that_outran_an_edit_stays_dirty_and_defers_the_pending_close() {
        let ctx = egui::Context::default();
        let mesh = forge_mesh::test_meshes::quad_box(1.0);
        let mut f = Files::new();
        f.current = Some(Current {
            path: PathBuf::from("/t/ox.stl"),
            format: Format::Stl,
            mm_per_unit: 1.0,
            blend: None,
            suite: None,
        });
        f.saved = false;
        // A write of revision (1, 2) is in flight behind a pending Quit.
        f.writing = Some((1, 2));
        f.after_save = Some(Pending::Quit);
        f.send
            .send(Done::Written(
                "/t/ox-MF01.stl".into(),
                Format::Stl,
                1.0,
                Ok(()),
            ))
            .unwrap();
        // It completes, but the document has moved on to (1, 3).
        let events = f.poll(&ctx, Some(&mesh), (1, 3));
        assert!(
            !events.iter().any(|e| matches!(e, Event::Quit)),
            "close deferred"
        );
        assert!(!f.saved, "newer edit keeps the document dirty");
        assert_eq!(f.asking, Some(Pending::Quit), "question re-raised");
        assert!(f.after_save.is_none() && f.writing.is_none());
        assert!(
            events
                .iter()
                .any(|e| matches!(e, Event::Message(t) if t.contains("Newer Changes Unsaved")))
        );
    }

    #[test]
    fn save_of_the_written_revision_saves_and_runs_the_pending_close() {
        let ctx = egui::Context::default();
        let mesh = forge_mesh::test_meshes::quad_box(1.0);
        let mut f = Files::new();
        f.current = Some(Current {
            path: PathBuf::from("/t/ox.stl"),
            format: Format::Stl,
            mm_per_unit: 1.0,
            blend: None,
            suite: None,
        });
        f.saved = false;
        f.writing = Some((1, 2));
        f.after_save = Some(Pending::Quit);
        f.send
            .send(Done::Written(
                "/t/ox-MF01.stl".into(),
                Format::Stl,
                1.0,
                Ok(()),
            ))
            .unwrap();
        // Nothing changed while the write ran: the revision still matches.
        let events = f.poll(&ctx, Some(&mesh), (1, 2));
        assert!(
            events.iter().any(|e| matches!(e, Event::Quit)),
            "pending close runs"
        );
        assert!(f.saved, "the written revision is current");
        assert!(f.after_save.is_none() && f.asking.is_none() && f.writing.is_none());
    }

    #[test]
    fn xyz_export_does_not_convert_the_active_document() {
        let (mut files, cloud) = edited_xyz();
        files
            .send
            .send(Done::Written("scan.ply".into(), Format::Ply, 10., Ok(())))
            .unwrap();
        let events = files.poll(&egui::Context::default(), Some(&cloud), (1, 2));
        assert!(matches!(events.as_slice(),[Event::Message(t)] if t.contains("XYZ Remains Open")));
        assert!(files.is_import_only() && !files.saved);
    }

    #[test]
    fn point_only_export_choices_follow_the_geometry() {
        let mut cloud = RawMesh::new("scan");
        cloud.add_vertex([1., 2., 3.]);
        for source in [
            None,
            Some(Format::Ply),
            Some(Format::Xyz),
            Some(Format::E57),
            Some(Format::Obj),
        ] {
            assert_eq!(export_order(source, Some(&cloud)), [Format::Ply]);
        }
        let mesh = forge_mesh::test_meshes::quad_box(10.);
        for f in [Format::Xyz, Format::E57] {
            let reconstructed = export_order(Some(f), Some(&mesh));
            assert_eq!(reconstructed, Format::ALL);
        }
        let listed = export_order(Some(Format::Ply), Some(&mesh));
        assert_eq!(listed[0], Format::Ply);
        assert_eq!(listed.len(), Format::ALL.len());
    }

    #[test]
    fn conflicting_cloud_filename_is_refused_before_starting_a_writer() {
        let mut files = Files::new();
        let mut cloud = RawMesh::new("scan");
        cloud.add_vertex([2., 3., 4.]);
        let picked = Picked {
            path: std::env::temp_dir()
                .join(format!("meshforge-conflict-{}.stl", std::process::id())),
            filter: Some(0),
        };
        files
            .send
            .send(Done::Picked(
                Purpose::Export(export_order(Some(Format::Ply), Some(&cloud))),
                Ok(Some(picked)),
            ))
            .unwrap();
        let events = files.poll(&egui::Context::default(), Some(&cloud), (0, 0));
        assert!(matches!(events.as_slice(), [Event::Message(text)] if text.contains(".ply")));
        assert!(!files.busy);
    }

    #[test]
    fn the_list_entry_decides_the_export_format() {
        assert_eq!(export_order(Some(Format::Xyz), None), [Format::Ply]);
        let listed = export_order(Some(Format::Obj), None);
        assert_eq!(export_format(&listed, None, Path::new("scan.xyz")), None);
        assert_eq!(listed.len(), Format::ALL.len());
        assert_eq!(listed[0], Format::Obj);
        let ox = Path::new("ox.stl");
        for (i, f) in listed.iter().enumerate() {
            assert_eq!(export_format(&listed, Some(i), ox), Some(*f));
        }
        assert_eq!(export_format(&listed, None, ox), Some(Format::Stl));
        assert_eq!(export_format(&listed, None, Path::new("ox")), None);
        assert_eq!(export_order(None, None)[0], Format::Stl);
    }

    #[test]
    fn the_unit_question_shows_each_size() {
        let mut m = forge_mesh::test_meshes::quad_box(237.6);
        let size = file_size(&m);
        assert_eq!(size_text(size, 1.0), "237.6 × 237.6 × 237.6 mm");
        assert_eq!(size_text(size, 1000.0), "237600.0 × 237600.0 × 237600.0 mm");
        scale(&mut m, 1000.0);
        let big = file_size(&m);
        assert!((big[0] - 237_600.0).abs() < 0.1, "{big:?}");
    }
}
