//! MeshForge — autosave and crash recovery | v1.0.0 | Thursday 31 December 2026
//!
//! SD-MF-006, adapted from SketchSmith autosave at 8257f07.
//! Meshes use a GLB recovery snapshot (`forge_io::write_recovery`, F04) that
//! keeps the editable scene — native faces, objects, visibility, locks,
//! selection and vertex groups — not just a triangulated surface. Point-only
//! clouds use binary PLY in mm,
//! preserving positions and duplicates. Original units live in metadata.
//! The worker writes an inactive slot before atomically publishing the
//! metadata that names it. Older sessions used a single `<id>.glb`.
//! Suite builder note: starting a worker does not confirm persistence.
//! Keep a recovered original until the replacement has been published.
//!
//! * The session holds an exclusive lock on `autosave/<id>.lock` while it
//!   runs. The operating system releases the lock when the process ends,
//!   however it ends, so a copy whose lock can be taken belongs to a session
//!   that crashed or was killed; a copy whose lock is held belongs to another
//!   MeshForge that is still open, and is left alone. This works across
//!   Flatpak sandboxes, which share the state folder but not process ids.
//! * The copy is removed when the work is saved, discarded or replaced, or
//!   returns to its saved state, and on a normal quit, so only a crash
//!   leaves one behind.

use std::fs::{self, File};
use std::path::{Path, PathBuf};
use std::thread::JoinHandle;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use forge_io::Format;
use forge_mesh::raw::RawMesh;
use serde::{Deserialize, Serialize};

/// Folder inside the state folder.
const DIR: &str = "autosave";

/// What a copy belongs to.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Meta {
    /// The file the work belongs to; `None` for a mesh never saved.
    #[serde(default)]
    pub source: Option<PathBuf>,
    /// That file's format, by its extension (`stl`, `obj`, …).
    #[serde(default)]
    pub format: Option<String>,
    /// Millimetres per unit in that file.
    #[serde(default = "one")]
    pub mm_per_unit: f64,
    /// The MeshForge version that wrote the copy.
    #[serde(default)]
    pub version: String,
}

fn one() -> f64 {
    1.0
}

impl Meta {
    /// The source file's format, including import-only XYZ.
    pub fn source_format(&self) -> Option<Format> {
        let ext = self.format.as_deref()?;
        Format::of(Path::new(&format!("x.{ext}")))
    }
}

/// A copy left behind by a session that ended without saving.
#[derive(Debug, Clone)]
pub struct Recovery {
    /// Session id.
    id: String,
    /// The copied mesh.
    pub model: PathBuf,
    /// What it belongs to.
    pub meta: Meta,
    /// When the copy was written.
    pub when: SystemTime,
}

impl Recovery {
    /// The name to show: the file name it belongs to, or "Untitled".
    pub fn display_name(&self) -> String {
        self.meta
            .source
            .as_deref()
            .and_then(Path::file_name)
            .map_or_else(|| "Untitled".into(), |n| n.to_string_lossy().into_owned())
    }

    /// How long ago the copy was written, in words.
    pub fn age(&self) -> String {
        let secs = SystemTime::now()
            .duration_since(self.when)
            .unwrap_or_default()
            .as_secs();
        let (n, unit) = match secs {
            0..60 => return "Less Than A Minute Ago".into(),
            60..3600 => (secs / 60, "Minute"),
            3600..86_400 => (secs / 3600, "Hour"),
            _ => (secs / 86_400, "Day"),
        };
        format!("{n} {unit}{} Ago", if n == 1 { "" } else { "s" })
    }
}

#[derive(Serialize, Deserialize)]
struct Snapshot {
    meta: Meta,
    alternate: bool,
    points: bool,
}

impl Snapshot {
    fn suffix(&self) -> &'static str {
        match (self.alternate, self.points) {
            (false, false) => "a.glb",
            (true, false) => "b.glb",
            (false, true) => "a.ply",
            (true, true) => "b.ply",
        }
    }
}

/// This session's autosave state.
pub struct Autosave {
    dir: PathBuf,
    id: String,
    /// Held for the life of the session (see the module notes).
    lock: Option<File>,
    /// Whether this session's copy exists on disk, or is being written.
    written: bool,
    /// The copy being written, so a removal waits for it.
    writing: Option<JoinHandle<Result<(), String>>>,
}

impl Autosave {
    /// Starts the session: creates the folder and takes the session lock.
    /// Failures are logged; autosave then simply does nothing.
    pub fn start(state_dir: &Path) -> Self {
        let dir = state_dir.join(DIR);
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_millis();
        // A count as well, so two sessions started in one millisecond by
        // one process (the tests) never share an id.
        static STARTED: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let n = STARTED.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let id = format!("{stamp}-{}-{n}", std::process::id());
        let lock = fs::create_dir_all(&dir)
            .and_then(|()| File::create(dir.join(format!("{id}.lock"))))
            .and_then(|f| f.try_lock().map(|()| f).map_err(std::io::Error::other));
        let lock = match lock {
            Ok(f) => Some(f),
            Err(e) => {
                log::warn!("autosave disabled: {e}");
                None
            }
        };
        Self {
            dir,
            id,
            lock,
            written: false,
            writing: None,
        }
    }

    fn file(&self, id: &str, ext: &str) -> PathBuf {
        self.dir.join(format!("{id}.{ext}"))
    }

    /// Copies `mesh` on a worker, with what it belongs to and the file's
    /// `SUITE_shared` (SD-MF-021). Returns whether the copy was started
    /// (failures in the worker are logged).
    pub fn write(
        &mut self,
        mesh: RawMesh,
        meta: Meta,
        suite: Option<forge_io::suite::Suite>,
    ) -> bool {
        if self.lock.is_none() {
            return false;
        }
        if self.writing.is_some() {
            return false;
        }
        let manifest = self.file(&self.id, "toml");
        let staged = self.file(&self.id, "toml.part");
        let base = self.file(&self.id, "lock");
        self.written = true;
        self.writing = Some(std::thread::spawn(move || {
            let previous = match fs::read_to_string(&manifest) {
                Ok(text) => Some(toml::from_str::<Snapshot>(&text).map_err(|e| e.to_string())?),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => None,
                Err(e) => return Err(e.to_string()),
            };
            let points = mesh.face_count() == 0;
            if mesh.vertex_count() == 0 || (!points && mesh.live_face_count() == 0) {
                return Err("No recoverable geometry".into());
            }
            let snapshot = Snapshot {
                meta,
                alternate: previous.as_ref().is_some_and(|p| !p.alternate),
                points,
            };
            let model = base.with_extension(snapshot.suffix());
            let text = toml::to_string(&snapshot).map_err(|e| e.to_string())?;
            if points {
                forge_io::write(&model, Format::Ply, &mesh, 1.0, None, suite.as_ref())
                    .map_err(|e| e.to_string())?;
            } else {
                // Full editable scene, not a triangulated copy (F04).
                forge_io::write_recovery(&model, &mesh, suite.as_ref())
                    .map_err(|e| e.to_string())?;
            }
            fs::write(&staged, text)
                .and_then(|()| fs::rename(&staged, &manifest))
                .map_err(|e| e.to_string())?;
            if let Some(old) = previous {
                let _ = fs::remove_file(base.with_extension(old.suffix()));
            }
            log::info!("autosaved to {}", model.display());
            Ok(())
        }));
        true
    }

    pub fn poll(&mut self) -> Option<Result<(), String>> {
        self.writing.as_ref()?.is_finished().then(|| self.wait())
    }

    fn wait(&mut self) -> Result<(), String> {
        match self.writing.take() {
            Some(h) => h
                .join()
                .unwrap_or_else(|_| Err("Autosave worker stopped".into())),
            None => Ok(()),
        }
    }

    fn remove_files(&self, id: &str) {
        for ext in ["glb", "toml", "a.glb", "b.glb", "a.ply", "b.ply"] {
            let path = self.file(id, ext);
            let _ = fs::remove_file(&path);
            let _ = fs::remove_file(self.file(id, &format!("{ext}.part")));
        }
    }

    /// Removes this session's copy (the work was saved, discarded or
    /// replaced).
    pub fn clear(&mut self) {
        let _ = self.wait();
        if self.written {
            self.remove_files(&self.id);
            self.written = false;
        }
    }

    /// Copies left by sessions that ended without saving, newest first.
    /// Leftover locks with no copy are tidied away.
    pub fn crashed(&self) -> Vec<Recovery> {
        let Ok(entries) = fs::read_dir(&self.dir) else {
            return Vec::new();
        };
        let mut found = Vec::new();
        for entry in entries.filter_map(Result::ok) {
            let path = entry.path();
            if path.extension().and_then(|e| e.to_str()) != Some("lock") {
                continue;
            }
            let Some(id) = path.file_stem().map(|s| s.to_string_lossy().into_owned()) else {
                continue;
            };
            if id == self.id {
                continue;
            }
            // A lock we can take belongs to a session that is no longer
            // running.
            let free = File::open(&path).is_ok_and(|f| f.try_lock().is_ok());
            if !free {
                continue;
            }
            let text = fs::read_to_string(self.file(&id, "toml")).unwrap_or_default();
            let (model, meta) = match toml::from_str::<Snapshot>(&text) {
                Ok(snapshot) => (self.file(&id, snapshot.suffix()), snapshot.meta),
                Err(_) => (
                    self.file(&id, "glb"),
                    toml::from_str(&text).unwrap_or_default(),
                ),
            };
            if let Ok(when) = fs::metadata(&model).and_then(|m| m.modified()) {
                found.push(Recovery {
                    id,
                    model,
                    meta,
                    when,
                });
            } else if ["glb", "a.glb", "b.glb", "a.ply", "b.ply"]
                .iter()
                .all(|ext| matches!(self.file(&id, ext).try_exists(), Ok(false)))
            {
                self.remove_files(&id);
                let _ = fs::remove_file(&path);
            }
        }
        found.sort_by_key(|r| std::cmp::Reverse(r.when));
        found
    }

    /// Deletes a recovered or refused copy and its lock.
    pub fn forget(&self, r: &Recovery) {
        self.remove_files(&r.id);
        let _ = fs::remove_file(self.file(&r.id, "lock"));
    }

    /// Ends the session normally: removes this session's copy and lock.
    pub fn finish(&mut self) {
        self.clear();
        if self.lock.take().is_some() {
            let _ = fs::remove_file(self.file(&self.id, "lock"));
        }
    }
}

/// The autosave interval: `minutes` from the settings (0 = off). Debug
/// builds accept `MESHFORGE_AUTOSAVE_SECS` instead, for testing.
pub fn interval(minutes: u32) -> Option<Duration> {
    #[cfg(debug_assertions)]
    if let Some(secs) = std::env::var("MESHFORGE_AUTOSAVE_SECS")
        .ok()
        .and_then(|s| s.parse::<u64>().ok())
    {
        return (secs > 0).then(|| Duration::from_secs(secs));
    }
    (minutes > 0).then(|| Duration::from_secs(u64::from(minutes) * 60))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("meshforge-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        d
    }

    fn mesh() -> RawMesh {
        let mut m = RawMesh::new("part");
        for p in [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        let g = m.insert_vertex_group(0, "Rim".into());
        m.set_weight(g, 1, Some(0.5));
        m
    }

    #[test]
    fn a_live_session_is_left_alone_and_a_crashed_one_found() {
        let dir = temp("autosave");
        let mut a = Autosave::start(&dir);
        let meta = Meta {
            source: Some("/parts/part.stl".into()),
            format: Some("stl".into()),
            mm_per_unit: 1.0,
            version: "test".into(),
        };
        assert!(a.write(mesh(), meta.clone(), None));
        a.wait().unwrap();
        let b = Autosave::start(&dir);
        // A is still running: its lock is held, so B finds nothing.
        assert!(b.crashed().is_empty());
        // A ends without finishing (a crash): its lock goes with it.
        drop(a);
        let found = b.crashed();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].meta, meta);
        assert_eq!(found[0].display_name(), "part.stl");
        assert_eq!(found[0].meta.source_format(), Some(Format::Stl));
        // The copy keeps the mesh and its groups.
        let back = forge_io::open(&found[0].model, 1.0).unwrap().mesh;
        assert_eq!(back.face_count(), 1);
        assert_eq!(back.vertex_groups()[0].name, "Rim");
        assert_eq!(back.vertex_groups()[0].weight(1), Some(0.5));
        b.forget(&found[0]);
        assert!(b.crashed().is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_normal_finish_leaves_nothing() {
        let dir = temp("autosave-finish");
        let mut a = Autosave::start(&dir);
        assert!(a.write(mesh(), Meta::default(), None));
        a.finish();
        let b = Autosave::start(&dir);
        assert!(b.crashed().is_empty());
        let left: Vec<_> = fs::read_dir(dir.join(DIR))
            .unwrap()
            .filter_map(Result::ok)
            .map(|e| e.file_name())
            .collect();
        assert_eq!(left.len(), 1, "only B's own lock: {left:?}");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn saving_or_discarding_removes_the_copy() {
        let dir = temp("autosave-clear");
        let mut a = Autosave::start(&dir);
        assert!(a.write(mesh(), Meta::default(), None));
        a.clear();
        drop(a);
        let b = Autosave::start(&dir);
        assert!(b.crashed().is_empty());
        let _ = fs::remove_dir_all(&dir);
    }

    fn cloud() -> RawMesh {
        let mut m = RawMesh::new("scan");
        for p in [
            [-1.5, 2., 3.],
            [10., 20., 30.],
            [10., 20., 30.],
            [0., 0., 0.],
        ] {
            m.add_vertex(p);
        }
        m
    }

    #[test]
    fn cloud_recovery_preserves_mm_duplicates_order_and_source() {
        for ext in ["xyz", "ply"] {
            let dir = temp(&format!("autosave-cloud-{ext}"));
            let mut a = Autosave::start(&dir);
            let meta = Meta {
                source: Some(format!("scan.{ext}").into()),
                format: Some(ext.into()),
                mm_per_unit: 25.4,
                ..Default::default()
            };
            assert!(a.write(mesh(), Meta::default(), None));
            a.wait().unwrap();
            assert!(a.write(cloud(), meta.clone(), None));
            a.wait().unwrap();
            let b = Autosave::start(&dir);
            assert!(b.crashed().is_empty());
            drop(a);
            let found = b.crashed();
            assert_eq!(found.len(), 1);
            let copy = &found[0];
            assert_eq!(copy.meta, meta);
            assert_eq!(
                copy.meta.source_format(),
                Format::of(meta.source.as_ref().unwrap())
            );
            assert_eq!(Format::of(&copy.model), Some(Format::Ply));
            let back = forge_io::open(&copy.model, 1.).unwrap().mesh;
            assert_eq!(back.positions(), cloud().positions());
            assert_eq!(back.face_count(), 0);
            b.forget(copy);
            assert!(!copy.model.exists());
            assert!(b.crashed().is_empty());
            fs::remove_dir_all(dir).unwrap();
        }
    }

    #[test]
    fn failed_publication_preserves_last_cloud_and_metadata() {
        let dir = temp("autosave-failure");
        let mut a = Autosave::start(&dir);
        let meta = Meta {
            mm_per_unit: 10.,
            ..Default::default()
        };
        assert!(a.write(cloud(), meta.clone(), None));
        a.wait().unwrap();
        fs::create_dir(a.file(&a.id, "toml.part")).unwrap();
        assert!(a.write(mesh(), Meta::default(), None));
        assert!(a.wait().is_err());
        drop(a);
        let b = Autosave::start(&dir);
        let found = b.crashed();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].meta, meta);
        assert_eq!(
            forge_io::open(&found[0].model, 1.)
                .unwrap()
                .mesh
                .positions(),
            cloud().positions()
        );
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn legacy_glb_and_source_metadata_still_open() {
        let dir = temp("autosave-legacy");
        let a = Autosave::start(&dir);
        let meta = Meta {
            format: Some("stl".into()),
            ..Default::default()
        };
        forge_io::write(&a.file(&a.id, "glb"), Format::Glb, &mesh(), 1., None, None).unwrap();
        fs::write(a.file(&a.id, "toml"), toml::to_string(&meta).unwrap()).unwrap();
        drop(a);
        let b = Autosave::start(&dir);
        let found = b.crashed();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].meta, meta);
        assert_eq!(
            forge_io::open(&found[0].model, 1.)
                .unwrap()
                .mesh
                .face_count(),
            1
        );
        fs::remove_dir_all(dir).unwrap();
    }

    /// A two-object scene: a quad in a hidden "lid", a triangle selected in
    /// the base object, and a vertex group — the editable state F04 keeps.
    fn scene() -> RawMesh {
        let mut m = RawMesh::new("part");
        for p in [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
            [20.0, 0.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        m.insert_object(1, "lid".into());
        m.set_active_object(1);
        m.add_face(&[0, 1, 2, 3]);
        m.set_active_object(0);
        m.add_face(&[1, 4, 2]);
        m.set_selected(0, true);
        m.set_object_visible(1, false);
        let g = m.insert_vertex_group(0, "rim".into());
        m.set_weight(g, 2, Some(0.75));
        m
    }

    #[test]
    fn mesh_recovery_keeps_native_faces_objects_and_selection() {
        let dir = temp("autosave-scene");
        let mut a = Autosave::start(&dir);
        let meta = Meta {
            source: Some("/parts/part.obj".into()),
            format: Some("obj".into()),
            mm_per_unit: 1.0,
            version: "test".into(),
        };
        assert!(a.write(scene(), meta, None));
        a.wait().unwrap();
        let b = Autosave::start(&dir);
        drop(a);
        let found = b.crashed();
        assert_eq!(found.len(), 1);
        assert_eq!(Format::of(&found[0].model), Some(Format::Glb));
        let back = forge_io::open(&found[0].model, 1.0).unwrap().mesh;
        // The whole editable scene came back, not a triangulated surface.
        assert_eq!(back, scene(), "the editable scene recovered whole");
        assert_eq!(back.face(0), [0, 1, 2, 3], "the quad stayed a quad");
        assert_eq!(back.object_name(1), "lid");
        assert!(!back.object_visible(1), "the lid is still hidden");
        assert!(back.is_selected(0), "the selection survived");
        b.forget(&found[0]);
        fs::remove_dir_all(&dir).unwrap();
    }
}
