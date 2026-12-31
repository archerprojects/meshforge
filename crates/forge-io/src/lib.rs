//! # forge-io
//!
//! MeshForge — file input and output | v1.0.0 | Thursday 31 December 2026
//!
//! Every file MeshForge reads or writes.
//!
//! * **Import and export:** OBJ (quads and n-gons kept), STL (binary and
//!   ASCII), PLY, glTF and GLB, 3MF. Large files are read as a stream.
//! * **Point-only imports:** XYZ and E57 (registered scans in metres).
//! * **Units:** presets on import (Blender in metres, Print in millimetres,
//!   Custom); glTF is metres by its specification and 3MF stores its unit,
//!   so both are read automatically.
//! * **No native format** (production notes §2 item 16): a mesh is opened
//!   from its own file, saved as numbered copies beside it
//!   (`name-MF01.stl`, [`next_save_path`]) and exported to other formats.
//! * Atomic saving: a crash or a full disk never leaves a half-written file.
//! * PNG and JPG encoding for Export Canvas Image.
//!
//! Dependency rule: never depends on `forge-render`.
//!
//! Built so far:
//!
//! * [`stl`] — STL, binary and text, read; binary written;
//! * [`obj`] — OBJ read and written, quads and n-gons kept;
//! * [`ply`] — PLY, text and binary, read; binary written; quads and
//!   n-gons kept;
//! * [`gltf`] — glTF (`.gltf` with its `.bin`) and GLB read and written;
//! * [`threemf`] — 3MF read and written, through [`zip`];
//! * [`blend`] — Blender's `.blend` (4.0 and later, uncompressed) read, one
//!   mesh object with its vertex groups and transform; written as a whole
//!   file on Blender's own template.
//!
//! Every reader gives a raw-layer mesh in millimetres, Z up; every writer
//! takes one. Formats with a unit of their own (glTF in metres, 3MF its
//! stored unit on reading, millimetres on writing) ignore the unit passed
//! in.

pub mod blend;
pub mod e57;
pub mod gltf;
pub mod obj;
pub mod owner;
pub mod ply;
pub mod stl;
pub mod suite;
pub mod threemf;
pub mod xyz;
mod zip;

use std::path::{Path, PathBuf};

use forge_mesh::raw::RawMesh;

/// Why a file could not be read or written.
#[derive(Debug)]
pub enum FileError {
    /// The file could not be read or written.
    Io(std::io::Error),
    /// The file was read but its content is broken or not supported.
    Damaged(String),
    /// Too large for the format.
    TooLarge,
}

impl std::fmt::Display for FileError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FileError::Io(e) => write!(f, "{e}"),
            FileError::Damaged(why) => write!(f, "{why}"),
            FileError::TooLarge => write!(f, "too large for the format"),
        }
    }
}

impl std::error::Error for FileError {}

impl From<std::io::Error> for FileError {
    fn from(e: std::io::Error) -> Self {
        FileError::Io(e)
    }
}

/// A mesh file format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// STL (binary written; binary and text read).
    Stl,
    /// Wavefront OBJ.
    Obj,
    /// Stanford PLY (binary written; binary and text read).
    Ply,
    /// XYZ point clouds, import only.
    Xyz,
    /// E57 scanner data in metres, import only.
    E57,
    /// glTF: `.gltf` text with a `.bin` beside it.
    Gltf,
    /// glTF binary, one `.glb` file.
    Glb,
    /// 3MF: its stored unit on reading, millimetres on writing.
    ThreeMf,
    /// Blender's `.blend`, 4.0 and later, uncompressed.
    Blend,
}

impl Format {
    /// All round-trip formats, in export order.
    pub const ALL: [Format; 7] = [
        Format::Stl,
        Format::Obj,
        Format::Ply,
        Format::Glb,
        Format::Gltf,
        Format::ThreeMf,
        Format::Blend,
    ];

    /// Every extension available for opening.
    pub fn readable() -> impl Iterator<Item = Self> {
        Self::ALL.into_iter().chain([Self::Xyz, Self::E57])
    }

    /// Imported scans use Save As PLY.
    pub fn import_only(self) -> bool {
        matches!(self, Self::Xyz | Self::E57)
    }

    /// The format of `path`, by its extension.
    pub fn of(path: &Path) -> Option<Format> {
        let ext = path.extension()?.to_str()?.to_ascii_lowercase();
        Self::readable().find(|f| f.extension() == ext)
    }

    /// The extension written, without the dot.
    pub fn extension(self) -> &'static str {
        match self {
            Format::Stl => "stl",
            Format::Obj => "obj",
            Format::Ply => "ply",
            Format::Xyz => "xyz",
            Format::E57 => "e57",
            Format::Gltf => "gltf",
            Format::Glb => "glb",
            Format::ThreeMf => "3mf",
            Format::Blend => "blend",
        }
    }

    /// The format's name as shown.
    pub fn name(self) -> &'static str {
        match self {
            Format::Stl => "STL",
            Format::Obj => "OBJ",
            Format::Ply => "PLY",
            Format::Xyz => "XYZ",
            Format::E57 => "E57",
            Format::Gltf => "glTF",
            Format::Glb => "GLB",
            Format::ThreeMf => "3MF",
            Format::Blend => "Blender",
        }
    }

    /// Whether the file says its own unit, so none is asked for.
    pub fn has_unit(self) -> bool {
        matches!(
            self,
            Format::Gltf | Format::Glb | Format::ThreeMf | Format::E57
        )
    }

    /// Whether the format keeps faces of more than three corners.
    pub fn keeps_polygons(self) -> bool {
        matches!(self, Format::Obj | Format::Ply | Format::Blend)
    }

    /// Whether the format keeps vertex groups with their weights: glTF
    /// and GLB, as point values (`gltf.rs`), and `.blend`.
    pub fn keeps_groups(self) -> bool {
        matches!(self, Format::Gltf | Format::Glb | Format::Blend)
    }
}

/// An opened mesh, and what the file held that MeshForge does not keep
/// (UVs, materials, colours, textures), for the warning on opening.
pub struct Opened {
    /// The mesh, in millimetres, Z up.
    pub mesh: RawMesh,
    /// What was dropped, by name; empty if nothing.
    pub dropped: Vec<&'static str>,
    /// From a `.blend`: the object's name and transform, for Save.
    pub blend: Option<blend::BlendObject>,
    /// From a glTF another suite app wrote (its own model listed in
    /// `extensionsUsed`): that app's name. MeshForge reads only the viewer
    /// layer, so what that app hides is not in it (SD-MF-001).
    pub made_by: Option<&'static str>,
    /// From a glTF: the suite's shared extension (profiles, the part's
    /// profile; SD-MF-021), carried through on save.
    pub suite: Option<suite::Suite>,
}

/// Opens the mesh file `path`. `mm_per_unit` scales formats without a unit
/// of their own (STL, OBJ, PLY, XYZ).
pub fn open(path: &Path, mm_per_unit: f64) -> Result<Opened, FileError> {
    let format = Format::of(path)
        .ok_or_else(|| FileError::Damaged("not a format MeshForge opens".into()))?;
    match format {
        Format::Stl => stl::read_stl(path, mm_per_unit),
        Format::Obj => obj::read_obj(path, mm_per_unit),
        Format::Ply => ply::read_ply(path, mm_per_unit),
        Format::Xyz => xyz::read_xyz(path, mm_per_unit),
        Format::E57 => e57::read_e57(path),
        Format::Gltf | Format::Glb => gltf::read_gltf(path),
        Format::ThreeMf => threemf::read_3mf(path),
        Format::Blend => blend::read_blend(path, mm_per_unit, None),
    }
}

/// Point-only scans have no face records. Deleted faces do not turn
/// an edited mesh into a scan.
pub fn is_point_cloud(mesh: &RawMesh) -> bool {
    mesh.face_count() == 0 && mesh.vertex_count() != 0
}

/// Writes `mesh` to `path` as `format`. `mm_per_unit` scales formats
/// without a unit of their own (STL, OBJ, PLY). Point clouds require PLY
/// and retain every sample. Meshes with faces are packed first
/// (`RawMesh::compacted`): faces removed by edits and unused points are
/// left out. The file is written whole to a temporary name beside it, then
/// renamed, so a failure never leaves half a file.
pub fn write(
    path: &Path,
    format: Format,
    mesh: &RawMesh,
    mm_per_unit: f64,
    object: Option<&blend::BlendObject>,
    suite: Option<&suite::Suite>,
) -> Result<(), FileError> {
    // Face-based packing would discard every sample of a point cloud.
    if is_point_cloud(mesh) {
        // Refuse before packing or creating even a sidecar or temporary file.
        if format != Format::Ply {
            return Err(FileError::Damaged("Point clouds require PLY export".into()));
        }
        return atomic(path, &ply::write_ply(mesh, mm_per_unit));
    }
    let packed = mesh.compacted();
    let mesh = &packed;
    match format {
        Format::Stl => atomic(path, &stl::write_stl(mesh, mm_per_unit)),
        Format::Obj => atomic(path, obj::write_obj(mesh, mm_per_unit).as_bytes()),
        Format::Ply => atomic(path, &ply::write_ply(mesh, mm_per_unit)),
        Format::Xyz | Format::E57 => Err(FileError::Damaged(format!(
            "{} is import only",
            format.name()
        ))),
        Format::Glb => atomic(path, &gltf::write_glb(mesh, suite)?),
        Format::Gltf => {
            let bin = path.with_extension("bin");
            let name = bin
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_default();
            let (json, data) = gltf::write_gltf(mesh, &name, suite)?;
            atomic(&bin, &data)?;
            atomic(path, json.as_bytes())
        }
        Format::ThreeMf => atomic(path, &threemf::write_3mf(mesh)?),
        Format::Blend => atomic(path, &blend::write_blend(mesh, mm_per_unit, object)?),
    }
}

/// Writes a full-fidelity crash-recovery snapshot of `mesh` to `path` as a
/// GLB (F04): the editable scene — native faces, the object partition,
/// visibility, locks, selection and groups — travels in a private chunk, so
/// recovery restores what the user had, not just a triangulated surface. One
/// atomic file. Not for interchange export; use [`write`] for that.
pub fn write_recovery(
    path: &Path,
    mesh: &RawMesh,
    suite: Option<&suite::Suite>,
) -> Result<(), FileError> {
    atomic(path, &gltf::write_recovery_glb(mesh, suite)?)
}

/// Writes `bytes` to a temporary file beside `path`, then renames it over.
fn atomic(path: &Path, bytes: &[u8]) -> Result<(), FileError> {
    let mut temp = path.as_os_str().to_owned();
    temp.push(".part");
    let temp = PathBuf::from(temp);
    std::fs::write(&temp, bytes)?;
    std::fs::rename(&temp, path).inspect_err(|_| {
        let _ = std::fs::remove_file(&temp);
    })?;
    Ok(())
}

/// Writes a two-file glTF (`.gltf` and its buffer) to `path`, replacing any
/// export already there, so a failure can never leave the previous export's
/// JSON pointing at a half-written or replaced buffer (F05). Used by the GUI
/// export, which writes in place; the headless routine writer uses [`write`],
/// which it already isolates in its own staging folder. The new buffer is
/// published under a fresh, unique name the new JSON references — the old
/// buffer is untouched until the JSON is atomically in place, then removed.
/// Staging and buffer names are created exclusively in the destination folder,
/// so a concurrent export cannot reuse them. A point cloud is refused (it has
/// no glTF form); meshes are packed first, as [`write`] does.
pub fn write_gltf_replace(
    path: &Path,
    mesh: &RawMesh,
    suite: Option<&suite::Suite>,
) -> Result<(), FileError> {
    if is_point_cloud(mesh) {
        return Err(FileError::Damaged("Point clouds require PLY export".into()));
    }
    let packed = mesh.compacted();
    let dir = path.parent().unwrap_or_else(|| Path::new("."));
    let stem = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    // The buffer the live JSON references now (if any), to remove after the
    // swap. Read before anything is written.
    let previous = previous_gltf_buffer(path);
    // A fresh buffer, reserved exclusively, that the new JSON will name — never
    // the old one, so the old buffer is untouched until the swap succeeds.
    let (buffer_path, buffer_name) = reserve_unique(dir, &stem, "bin")?;
    let publish = (|| {
        let (json, data) = gltf::write_gltf(&packed, &buffer_name, suite)?;
        atomic(&buffer_path, &data)?;
        atomic(path, json.as_bytes())
    })();
    if let Err(e) = publish {
        // The previous pair is untouched; drop only what we reserved or wrote.
        let _ = std::fs::remove_file(&buffer_path);
        return Err(e);
    }
    // The new JSON is live. Remove the superseded buffer, if there was one and
    // it is not the file we just published.
    if let Some(old) = previous
        && old != buffer_path
    {
        let _ = std::fs::remove_file(old);
    }
    Ok(())
}

/// The buffer file the glTF at `path` references now, resolved in its folder;
/// `None` if `path` is absent or unreadable, or names an inline data buffer.
fn previous_gltf_buffer(path: &Path) -> Option<PathBuf> {
    let text = std::fs::read_to_string(path).ok()?;
    let doc: serde_json::Value = serde_json::from_str(&text).ok()?;
    let uri = doc["buffers"][0]["uri"].as_str()?;
    if uri.starts_with("data:") {
        return None;
    }
    let dir = path.parent().unwrap_or_else(|| Path::new("."));
    Some(dir.join(gltf::percent_decode(uri)))
}

/// Reserves a fresh `<stem>.<unique>.<ext>` in `dir`, creating it exclusively
/// so a concurrent writer cannot take the same name. Returns its path and
/// file name.
fn reserve_unique(dir: &Path, stem: &str, ext: &str) -> Result<(PathBuf, String), FileError> {
    use std::sync::atomic::{AtomicU32, Ordering};
    static SEQ: AtomicU32 = AtomicU32::new(0);
    let pid = std::process::id();
    for _ in 0..10_000 {
        let n = SEQ.fetch_add(1, Ordering::Relaxed);
        let stamp = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.subsec_nanos());
        let name = format!("{stem}.{pid:x}-{n:x}-{stamp:x}.{ext}");
        let path = dir.join(&name);
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&path)
        {
            Ok(_) => return Ok((path, name)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(FileError::Io(e)),
        }
    }
    Err(FileError::Damaged(
        "could not reserve a unique buffer name".into(),
    ))
}

/// The next numbered save of the file `path`: `name-MF01.ext` beside it,
/// one past the highest number already in its folder; a file already
/// numbered (`name-MF03.ext`) carries on from its base name.
pub fn next_save_path(path: &Path) -> PathBuf {
    let dir = path.parent().unwrap_or(Path::new("."));
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().into_owned())
        .unwrap_or_default();
    let stem = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    let base = save_base(&stem).to_owned();
    let highest = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|entry| {
            let p = entry.path();
            let same_ext =
                p.extension().map(|e| e.to_string_lossy().into_owned()) == Some(ext.clone());
            let s = p.file_stem()?.to_string_lossy().into_owned();
            let n = s
                .strip_prefix(&base)?
                .strip_prefix("-MF")?
                .parse::<u32>()
                .ok()?;
            same_ext.then_some(n)
        })
        .max()
        .unwrap_or(0);
    dir.join(format!("{base}-MF{:02}.{ext}", highest + 1))
}

/// `stem` without a trailing `-MFnn`.
fn save_base(stem: &str) -> &str {
    match stem.rsplit_once("-MF") {
        Some((base, n)) if !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()) => base,
        _ => stem,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saves_are_numbered_beside_the_original() {
        let d = std::env::temp_dir().join(format!("forge-io-save-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let ox = d.join("ox.stl");
        assert_eq!(next_save_path(&ox), d.join("ox-MF01.stl"));
        std::fs::write(d.join("ox-MF01.stl"), b"").unwrap();
        std::fs::write(d.join("ox-MF07.stl"), b"").unwrap();
        std::fs::write(d.join("ox-MF09.obj"), b"").unwrap();
        assert_eq!(next_save_path(&ox), d.join("ox-MF08.stl"));
        assert_eq!(
            next_save_path(&d.join("ox-MF01.stl")),
            d.join("ox-MF08.stl")
        );
        std::fs::remove_dir_all(&d).unwrap();
        assert_eq!(save_base("ox-MF12"), "ox");
        assert_eq!(save_base("ox-MF"), "ox-MF");
        assert_eq!(save_base("my-MFile"), "my-MFile");
    }

    #[test]
    fn formats_by_extension() {
        assert_eq!(Format::of(Path::new("a/b.STL")), Some(Format::Stl));
        assert_eq!(Format::of(Path::new("b.glb")), Some(Format::Glb));
        assert_eq!(Format::of(Path::new("b.PLY")), Some(Format::Ply));
        assert_eq!(Format::of(Path::new("scan.XyZ")), Some(Format::Xyz));
        assert_eq!(Format::of(Path::new("b.fbx")), None);
    }

    /// A box of six quads and one triangle cap, for the round trips.
    pub(crate) fn sample() -> RawMesh {
        forge_mesh::test_meshes::quad_box(20.0)
    }

    #[test]
    fn cloud_exports_preserve_samples_or_leave_all_files_untouched() {
        let dir = std::env::temp_dir().join(format!(
            "forge-io-cloud-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&dir).unwrap();
        let xyz = dir.join("input.xyz");
        std::fs::write(&xyz, "-1 0 0\n1 2 3\n1 2 3\n4 5 6\n").unwrap();
        let cloud = open(&xyz, 10.).unwrap().mesh;
        let ply = dir.join("input.ply");
        write(&ply, Format::Ply, &cloud, 10., None, None).unwrap();
        let back = open(&ply, 10.).unwrap().mesh;
        assert!(is_point_cloud(&back));
        assert_eq!(back.positions(), cloud.positions());
        assert_eq!(back.positions()[1], [10., 20., 30.]);
        assert_eq!(back.vertex_count(), 4);
        let bin = dir.join("dest.bin");
        std::fs::write(&bin, b"buffer").unwrap();
        for format in Format::readable().filter(|f| *f != Format::Ply) {
            let path = dir.join(format!("dest.{}", format.extension()));
            for source in [&cloud, &back] {
                assert!(write(&path, format, source, 1., None, None).is_err());
                assert!(!path.exists());
                std::fs::write(&path, b"existing").unwrap();
                assert!(write(&path, format, source, 1., None, None).is_err());
                assert_eq!(std::fs::read(&path).unwrap(), b"existing");
                assert_eq!(std::fs::read(&bin).unwrap(), b"buffer");
                std::fs::remove_file(&path).unwrap();
            }
        }
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 3);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn every_format_round_trips() {
        let d = std::env::temp_dir().join(format!("forge-io-trip-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let m = sample();
        for f in Format::ALL {
            let path = d.join(format!("box.{}", f.extension()));
            write(&path, f, &m, 1.0, None, None).unwrap();
            let back = open(&path, 1.0).unwrap().mesh;
            let faces = if f.keeps_polygons() { 6 } else { 12 };
            assert_eq!(back.face_count(), faces, "{f:?}");
            let (lo, hi) = back.bounds().unwrap();
            let (elo, ehi) = m.bounds().unwrap();
            for k in 0..3 {
                assert!(
                    (lo[k] - elo[k]).abs() < 1e-3 && (hi[k] - ehi[k]).abs() < 1e-3,
                    "{f:?}"
                );
            }
        }
        std::fs::remove_dir_all(&d).unwrap();
    }

    fn f05_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "forge-io-{tag}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&dir).unwrap();
        dir
    }

    fn count_bins(dir: &Path) -> usize {
        std::fs::read_dir(dir)
            .unwrap()
            .filter_map(Result::ok)
            .filter(|e| e.path().extension().and_then(|x| x.to_str()) == Some("bin"))
            .count()
    }

    #[test]
    fn a_failed_gltf_replacement_keeps_the_previous_pair() {
        // F05: a first export makes a good .gltf + buffer. A second replacement
        // is forced to fail at the JSON swap (its staging path is a directory).
        // The previous pair must be whole, still open, and leave no orphan.
        let dir = f05_dir("gltf-f05-fail");
        let m = sample();
        let gltf = dir.join("box.gltf");
        write_gltf_replace(&gltf, &m, None).unwrap();
        let before_json = std::fs::read(&gltf).unwrap();
        let buffer1 = previous_gltf_buffer(&gltf).expect("the first export names a buffer");
        let before_buf = std::fs::read(&buffer1).unwrap();
        assert!(open(&gltf, 1.0).is_ok());
        // Break the next JSON swap: the staging path it needs is a directory.
        std::fs::create_dir(dir.join("box.gltf.part")).unwrap();
        assert!(write_gltf_replace(&gltf, &m, None).is_err());
        assert_eq!(std::fs::read(&gltf).unwrap(), before_json, "JSON untouched");
        assert_eq!(
            std::fs::read(&buffer1).unwrap(),
            before_buf,
            "buffer untouched"
        );
        assert!(open(&gltf, 1.0).is_ok(), "the previous pair still opens");
        assert_eq!(
            count_bins(&dir),
            1,
            "the half-published buffer was cleaned up"
        );
        // Reserved staging names are unique, so a concurrent export cannot
        // reuse them.
        let (p1, _) = reserve_unique(&dir, "x", "bin").unwrap();
        let (p2, _) = reserve_unique(&dir, "x", "bin").unwrap();
        assert_ne!(p1, p2);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn gltf_replacement_swaps_the_buffer_and_leaves_no_orphan() {
        // F05: replacing an export publishes a fresh buffer, swaps the JSON to
        // it, then removes the old one — so buffers never accumulate.
        let dir = f05_dir("gltf-f05-swap");
        let gltf = dir.join("box.gltf");
        write_gltf_replace(&gltf, &sample(), None).unwrap();
        let first = previous_gltf_buffer(&gltf).unwrap();
        write_gltf_replace(&gltf, &sample(), None).unwrap();
        let second = previous_gltf_buffer(&gltf).unwrap();
        assert_ne!(first, second, "a fresh buffer name each time");
        assert!(!first.exists(), "the superseded buffer was removed");
        assert!(second.exists());
        assert_eq!(count_bins(&dir), 1);
        assert!(open(&gltf, 1.0).is_ok());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
