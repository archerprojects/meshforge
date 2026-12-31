//! MeshForge — the owner check | v1.0.0 | Thursday 31 December 2026
//!
//! Which suite application a `.glb` belongs to (SD-MF-010). **Taken from
//! SculptWerks** `crates/werks-io/src/owner.rs` at its confirmed commit
//! `911d559` (0.0.17, Monday 16 November 2026), read only; SculptWerks owns
//! the check. MeshForge has no file of its own, so a file is SketchSmith's,
//! SculptWerks' or another program's.
//!
//! The suite's applications each keep their model in an extension of
//! their own, listed in `extensionsUsed`. Only the file's 12-byte header
//! and its JSON chunk are read, so the check costs nothing on a large file.

use std::io::Read;
use std::path::Path;

use serde_json::Value;

use crate::FileError;
use crate::gltf::{CHUNK_JSON, MAGIC, damaged, u32_at};

/// SketchSmith's model extension.
pub const SKETCHSMITH: &str = "SKETCHSMITH_model";
/// SculptWerks' model extension.
pub const SCULPTWERKS: &str = "SCULPTWERKS_model";

/// Whose a `.glb` file is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Owner {
    /// SketchSmith's: open it there, or its viewer layer here.
    SketchSmith,
    /// SculptWerks': open it there, or its viewer layer here.
    SculptWerks,
    /// Another program's: open it here.
    Other,
}

impl Owner {
    /// The application's name, for the question; `None` for [`Owner::Other`].
    pub fn app_name(self) -> Option<&'static str> {
        match self {
            Owner::SketchSmith => Some("SketchSmith"),
            Owner::SculptWerks => Some("SculptWerks"),
            Owner::Other => None,
        }
    }
}

/// Whose the `.glb` file at `path` is.
pub fn owner(path: &Path) -> Result<Owner, FileError> {
    let mut file = std::fs::File::open(path)?;
    let mut head = [0u8; 20];
    file.read_exact(&mut head)
        .map_err(|_| damaged("too short for a GLB file"))?;
    if u32_at(&head, 0) != MAGIC || u32_at(&head, 16) != CHUNK_JSON {
        return Err(damaged("not a GLB file"));
    }
    let len = u64::from(u32_at(&head, 12));
    let mut json = Vec::new();
    file.take(len).read_to_end(&mut json)?;
    if json.len() as u64 != len {
        return Err(damaged("the JSON chunk runs past the end of the file"));
    }
    owner_of_json(&json)
}

/// Whose a `.glb` file is, from its JSON chunk.
pub fn owner_of_json(json: &[u8]) -> Result<Owner, FileError> {
    let doc: Value =
        serde_json::from_slice(json).map_err(|e| damaged(format!("unreadable JSON ({e})")))?;
    Ok(owner_of_doc(&doc))
}

/// Whose a glTF document is, from its `extensionsUsed`.
pub fn owner_of_doc(doc: &Value) -> Owner {
    let used: Vec<&str> = doc["extensionsUsed"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(Value::as_str)
        .collect();
    if used.contains(&SCULPTWERKS) {
        Owner::SculptWerks
    } else if used.contains(&SKETCHSMITH) {
        Owner::SketchSmith
    } else {
        Owner::Other
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A `.glb` whose JSON chunk is `json` (padded to 4 bytes), no binary.
    fn glb(json: &str) -> Vec<u8> {
        let mut j = json.as_bytes().to_vec();
        while !j.len().is_multiple_of(4) {
            j.push(b' ');
        }
        let mut out = Vec::new();
        out.extend_from_slice(&MAGIC.to_le_bytes());
        out.extend_from_slice(&2u32.to_le_bytes());
        out.extend_from_slice(&((12 + 8 + j.len()) as u32).to_le_bytes());
        out.extend_from_slice(&(j.len() as u32).to_le_bytes());
        out.extend_from_slice(&CHUNK_JSON.to_le_bytes());
        out.extend_from_slice(&j);
        out
    }

    #[test]
    fn files_are_sorted_by_their_extension() {
        let d = std::env::temp_dir().join(format!("meshforge-owner-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let write = |name: &str, bytes: &[u8]| {
            let p = d.join(name);
            std::fs::write(&p, bytes).unwrap();
            p
        };
        let sketch = write(
            "sketch.glb",
            &glb(r#"{"asset":{"version":"2.0"},"extensionsUsed":["SKETCHSMITH_model"]}"#),
        );
        let sculpt = write(
            "sculpt.glb",
            &glb(r#"{"asset":{"version":"2.0"},"extensionsUsed":["KHR_x","SCULPTWERKS_model"]}"#),
        );
        let plain = write("plain.glb", &glb(r#"{"asset":{"version":"2.0"}}"#));
        let junk = write("junk.glb", b"not a glb at all, not at all");
        assert_eq!(owner(&sketch).unwrap(), Owner::SketchSmith);
        assert_eq!(owner(&sculpt).unwrap(), Owner::SculptWerks);
        assert_eq!(owner(&plain).unwrap(), Owner::Other);
        assert!(owner(&junk).is_err());
        assert_eq!(Owner::SketchSmith.app_name(), Some("SketchSmith"));
        assert_eq!(Owner::Other.app_name(), None);
        std::fs::remove_dir_all(&d).unwrap();
    }
}
