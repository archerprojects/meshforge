//! MeshForge — the suite's shared glTF extension | v1.0.0 | Thursday 31 December 2026
//!
//! `SUITE_shared` (SD-MF-021; the Manager's `SUITE_FORMAT.md` v1.0, §1–§5):
//! what SketchSmith, MeshForge and SculptWerks `.glb` files share.
//!
//! * **Root:** `version`, the material `profiles`, `default_profile`.
//!   Read, and written back as read: every profile, the default and any
//!   field this app does not know (§4, carry-through). A newer `version`
//!   is read for what is known and said ([`Suite::newer`]); the app asks
//!   before saving over it.
//! * **Each node (a part):** `profile`, its profile by number; a part
//!   with none takes `default_profile`. MeshForge merges a file's parts
//!   into one: parts sharing one profile give it to the merged part;
//!   different ones give none ([`Suite::mixed`], said on opening).
//!   MeshForge writes one node, carrying the part's profile.
//! * **Each mesh:** `locked_groups`, the names of the vertex groups locked
//!   (without the leading `_` of their attribute); written only when one
//!   is.
//!
//! Listed in `extensionsUsed` when written, never in `extensionsRequired`.

use serde_json::{Map, Value, json};

/// The extension's name.
pub const EXTENSION: &str = "SUITE_shared";
/// The version this app writes and knows.
pub const VERSION: u64 = 1;

/// A material profile (SUITE_FORMAT §2): every number may be blank.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Profile {
    /// Its name.
    pub name: String,
    /// The thickest wall, mm.
    pub max_wall_mm: Option<f64>,
    /// The thinnest wall, mm.
    pub min_wall_mm: Option<f64>,
    /// The least internal corner radius, mm.
    pub min_corner_radius_mm: Option<f64>,
    /// Linear shrinkage in XY, % of the printed size.
    pub shrinkage_xy_pct: Option<f64>,
    /// Linear shrinkage in Z, % of the printed size.
    pub shrinkage_z_pct: Option<f64>,
    /// The largest change of thickness, % of the thinner section beside it.
    pub max_thickness_variation_pct: Option<f64>,
    /// The fastest change of thickness or lattice density, % per mm.
    pub max_grading_rate_pct_per_mm: Option<f64>,
}

impl Profile {
    fn from_json(v: &Value) -> Profile {
        let n = |k: &str| v[k].as_f64();
        Profile {
            name: v["name"].as_str().unwrap_or_default().to_owned(),
            max_wall_mm: n("max_wall_mm"),
            min_wall_mm: n("min_wall_mm"),
            min_corner_radius_mm: n("min_corner_radius_mm"),
            shrinkage_xy_pct: n("shrinkage_xy_pct"),
            shrinkage_z_pct: n("shrinkage_z_pct"),
            max_thickness_variation_pct: n("max_thickness_variation_pct"),
            max_grading_rate_pct_per_mm: n("max_grading_rate_pct_per_mm"),
        }
    }
}

/// What a file carried of `SUITE_shared`, for the part MeshForge shows.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Suite {
    /// The root extension as read: written back as it is.
    pub root: Map<String, Value>,
    /// The part's profile, by number.
    pub part_profile: Option<usize>,
    /// The merged parts used different profiles, so the part has none.
    pub mixed: bool,
}

impl Suite {
    /// The root's `version` (1 when not given).
    pub fn version(&self) -> u64 {
        self.root
            .get("version")
            .and_then(Value::as_u64)
            .unwrap_or(VERSION)
    }

    /// Made by a newer version than this app knows.
    pub fn newer(&self) -> bool {
        self.version() > VERSION
    }

    /// Every profile, in order.
    pub fn profiles(&self) -> Vec<Profile> {
        self.root
            .get("profiles")
            .and_then(Value::as_array)
            .map(|a| a.iter().map(Profile::from_json).collect())
            .unwrap_or_default()
    }

    /// The part's profile, if it has one.
    pub fn part(&self) -> Option<Profile> {
        self.profiles().get(self.part_profile?).cloned()
    }

    /// The file's `SUITE_shared`, for the parts on `nodes` (the nodes
    /// with a mesh, as read); `None` when the file carries none.
    pub fn read(doc: &Value, nodes: &[usize]) -> Option<Suite> {
        let root = doc["extensions"][EXTENSION].as_object();
        let on_node = |n: usize| doc["nodes"][n]["extensions"][EXTENSION]["profile"].as_u64();
        let any_node = nodes.iter().any(|&n| on_node(n).is_some());
        if root.is_none() && !any_node {
            return None;
        }
        let root = root.cloned().unwrap_or_default();
        let default = root.get("default_profile").and_then(Value::as_u64);
        let mut used: Vec<Option<u64>> = nodes.iter().map(|&n| on_node(n).or(default)).collect();
        used.sort_unstable();
        used.dedup();
        let (part_profile, mixed) = match used.as_slice() {
            [] => (default, false),
            [one] => (*one, false),
            _ => (None, true),
        };
        Some(Suite {
            root,
            part_profile: part_profile.map(|p| p as usize),
            mixed,
        })
    }

    /// Writes the root and the one node's profile into `doc`, MeshForge's
    /// own (one node, node 0).
    fn write(&self, doc: &mut Value) {
        let mut root = self.root.clone();
        root.entry("version").or_insert(json!(VERSION));
        doc["extensions"][EXTENSION] = Value::Object(root);
        if let Some(p) = self.part_profile {
            doc["nodes"][0]["extensions"][EXTENSION] = json!({ "profile": p });
        }
    }
}

/// The names of the groups mesh `mesh` of `doc` locks.
pub fn locked_groups(doc: &Value, mesh: usize) -> Vec<String> {
    doc["meshes"][mesh]["extensions"][EXTENSION]["locked_groups"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|v| v.as_str().map(str::to_owned))
        .collect()
}

/// Writes `suite` (if any) and the `locked` group names (if any) into
/// MeshForge's one-node, one-mesh `doc`, listing the extension as used.
pub fn write(doc: &mut Value, suite: Option<&Suite>, locked: &[String]) {
    if let Some(s) = suite {
        s.write(doc);
    }
    if !locked.is_empty() {
        doc["meshes"][0]["extensions"][EXTENSION] = json!({ "locked_groups": locked });
    }
    if suite.is_some() || !locked.is_empty() {
        match doc["extensionsUsed"].as_array_mut() {
            Some(a) => {
                if !a.iter().any(|e| e == EXTENSION) {
                    a.push(json!(EXTENSION));
                }
            }
            None => doc["extensionsUsed"] = json!([EXTENSION]),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn doc(nodes: Value) -> Value {
        json!({
            "extensions": { "SUITE_shared": {
                "version": 1,
                "profiles": [
                    { "name": "Resin", "min_wall_mm": 1.5, "max_wall_mm": 6.0, "shrinkage_xy_pct": null },
                    { "name": "Clay", "min_wall_mm": 4.0 }
                ],
                "default_profile": 0,
                "future_field": { "kept": true }
            } },
            "nodes": nodes
        })
    }

    #[test]
    fn profiles_and_the_parts_profile() {
        let d = doc(
            json!([{ "mesh": 0 }, { "mesh": 1, "extensions": { "SUITE_shared": { "profile": 0 } } }]),
        );
        let s = Suite::read(&d, &[0, 1]).unwrap();
        // Both take Resin: one by default, one by name.
        assert_eq!((s.part_profile, s.mixed), (Some(0), false));
        let p = s.part().unwrap();
        assert_eq!(
            (p.name.as_str(), p.min_wall_mm, p.max_wall_mm),
            ("Resin", Some(1.5), Some(6.0))
        );
        assert_eq!(p.shrinkage_xy_pct, None, "null is blank");
        assert_eq!(s.profiles().len(), 2);
        // Different profiles: none, said.
        let d = doc(
            json!([{ "mesh": 0 }, { "mesh": 1, "extensions": { "SUITE_shared": { "profile": 1 } } }]),
        );
        let s = Suite::read(&d, &[0, 1]).unwrap();
        assert_eq!((s.part_profile, s.mixed), (None, true));
        // No extension anywhere: none.
        assert_eq!(
            Suite::read(&json!({ "nodes": [{ "mesh": 0 }] }), &[0]),
            None
        );
    }

    #[test]
    fn carried_through_with_unknown_fields_and_locks() {
        let s = Suite::read(&doc(json!([{ "mesh": 0 }])), &[0]).unwrap();
        let mut out = json!({ "nodes": [{ "mesh": 0 }], "meshes": [{}], "extensionsUsed": ["KHR_materials_unlit"] });
        write(&mut out, Some(&s), &["rim".to_owned()]);
        assert_eq!(
            out["extensions"]["SUITE_shared"]["future_field"]["kept"],
            true
        );
        assert_eq!(
            out["extensions"]["SUITE_shared"]["profiles"]
                .as_array()
                .unwrap()
                .len(),
            2
        );
        assert_eq!(out["nodes"][0]["extensions"]["SUITE_shared"]["profile"], 0);
        assert_eq!(locked_groups(&out, 0), ["rim"]);
        assert_eq!(
            out["extensionsUsed"],
            json!(["KHR_materials_unlit", "SUITE_shared"])
        );
        assert!(out.get("extensionsRequired").is_none());
        // Nothing to write: nothing written.
        let mut plain = json!({ "nodes": [{ "mesh": 0 }], "meshes": [{}] });
        write(&mut plain, None, &[]);
        assert!(plain.get("extensions").is_none() && plain.get("extensionsUsed").is_none());
        // A newer version is said.
        let mut newer = s.clone();
        newer.root.insert("version".into(), json!(2));
        assert!(newer.newer() && !s.newer());
    }
}
