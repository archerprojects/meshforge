//! MeshForge — glTF reading and writing | v1.0.0 | Thursday 31 December 2026
//!
//! glTF 2.0, as `.gltf` (JSON with its buffers in a `.bin` beside it or in
//! the file as base64) or `.glb` (JSON and buffer in one binary file).
//! glTF is in metres, Y up, by its specification: points turn to
//! millimetres, Z up, on reading, (x, y, z) → (1000x, −1000z, 1000y), and
//! back on writing.
//!
//! Read: every triangle primitive of every mesh in the default scene, each
//! placed by its node's transform (matrix, or translation, rotation and
//! scale) down the node tree, all into one mesh named after the file.
//! Indices of 8, 16 or 32 bits, or none. Materials, texture coordinates,
//! colours and textures are not kept, and are reported for the warning on
//! opening; lines and points are skipped. Compressed meshes (Draco,
//! meshopt) are refused with the reason. A file SketchSmith or SculptWerks
//! wrote (`SKETCHSMITH_model` or `SCULPTWERKS_model` in `extensionsUsed`)
//! is named as theirs, for the note on opening (SD-MF-001).
//!
//! Written: one mesh, one node, positions and 32-bit indices, the faces as
//! triangles.
//!
//! **`SUITE_shared`** (`suite.rs`, SD-MF-021): read (profiles, the merged
//! part's profile, each mesh's locked groups) and written back (the root
//! as read, the part's profile on the one node, the locked groups).
//!
//! **Vertex groups** go as Blender's glTF exporter writes custom point
//! values (Overwatch, Wednesday 4 November 2026): one attribute per group,
//! named `_` and the group's name, a weight per point, 0 for a point not in
//! the group. Blender's importer reads them as point attributes that
//! Convert Attribute turns into vertex groups; its exporter, with Export
//! Attributes on, writes them back from attributes (its names in capitals).
//! On reading, every `_` attribute of one float per point becomes a vertex
//! group, the points of weight above 0 in it, its name without the leading
//! underscores (Blender keeps the `_` on a group made by Convert Attribute,
//! so a name can gather more on each trip).

use std::path::Path;

use forge_geom::{DMat3, DMat4, DVec3};
use forge_mesh::raw::RawMesh;
use serde_json::{Value, json};

use crate::{FileError, Opened};

/// `.glb`'s magic: "glTF".
pub(crate) const MAGIC: u32 = 0x4654_6C67;
/// A `.glb` JSON chunk.
pub(crate) const CHUNK_JSON: u32 = 0x4E4F_534A;
/// A `.glb` binary chunk.
const CHUNK_BIN: u32 = 0x004E_4942;
/// A MeshForge crash-recovery chunk ("MFR1"): the full editable mesh
/// ([`RawMesh::to_recovery_bytes`]), carried past the standard chunks so any
/// glTF reader ignores it (F04). Only [`write_recovery_glb`] writes it.
const CHUNK_RAW: u32 = 0x3152_464D;
/// Millimetres per glTF metre.
const MM: f64 = 1000.0;

pub(crate) fn damaged(why: impl Into<String>) -> FileError {
    FileError::Damaged(why.into())
}

/// A `.glb`'s chunks, each borrowed from the file bytes: the JSON, the binary
/// buffer, and the MeshForge recovery chunk ([`CHUNK_RAW`], F04).
type GlbChunks<'a> = (&'a [u8], Option<&'a [u8]>, Option<&'a [u8]>);

/// Reads the glTF or GLB file `path`.
pub fn read_gltf(path: &Path) -> Result<Opened, FileError> {
    let bytes = std::fs::read(path)?;
    let name = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "Import".into());
    let dir = path.parent().unwrap_or(Path::new("."));
    let (json, glb_bin, raw) = if bytes.len() >= 12 && u32_at(&bytes, 0) == MAGIC {
        split_glb(&bytes)?
    } else {
        (bytes.as_slice(), None, None)
    };
    let doc: Value =
        serde_json::from_slice(json).map_err(|e| damaged(format!("unreadable JSON ({e})")))?;
    let buffers = load_buffers(&doc, dir, glb_bin)?;
    let mut opened = build(&doc, &buffers, name)?;
    // A MeshForge recovery snapshot carries the full editable scene in a
    // private chunk (F04). When present it supersedes the triangulated copy;
    // an ordinary glTF, or a snapshot from before 0.0.228, has none and opens
    // as the triangulated surface it always did.
    if let Some(raw) = raw
        && let Some(full) = RawMesh::from_recovery_bytes(raw)
    {
        opened.mesh = full;
    }
    Ok(opened)
}

pub(crate) fn u32_at(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]])
}

/// A `.glb`'s JSON chunk, binary chunk and (MeshForge recovery) raw chunk.
/// Unknown chunk types are skipped, as the GLB specification requires.
fn split_glb(bytes: &[u8]) -> Result<GlbChunks<'_>, FileError> {
    let mut at = 12;
    let (mut json, mut bin, mut raw) = (None, None, None);
    while at + 8 <= bytes.len() {
        let len = u32_at(bytes, at) as usize;
        let kind = u32_at(bytes, at + 4);
        let data = bytes
            .get(at + 8..at + 8 + len)
            .ok_or_else(|| damaged("a GLB chunk runs past the end of the file"))?;
        match kind {
            CHUNK_JSON => json = Some(data),
            CHUNK_BIN => bin = Some(data),
            CHUNK_RAW => raw = Some(data),
            _ => {}
        }
        at += 8 + len;
    }
    Ok((json.ok_or_else(|| damaged("no JSON chunk"))?, bin, raw))
}

/// Every buffer's bytes: the GLB chunk, a base64 data URI, or a file beside.
fn load_buffers(
    doc: &Value,
    dir: &Path,
    glb_bin: Option<&[u8]>,
) -> Result<Vec<Vec<u8>>, FileError> {
    let mut out = Vec::new();
    for (i, buffer) in doc["buffers"].as_array().into_iter().flatten().enumerate() {
        let bytes = match buffer["uri"].as_str() {
            None if i == 0 => glb_bin
                .ok_or_else(|| damaged("the buffer has no data"))?
                .to_vec(),
            None => return Err(damaged("a buffer has no data")),
            Some(uri) if uri.starts_with("data:") => {
                let data = uri
                    .split_once(";base64,")
                    .ok_or_else(|| damaged("a data URI is not base64"))?
                    .1;
                base64(data).ok_or_else(|| damaged("a data URI is not valid base64"))?
            }
            Some(uri) => std::fs::read(dir.join(percent_decode(uri)))?,
        };
        out.push(bytes);
    }
    Ok(out)
}

/// Decodes standard base64, `=` padding optional.
fn base64(text: &str) -> Option<Vec<u8>> {
    let value = |c: u8| match c {
        b'A'..=b'Z' => Some(c - b'A'),
        b'a'..=b'z' => Some(c - b'a' + 26),
        b'0'..=b'9' => Some(c - b'0' + 52),
        b'+' => Some(62),
        b'/' => Some(63),
        _ => None,
    };
    let mut out = Vec::with_capacity(text.len() * 3 / 4);
    let (mut acc, mut bits) = (0u32, 0);
    for c in text
        .bytes()
        .filter(|c| !c.is_ascii_whitespace() && *c != b'=')
    {
        acc = (acc << 6) | u32::from(value(c)?);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            out.push((acc >> bits) as u8);
        }
    }
    Some(out)
}

/// A URI's `%XX` escapes decoded.
pub(crate) fn percent_decode(uri: &str) -> String {
    let b = uri.as_bytes();
    let mut out = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%'
            && let Some(v) = uri
                .get(i + 1..i + 3)
                .and_then(|h| u8::from_str_radix(h, 16).ok())
        {
            out.push(v);
            i += 3;
            continue;
        }
        out.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// Accessor `index`'s raw bytes: (bytes, element count, stride, component
/// type, components per element).
fn accessor<'a>(
    doc: &Value,
    buffers: &'a [Vec<u8>],
    index: u64,
) -> Result<(&'a [u8], usize, usize, u64, usize), FileError> {
    let a = &doc["accessors"][index as usize];
    if a.get("sparse").is_some() {
        return Err(damaged("sparse accessors are not read"));
    }
    let count = a["count"]
        .as_u64()
        .ok_or_else(|| damaged("an accessor has no count"))? as usize;
    let ctype = a["componentType"].as_u64().unwrap_or(0);
    let comps = match a["type"].as_str() {
        Some("SCALAR") => 1,
        Some("VEC2") => 2,
        Some("VEC3") => 3,
        Some("VEC4") => 4,
        _ => return Err(damaged("an accessor of an unknown type")),
    };
    let size = match ctype {
        5120 | 5121 => 1,
        5122 | 5123 => 2,
        5125 | 5126 => 4,
        _ => return Err(damaged("an accessor of an unknown component type")),
    };
    let view = &doc["bufferViews"][a["bufferView"]
        .as_u64()
        .ok_or_else(|| damaged("an accessor has no buffer view"))?
        as usize];
    let buffer = buffers
        .get(view["buffer"].as_u64().unwrap_or(0) as usize)
        .ok_or_else(|| damaged("a buffer view names no buffer"))?;
    let start = view["byteOffset"].as_u64().unwrap_or(0) as usize
        + a["byteOffset"].as_u64().unwrap_or(0) as usize;
    let stride = view["byteStride"]
        .as_u64()
        .map_or(size * comps, |s| s as usize);
    let end = if count == 0 {
        start
    } else {
        start + stride * (count - 1) + size * comps
    };
    let bytes = buffer
        .get(start..end)
        .ok_or_else(|| damaged("an accessor runs past its buffer"))?;
    Ok((bytes, count, stride, ctype, comps))
}

/// A node's own transform.
fn local(node: &Value) -> DMat4 {
    if let Some(m) = node["matrix"].as_array().filter(|m| m.len() == 16) {
        let c: Vec<f64> = m.iter().map(|v| v.as_f64().unwrap_or(0.0)).collect();
        return DMat4::from_cols_slice(&c);
    }
    let v = |key: &str, n: usize, d: f64| -> Vec<f64> {
        let a = node[key].as_array();
        (0..n)
            .map(|i| {
                a.and_then(|a| a.get(i))
                    .and_then(Value::as_f64)
                    .unwrap_or(d)
            })
            .collect()
    };
    let t = v("translation", 3, 0.0);
    let s = v("scale", 3, 1.0);
    let mut q = v("rotation", 4, 0.0);
    if node["rotation"].is_null() {
        q[3] = 1.0;
    }
    let (x, y, z, w) = (q[0], q[1], q[2], q[3]);
    let r = DMat3::from_cols(
        DVec3::new(
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y + w * z),
            2.0 * (x * z - w * y),
        ),
        DVec3::new(
            2.0 * (x * y - w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z + w * x),
        ),
        DVec3::new(
            2.0 * (x * z + w * y),
            2.0 * (y * z - w * x),
            1.0 - 2.0 * (x * x + y * y),
        ),
    );
    DMat4::from_translation(DVec3::new(t[0], t[1], t[2]))
        * DMat4::from_mat3(r)
        * DMat4::from_scale(DVec3::new(s[0], s[1], s[2]))
}

/// The mesh of every node reached from the default scene.
fn build(doc: &Value, buffers: &[Vec<u8>], name: String) -> Result<Opened, FileError> {
    for ext in doc["extensionsRequired"].as_array().into_iter().flatten() {
        if let Some(e) = ext
            .as_str()
            .filter(|e| e.contains("draco") || e.contains("meshopt"))
        {
            return Err(damaged(format!("compressed meshes ({e}) are not read")));
        }
    }
    let mut mesh = RawMesh::new(name);
    let mut dropped = Vec::new();
    // Each `_` attribute's name and weights, point by point as read.
    let mut weights: Vec<(String, Vec<f32>)> = Vec::new();
    if doc["materials"].as_array().is_some_and(|m| !m.is_empty()) {
        dropped.push("materials");
    }
    if doc["textures"].as_array().is_some_and(|t| !t.is_empty()) {
        dropped.push("textures");
    }
    // The nodes to start from: the default scene's, or every root.
    let scene = doc["scene"].as_u64().unwrap_or(0) as usize;
    let mut stack: Vec<(u64, DMat4)> = match doc["scenes"][scene]["nodes"].as_array() {
        Some(roots) => roots
            .iter()
            .filter_map(Value::as_u64)
            .map(|n| (n, DMat4::IDENTITY))
            .collect(),
        None => (0..doc["nodes"].as_array().map_or(0, Vec::len) as u64)
            .map(|n| (n, DMat4::IDENTITY))
            .collect(),
    };
    let mut visited = 0usize;
    // The nodes with a mesh, and the groups each of their meshes locks.
    let mut mesh_nodes: Vec<usize> = Vec::new();
    let mut locked: Vec<String> = Vec::new();
    while let Some((n, parent)) = stack.pop() {
        visited += 1;
        if visited > 1_000_000 {
            return Err(damaged("the node tree loops"));
        }
        let node = &doc["nodes"][n as usize];
        let world = parent * local(node);
        for child in node["children"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_u64)
        {
            stack.push((child, world));
        }
        let Some(m) = node["mesh"].as_u64() else {
            continue;
        };
        mesh_nodes.push(n as usize);
        locked.extend(crate::suite::locked_groups(doc, m as usize));
        for prim in doc["meshes"][m as usize]["primitives"]
            .as_array()
            .into_iter()
            .flatten()
        {
            if prim["mode"].as_u64().unwrap_or(4) != 4 {
                continue;
            }
            let attrs = &prim["attributes"];
            if attrs.get("TEXCOORD_0").is_some() && !dropped.contains(&"UVs") {
                dropped.push("UVs");
            }
            if attrs.get("COLOR_0").is_some() && !dropped.contains(&"colours") {
                dropped.push("colours");
            }
            let Some(pos) = attrs["POSITION"].as_u64() else {
                continue;
            };
            let (bytes, count, stride, ctype, comps) = accessor(doc, buffers, pos)?;
            read_weights(
                doc,
                buffers,
                attrs,
                mesh.vertex_count(),
                count,
                &mut weights,
            )?;
            if ctype != 5126 || comps != 3 {
                return Err(damaged("positions are not three floats"));
            }
            let base = mesh.vertex_count() as u32;
            let f = |i: usize| {
                f64::from(f32::from_le_bytes([
                    bytes[i],
                    bytes[i + 1],
                    bytes[i + 2],
                    bytes[i + 3],
                ]))
            };
            for i in 0..count {
                let at = i * stride;
                let p = world.transform_point3(DVec3::new(f(at), f(at + 4), f(at + 8)));
                mesh.add_vertex([(p.x * MM) as f32, (-p.z * MM) as f32, (p.y * MM) as f32]);
            }
            let indices: Vec<u32> = match prim["indices"].as_u64() {
                None => (0..count as u32).collect(),
                Some(ix) => {
                    let (b, n, s, t, _) = accessor(doc, buffers, ix)?;
                    (0..n)
                        .map(|i| {
                            let at = i * s;
                            match t {
                                5121 => u32::from(b[at]),
                                5123 => u32::from(u16::from_le_bytes([b[at], b[at + 1]])),
                                _ => u32_at(b, at),
                            }
                        })
                        .collect()
                }
            };
            for t in indices.as_chunks::<3>().0 {
                if t.iter().any(|&i| i as usize >= count) {
                    return Err(damaged("a triangle names a point the mesh does not have"));
                }
                mesh.add_face(&[base + t[0], base + t[1], base + t[2]]);
            }
        }
    }
    if mesh.face_count() == 0 {
        return Err(damaged("no triangles found"));
    }
    let points = mesh.vertex_count();
    for (name, mut w) in weights {
        w.resize(points, 0.0);
        let g = mesh.insert_vertex_group(usize::MAX, name);
        for (p, &w) in w.iter().enumerate() {
            if w > 0.0 {
                mesh.set_weight(g, p, Some(w));
            }
        }
    }
    // Locks (SUITE_shared): a group named in any mesh's list.
    for g in 0..mesh.vertex_groups().len() {
        if locked.contains(&mesh.vertex_groups()[g].name) {
            mesh.set_vertex_group_locked(g, true);
        }
    }
    // The owner check (`owner.rs`, from SculptWerks; SD-MF-010).
    let made_by = crate::owner::owner_of_doc(doc).app_name();
    Ok(Opened {
        mesh,
        dropped,
        blend: None,
        made_by,
        suite: crate::suite::Suite::read(doc, &mesh_nodes),
    })
}

/// Adds the `_` attributes of one primitive (its `count` points following
/// the `base` read before) to `weights`, a list of each name's weights.
fn read_weights(
    doc: &Value,
    buffers: &[Vec<u8>],
    attrs: &Value,
    base: usize,
    count: usize,
    weights: &mut Vec<(String, Vec<f32>)>,
) -> Result<(), FileError> {
    let Some(attrs) = attrs.as_object() else {
        return Ok(());
    };
    // In the order written (by accessor), not the JSON's sorted keys.
    let mut found: Vec<(u64, &str)> = attrs
        .iter()
        .filter_map(|(key, index)| {
            let name = key.strip_prefix('_')?.trim_start_matches('_');
            Some((index.as_u64()?, name))
        })
        .collect();
    found.sort_unstable();
    for (index, name) in found {
        let (bytes, n, stride, ctype, comps) = accessor(doc, buffers, index)?;
        if ctype != 5126 || comps != 1 || n != count {
            continue;
        }
        let i = match weights.iter().position(|(n, _)| n == name) {
            Some(i) => i,
            None => {
                weights.push((name.to_owned(), Vec::new()));
                weights.len() - 1
            }
        };
        let w = &mut weights[i].1;
        w.resize(base, 0.0);
        w.extend((0..n).map(|k| {
            let at = k * stride;
            f32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
                .clamp(0.0, 1.0)
        }));
    }
    Ok(())
}

/// `mesh`'s JSON (its buffer named `uri`, or in the GLB with `None`) and
/// its binary buffer: positions in metres, Y up, then 32-bit indices.
fn encode(
    mesh: &RawMesh,
    uri: Option<&str>,
    suite: Option<&crate::suite::Suite>,
) -> Result<(String, Vec<u8>), FileError> {
    let tris = mesh.triangles();
    let n = mesh.vertex_count();
    let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
    let mut bin = Vec::with_capacity(n * 12 + tris.len() * 4);
    for p in mesh.positions() {
        let q = [p[0] / MM as f32, p[2] / MM as f32, -p[1] / MM as f32];
        for k in 0..3 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
            bin.extend_from_slice(&q[k].to_le_bytes());
        }
    }
    let positions_len = bin.len();
    for i in &tris {
        bin.extend_from_slice(&i.to_le_bytes());
    }
    let indices_len = bin.len() - positions_len;
    // Each vertex group's weights, a float per point, after the indices.
    let groups = mesh.vertex_groups();
    for g in groups {
        for p in 0..n {
            bin.extend_from_slice(&g.weight(p).unwrap_or(0.0).to_le_bytes());
        }
    }
    u32::try_from(bin.len()).map_err(|_| FileError::TooLarge)?;
    let mut buffer = json!({ "byteLength": bin.len() });
    if let Some(uri) = uri {
        buffer["uri"] = json!(uri);
    }
    let doc = json!({
        "asset": { "version": "2.0", "generator": "MeshForge" },
        "scene": 0,
        "scenes": [{ "nodes": [0] }],
        "nodes": [{ "mesh": 0, "name": mesh.name }],
        "meshes": [{ "name": mesh.name, "primitives": [{ "attributes": { "POSITION": 0 }, "indices": 1, "mode": 4 }] }],
        "accessors": [
            { "bufferView": 0, "componentType": 5126, "count": n, "type": "VEC3", "min": lo, "max": hi },
            { "bufferView": 1, "componentType": 5125, "count": tris.len(), "type": "SCALAR" }
        ],
        "bufferViews": [
            { "buffer": 0, "byteOffset": 0, "byteLength": positions_len, "target": 34962 },
            { "buffer": 0, "byteOffset": positions_len, "byteLength": indices_len, "target": 34963 }
        ],
        "buffers": [buffer]
    });
    let mut doc = doc;
    for (i, g) in groups.iter().enumerate() {
        let view = 2 + i;
        let offset = positions_len + indices_len + i * n * 4;
        if let Some(views) = doc["bufferViews"].as_array_mut() {
            views.push(
                json!({ "buffer": 0, "byteOffset": offset, "byteLength": n * 4, "target": 34962 }),
            );
        }
        if let Some(accessors) = doc["accessors"].as_array_mut() {
            accessors.push(
                json!({ "bufferView": view, "componentType": 5126, "count": n, "type": "SCALAR" }),
            );
        }
        doc["meshes"][0]["primitives"][0]["attributes"][format!("_{}", g.name)] = json!(view);
    }
    let locked: Vec<String> = mesh
        .vertex_groups()
        .iter()
        .filter(|g| g.locked)
        .map(|g| g.name.clone())
        .collect();
    crate::suite::write(&mut doc, suite, &locked);
    let text = serde_json::to_string(&doc).map_err(|e| damaged(e.to_string()))?;
    Ok((text, bin))
}

/// `mesh` as a `.gltf` JSON text and its `.bin`, named `bin_name`.
pub fn write_gltf(
    mesh: &RawMesh,
    bin_name: &str,
    suite: Option<&crate::suite::Suite>,
) -> Result<(String, Vec<u8>), FileError> {
    encode(mesh, Some(bin_name), suite)
}

/// `mesh` as one `.glb` file.
pub fn write_glb(
    mesh: &RawMesh,
    suite: Option<&crate::suite::Suite>,
) -> Result<Vec<u8>, FileError> {
    let (json, mut bin) = encode(mesh, None, suite)?;
    let mut json = json.into_bytes();
    while json.len() % 4 != 0 {
        json.push(b' ');
    }
    while bin.len() % 4 != 0 {
        bin.push(0);
    }
    let total = 12 + 8 + json.len() + 8 + bin.len();
    let total = u32::try_from(total).map_err(|_| FileError::TooLarge)?;
    let mut out = Vec::with_capacity(total as usize);
    out.extend_from_slice(&MAGIC.to_le_bytes());
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&total.to_le_bytes());
    out.extend_from_slice(&(json.len() as u32).to_le_bytes());
    out.extend_from_slice(&CHUNK_JSON.to_le_bytes());
    out.extend_from_slice(&json);
    out.extend_from_slice(&(bin.len() as u32).to_le_bytes());
    out.extend_from_slice(&CHUNK_BIN.to_le_bytes());
    out.extend_from_slice(&bin);
    Ok(out)
}

/// A crash-recovery snapshot (F04): a standard, viewable GLB of the current
/// surface, plus a private chunk that carries the full editable mesh
/// ([`RawMesh::to_recovery_bytes`]) — native faces, the object partition,
/// visibility, locks, selection and groups. Any glTF viewer, and a MeshForge
/// from before 0.0.228, read only the GLB and ignore the extra chunk; this
/// MeshForge restores the editable scene, not just a triangulated surface.
pub fn write_recovery_glb(
    mesh: &RawMesh,
    suite: Option<&crate::suite::Suite>,
) -> Result<Vec<u8>, FileError> {
    let viewable = mesh.compacted();
    let mut out = write_glb(&viewable, suite)?;
    append_chunk(&mut out, CHUNK_RAW, &mesh.to_recovery_bytes())?;
    Ok(out)
}

/// Appends a GLB chunk of type `kind` carrying `data` (zero-padded to four
/// bytes, as GLB requires), and updates the 12-byte header's total length.
fn append_chunk(glb: &mut Vec<u8>, kind: u32, data: &[u8]) -> Result<(), FileError> {
    let mut padded = data.to_vec();
    while !padded.len().is_multiple_of(4) {
        padded.push(0);
    }
    let total = u32::try_from(glb.len() + 8 + padded.len()).map_err(|_| FileError::TooLarge)?;
    glb.extend_from_slice(&(padded.len() as u32).to_le_bytes());
    glb.extend_from_slice(&kind.to_le_bytes());
    glb.extend_from_slice(&padded);
    glb[8..12].copy_from_slice(&total.to_le_bytes());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base64_and_escapes_decode() {
        assert_eq!(base64("TWFu").unwrap(), b"Man");
        assert_eq!(base64("TWE=").unwrap(), b"Ma");
        assert!(base64("T*E").is_none());
        assert_eq!(percent_decode("my%20part.bin"), "my part.bin");
    }

    #[test]
    fn node_transforms_place_the_mesh() {
        // One triangle, base64 inline, under a node moved 1 m along glTF X
        // and scaled 2.
        let mut bin = Vec::new();
        for c in [0.0f32, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] {
            bin.extend_from_slice(&c.to_le_bytes());
        }
        let b64: String = {
            const T: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
            bin.chunks(3)
                .flat_map(|c| {
                    let n = (u32::from(c[0]) << 16) | (u32::from(c[1]) << 8) | u32::from(c[2]);
                    (0..4).map(move |i| T[(n >> (18 - 6 * i) & 63) as usize] as char)
                })
                .collect()
        };
        let doc = json!({
            "scenes": [{ "nodes": [0] }],
            "nodes": [{ "children": [1], "translation": [1.0, 0.0, 0.0] }, { "mesh": 0, "scale": [2.0, 2.0, 2.0] }],
            "meshes": [{ "primitives": [{ "attributes": { "POSITION": 0 } }] }],
            "accessors": [{ "bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3" }],
            "bufferViews": [{ "buffer": 0, "byteLength": 36 }],
            "buffers": [{ "byteLength": 36, "uri": format!("data:application/octet-stream;base64,{b64}") }],
            "materials": [{}]
        });
        let buffers = load_buffers(&doc, Path::new("."), None).unwrap();
        let o = build(&doc, &buffers, "t".into()).unwrap();
        assert_eq!(o.mesh.face_count(), 1);
        // glTF (3, 0, 0) m → (3000, 0, 0) mm; glTF (1, 2, 0) → (1000, 0, 2000).
        assert_eq!(o.mesh.positions()[1], [3000.0, 0.0, 0.0]);
        assert_eq!(o.mesh.positions()[2], [1000.0, 0.0, 2000.0]);
        assert_eq!(o.dropped, ["materials"]);
        assert_eq!(o.made_by, None);
        // The same file, written by SketchSmith or SculptWerks.
        for (ext, app) in [
            ("SKETCHSMITH_model", "SketchSmith"),
            ("SCULPTWERKS_model", "SculptWerks"),
        ] {
            let mut d = doc.clone();
            d["extensionsUsed"] = json!(["KHR_materials_unlit", ext]);
            let o = build(&d, &buffers, "t".into()).unwrap();
            assert_eq!(o.made_by, Some(app));
            assert_eq!(o.mesh.face_count(), 1);
        }
    }

    #[test]
    fn compressed_files_are_refused() {
        let doc = json!({ "extensionsRequired": ["KHR_draco_mesh_compression"] });
        assert!(build(&doc, &[], "t".into()).is_err());
    }

    #[test]
    fn vertex_groups_go_round_as_point_values() {
        let mut m = forge_mesh::test_meshes::quad_box(10.0);
        let seat = m.insert_vertex_group(9, "valve seat".into());
        let tubes = m.insert_vertex_group(9, "inner tubes".into());
        m.set_weight(seat, 0, Some(0.25));
        m.set_weight(seat, 4, Some(1.0));
        m.set_weight(tubes, 4, Some(0.75));
        let path =
            std::env::temp_dir().join(format!("meshforge-groups-{}.glb", std::process::id()));
        // SUITE_shared through GLB (SD-MF-021): a lock, the profiles with a
        // field MeshForge does not know, the part's profile.
        m.set_vertex_group_locked(tubes, true);
        let mut root = serde_json::Map::new();
        root.insert("version".into(), json!(1));
        root.insert(
            "profiles".into(),
            json!([{ "name": "Resin", "min_wall_mm": 1.5 }, { "name": "Clay" }]),
        );
        root.insert("default_profile".into(), json!(0));
        root.insert("future_field".into(), json!(7));
        let suite = crate::suite::Suite {
            root,
            part_profile: Some(1),
            mixed: false,
        };
        std::fs::write(&path, write_glb(&m, Some(&suite)).unwrap()).unwrap();
        let opened = read_gltf(&path).unwrap();
        std::fs::remove_file(&path).unwrap();
        assert_eq!(opened.suite.as_ref(), Some(&suite), "carried through whole");
        let back = opened.mesh;
        assert!(back.vertex_groups()[1].locked && !back.vertex_groups()[0].locked);
        let names: Vec<&str> = back
            .vertex_groups()
            .iter()
            .map(|g| g.name.as_str())
            .collect();
        assert_eq!(names, ["valve seat", "inner tubes"]);
        for g in 0..2 {
            for p in 0..8 {
                assert_eq!(
                    back.vertex_groups()[g].weight(p),
                    m.vertex_groups()[g].weight(p)
                );
            }
        }
        // Without groups, no `_` attribute.
        let plain = encode(&forge_mesh::test_meshes::quad_box(1.0), None, None)
            .unwrap()
            .0;
        assert!(!plain.contains("\"_"));
    }

    #[test]
    fn recovery_glb_restores_native_faces_and_objects() {
        // A plain GLB triangulates and flattens to one object; a recovery GLB
        // keeps the quads and the object partition (F04). A reader that does
        // not know the private chunk still opens the triangulated surface.
        let mut m = forge_mesh::test_meshes::quad_box(10.0);
        m.insert_object(1, "lid".into());
        m.set_active_object(1);
        m.add_face(&[0, 1, 2, 3]);
        m.set_active_object(0);
        let dir = std::env::temp_dir();
        let plain_path = dir.join(format!("mf-plain-{}.glb", std::process::id()));
        let rec_path = dir.join(format!("mf-rec-{}.glb", std::process::id()));
        std::fs::write(&plain_path, write_glb(&m, None).unwrap()).unwrap();
        std::fs::write(&rec_path, write_recovery_glb(&m, None).unwrap()).unwrap();
        let plain = read_gltf(&plain_path).unwrap().mesh;
        let rec = read_gltf(&rec_path).unwrap().mesh;
        std::fs::remove_file(&plain_path).unwrap();
        std::fs::remove_file(&rec_path).unwrap();
        assert!(
            (0..plain.face_count()).all(|f| plain.face(f).len() == 3),
            "a plain GLB is all triangles"
        );
        assert_eq!(rec.face_count(), m.face_count(), "every native face kept");
        assert!(
            (0..rec.face_count()).any(|f| rec.face(f).len() == 4),
            "a quad survived recovery"
        );
        assert_eq!(rec.object_count(), 2);
        assert_eq!(rec.object_name(1), "lid");
        assert_eq!(rec, m, "the editable scene is restored whole");
    }
}
