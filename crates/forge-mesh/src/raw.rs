//! MeshForge — raw layer | v1.0.0 | Thursday 31 December 2026
//!
//! The raw layer at its smallest: an indexed face set in flat arrays, taking
//! any input as it arrives (triangles, quads and n-gons; duplicates and
//! broken topology are kept, not checked). Positions are `f32` in
//! millimetres (production notes §2 items 8 and 9).
//!
//! Faces are stored as one index array with a start offset per face, so a
//! face of any size costs its indices plus one offset, and nothing is kept
//! per element in a map.
//!
//! [`RawMesh::coincident_groups`] numbers the places points sit at, so
//! points at exactly the same place (as an STL stores its triangles) can be
//! treated as one where that is wanted: by the Inspector's checks and the
//! canvas's smooth shading. The mesh itself is not changed.
//!
//! **Editing** never reshuffles the arrays, so an undo step costs in
//! proportion to the edit (production notes §4.3; `history.rs`): a face is
//! only marked removed ([`RawMesh::set_removed`]), new faces and points go
//! on the end, and points are moved in place. Removed faces are skipped by
//! [`RawMesh::triangles`] and [`RawMesh::live_face_count`]; readers that
//! walk faces by index take [`RawMesh::compacted`], a packed copy with no
//! removed faces and no unused points, as Save and Export do.
//!
//! **Selection** is one flag per face, kept beside the removed flags
//! ([`RawMesh::is_selected`]); a new face starts unselected, and the packed
//! copy keeps each live face's flag. Changing it is an edit like any other
//! (`history.rs`), so it undoes in one step. Points and edges are selected
//! too, as Blender's are (Overwatch, Tuesday 10 November 2026): a flag per
//! point ([`RawMesh::is_point_selected`]) and a set of the selected edges,
//! each by its two points, lower first ([`RawMesh::is_edge_selected`]).
//! `selection.rs` keeps the three in step.
//!
//! **Vertex groups**, as Blender's (Overwatch, Wednesday 4 November 2026):
//! named groups of points, each point in a group with a weight from 0 to 1,
//! and a point may be in several groups ([`RawMesh::vertex_groups`]). Each
//! group keeps a weight per point, [`NOT_IN`] where the point is not in it,
//! so a group costs four bytes a point. A new point starts in none;
//! `history.rs` works out the weights of points an edit adds.
//!
//! **Objects** (§2 item 26) are a partition of the faces: an object id per
//! face ([`RawMesh::object_of`]), a name per object and one active object.
//! A new face joins the active object. Changing the partition is an edit
//! (`history.rs`), so Combine and Separate undo in one step. An object with
//! no name of its own shows the mesh's ([`RawMesh::object_label`]).

use std::collections::HashSet;

/// An edge's key: its two points, lower first.
pub fn edge_key(a: u32, b: u32) -> [u32; 2] {
    if a < b { [a, b] } else { [b, a] }
}

/// A point's weight in a group it is not in.
pub const NOT_IN: f32 = -1.0;

/// One vertex group: its name and a weight per point, [`NOT_IN`] where the
/// point is not in it.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct VertexGroup {
    /// The group's name.
    pub name: String,
    /// One weight per point of the mesh.
    pub weights: Vec<f32>,
    /// Its weights locked, as Blender's `lock_weight`: Assign, Remove,
    /// Clear Active Group and Remove from All Groups refuse while it is
    /// the active group.
    pub locked: bool,
}

impl VertexGroup {
    /// Point `p`'s weight, if it is in the group.
    pub fn weight(&self, p: usize) -> Option<f32> {
        self.weights.get(p).copied().filter(|&w| w >= 0.0)
    }
}

/// A surface point in the original face fan. Removing unrelated faces
/// changes display triangle numbers but leaves these coordinates stable.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GuidePoint {
    /// Raw face index.
    pub face: u32,
    /// Zero-based triangle in this face.
    pub fan: u32,
    /// Barycentric shares of the triangle corners.
    pub weights: [f64; 3],
}

/// A session-only flow guide, independent of mesh geometry and selection.
#[derive(Debug, Clone, PartialEq)]
pub struct Guide {
    /// Ordered anchors, without a duplicate endpoint.
    pub points: Vec<GuidePoint>,
    /// Connect the last anchor back to the first.
    pub closed: bool,
    /// Future field influence distance in millimetres.
    pub reach: f64,
}

/// Session-only displacement of a predicted singularity on a surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PolePin {
    /// Original vertex of the field singularity.
    pub source: u32,
    /// Required destination vertex.
    pub target: u32,
    /// Positive quarter-turn for three edges, negative for five.
    pub positive: bool,
}

/// Ordered session constraints. A cancellation replays after any moves
/// that placed the two poles, even when neither endpoint stays pinned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PoleAction {
    /// Move a single pole onto an empty vertex.
    Move(PolePin),
    /// Remove an opposite pair at these exact endpoints.
    Cancel(PolePin),
}

impl PoleAction {
    /// The two vertices and the sign at the starting vertex.
    pub fn endpoints(self) -> PolePin {
        match self {
            Self::Move(p) | Self::Cancel(p) => p,
        }
    }
}

/// An indexed face set: the raw layer of one object.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct RawMesh {
    /// The object's name, as shown in the Objects box.
    pub name: String,
    positions: Vec<[f32; 3]>,
    point_normals: Vec<[f32; 3]>,
    /// `face_start[f]..face_start[f + 1]` are face `f`'s entries in
    /// `face_index`; one more entry than there are faces.
    face_start: Vec<u32>,
    face_index: Vec<u32>,
    /// Faces marked removed by an edit, by index.
    removed: Vec<bool>,
    /// Session visibility, independent of removal and object visibility.
    hidden: Vec<bool>,
    /// Faces selected, by index.
    selected: Vec<bool>,
    /// Points selected, by index.
    point_selected: Vec<bool>,
    /// Edges selected, by their points, lower first.
    edge_selected: HashSet<[u32; 2]>,
    feature_tags: HashSet<[u32; 2]>,
    pub(crate) pole_actions: Vec<PoleAction>,
    pub(crate) guides: Vec<Guide>,
    // Session-only density. Allocate on first paint, neutral at 0.5.
    density: Vec<f32>,
    /// The vertex groups, in order.
    groups: Vec<VertexGroup>,
    /// The object each face belongs to, by index.
    object_of: Vec<u32>,
    /// Each object's name ("" shows the mesh's name).
    object_names: Vec<String>,
    /// The active object.
    active_object: u32,
    /// Each object shown; a hidden one is not drawn.
    object_visible: Vec<bool>,
    /// Each object locked; a locked one can't be made active or changed.
    object_locked: Vec<bool>,
}

impl RawMesh {
    /// An empty mesh called `name`.
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            positions: Vec::new(),
            point_normals: Vec::new(),
            face_start: vec![0],
            face_index: Vec::new(),
            removed: Vec::new(),
            hidden: Vec::new(),
            selected: Vec::new(),
            point_selected: Vec::new(),
            edge_selected: HashSet::new(),
            feature_tags: HashSet::new(),
            pole_actions: Vec::new(),
            guides: Vec::new(),
            density: Vec::new(),
            groups: Vec::new(),
            object_of: Vec::new(),
            object_names: vec![String::new()],
            active_object: 0,
            object_visible: vec![true],
            object_locked: vec![false],
        }
    }

    /// An empty mesh with room for `vertices` points and `faces` faces of
    /// `corners` corners each.
    pub fn with_capacity(
        name: impl Into<String>,
        vertices: usize,
        faces: usize,
        corners: usize,
    ) -> Self {
        let mut mesh = Self::new(name);
        mesh.positions.reserve(vertices);
        mesh.point_selected.reserve(vertices);
        mesh.face_start.reserve(faces);
        mesh.object_of.reserve(faces);
        mesh.face_index.reserve(faces * corners);
        mesh
    }

    /// Adds a point; returns its index.
    pub fn add_vertex(&mut self, p: [f32; 3]) -> u32 {
        self.point_normals.clear();
        self.positions.push(p);
        self.point_selected.push(false);
        if !self.density.is_empty() {
            self.density.push(0.5);
        }
        for g in &mut self.groups {
            g.weights.push(NOT_IN);
        }
        (self.positions.len() - 1) as u32
    }

    /// Copy a point into a working mesh with its session sizing value.
    /// Neutral points require no separate storage on an unpainted mesh.
    pub fn add_vertex_with_density(&mut self, p: [f32; 3], density: f32) -> u32 {
        let v = self.add_vertex(p);
        if density.is_finite() && density != 0.5 {
            self.set_density(v, density);
        }
        v
    }

    /// Adds a face through `corners`, in order. A face needs at least three
    /// corners, each an existing point; otherwise nothing is added and
    /// `false` is returned.
    pub fn add_face(&mut self, corners: &[u32]) -> bool {
        let count = self.positions.len() as u32;
        if corners.len() < 3 || corners.iter().any(|&c| c >= count) {
            return false;
        }
        self.point_normals.clear();
        self.face_index.extend_from_slice(corners);
        self.face_start.push(self.face_index.len() as u32);
        self.removed.push(false);
        self.hidden.push(false);
        self.selected.push(false);
        self.object_of.push(self.active_object);
        true
    }

    /// The object face `f` belongs to.
    pub fn object_of(&self, f: usize) -> u32 {
        self.object_of.get(f).copied().unwrap_or(0)
    }

    /// Puts face `f` in object `o`.
    pub fn set_object_of(&mut self, f: usize, o: u32) {
        if let Some(slot) = self.object_of.get_mut(f) {
            *slot = o;
        }
    }

    /// The number of objects (at least one once a face is added).
    pub fn object_count(&self) -> usize {
        self.object_names.len().max(1)
    }

    /// Object `o`'s own name ("" when it shows the mesh's).
    pub fn object_name(&self, o: u32) -> &str {
        self.object_names.get(o as usize).map_or("", String::as_str)
    }

    /// Object `o`'s name as shown: its own, else the mesh's, else "Object".
    pub fn object_label(&self, o: u32) -> String {
        let own = self.object_name(o);
        if !own.is_empty() {
            own.to_owned()
        } else if !self.name.is_empty() {
            self.name.clone()
        } else {
            "Object".to_owned()
        }
    }

    /// The active object.
    pub fn active_object(&self) -> u32 {
        self.active_object
    }

    /// Makes object `o` active.
    pub fn set_active_object(&mut self, o: u32) {
        if (o as usize) < self.object_count() {
            self.active_object = o;
        }
    }

    /// Whether object `o` is shown.
    pub fn object_visible(&self, o: u32) -> bool {
        self.object_visible.get(o as usize).copied().unwrap_or(true)
    }

    /// Shows or hides object `o`.
    pub fn set_object_visible(&mut self, o: u32, visible: bool) {
        if let Some(v) = self.object_visible.get_mut(o as usize) {
            *v = visible;
        }
    }

    /// Whether object `o` is locked.
    pub fn object_locked(&self, o: u32) -> bool {
        self.object_locked.get(o as usize).copied().unwrap_or(false)
    }

    /// Locks or unlocks object `o`.
    pub fn set_object_locked(&mut self, o: u32, locked: bool) {
        if let Some(l) = self.object_locked.get_mut(o as usize) {
            *l = locked;
        }
    }

    /// Renames object `o`.
    pub fn rename_object(&mut self, o: u32, name: String) {
        if self.object_names.is_empty() {
            self.object_names.push(String::new());
        }
        if let Some(n) = self.object_names.get_mut(o as usize) {
            *n = name;
        }
    }

    /// Adds an object called `name`, with no faces, at `at` (or the end, if
    /// past it); faces and the active object above it shift up. Returns
    /// where.
    pub fn insert_object(&mut self, at: u32, name: String) -> u32 {
        if self.object_names.is_empty() {
            self.object_names.push(String::new());
            self.object_visible.push(true);
            self.object_locked.push(false);
        }
        let at = at.min(self.object_names.len() as u32);
        self.object_names.insert(at as usize, name);
        self.object_visible.insert(at as usize, true);
        self.object_locked.insert(at as usize, false);
        for o in self.object_of.iter_mut().filter(|o| **o >= at) {
            *o += 1;
        }
        if self.active_object >= at && self.object_names.len() > 1 {
            self.active_object += 1;
        }
        at
    }

    /// Takes object `o` out, returning its name; faces and the active object
    /// above it shift down. Faces still in it (only removed ones, as the
    /// edits that remove an object first move its faces) go to object 0.
    /// The last object is never removed.
    pub fn remove_object(&mut self, o: u32) -> Option<String> {
        if self.object_names.len() < 2 || o as usize >= self.object_names.len() {
            return None;
        }
        let name = self.object_names.remove(o as usize);
        if (o as usize) < self.object_visible.len() {
            self.object_visible.remove(o as usize);
        }
        if (o as usize) < self.object_locked.len() {
            self.object_locked.remove(o as usize);
        }
        for x in self.object_of.iter_mut() {
            if *x == o {
                *x = 0;
            } else if *x > o {
                *x -= 1;
            }
        }
        if self.active_object > o {
            self.active_object -= 1;
        } else if self.active_object == o {
            self.active_object = 0;
        }
        Some(name)
    }

    /// Whether face `f` is still part of the mesh (not removed by an edit).
    pub fn is_live(&self, f: usize) -> bool {
        !self.removed[f]
    }

    /// Whether a face is drawn and available for selection.
    pub fn face_visible(&self, f: usize) -> bool {
        self.is_live(f) && !self.hidden[f] && self.object_visible(self.object_of(f))
    }

    pub(crate) fn flip_hidden(&mut self, f: usize) {
        self.hidden[f] = !self.hidden[f];
    }

    /// Marks face `f` removed, or brings it back.
    pub fn set_removed(&mut self, f: usize, removed: bool) {
        self.removed[f] = removed;
    }

    /// Whether face `f` is selected.
    pub fn is_selected(&self, f: usize) -> bool {
        self.selected[f]
    }

    /// Selects face `f`, or deselects it.
    pub fn set_selected(&mut self, f: usize, selected: bool) {
        self.selected[f] = selected;
    }

    /// Whether point `p` is selected.
    pub fn is_point_selected(&self, p: usize) -> bool {
        self.point_selected[p]
    }

    /// Selects point `p`, or deselects it.
    pub fn set_point_selected(&mut self, p: usize, selected: bool) {
        self.point_selected[p] = selected;
    }

    /// Whether the edge from point `a` to point `b` is selected.
    pub fn is_edge_selected(&self, a: u32, b: u32) -> bool {
        self.edge_selected.contains(&edge_key(a, b))
    }

    /// Selects the edge from point `a` to point `b`, or deselects it.
    pub fn set_edge_selected(&mut self, a: u32, b: u32, selected: bool) {
        if selected {
            self.edge_selected.insert(edge_key(a, b));
        } else {
            self.edge_selected.remove(&edge_key(a, b));
        }
    }

    /// The selected edges, each by its points, lower first, in no order.
    pub fn selected_edges(&self) -> &HashSet<[u32; 2]> {
        &self.edge_selected
    }

    /// Field constraints for this mesh, in creation order.
    pub fn pole_actions(&self) -> &[PoleAction] {
        &self.pole_actions
    }

    /// Active pins only. A cancelled pair releases both destinations.
    pub fn pins(&self) -> Vec<PolePin> {
        let mut active = Vec::new();
        for &action in &self.pole_actions {
            match action {
                PoleAction::Move(pin) => active.push(pin),
                PoleAction::Cancel(pair) => {
                    active.retain(|p| p.target != pair.source && p.target != pair.target)
                }
            }
        }
        active
    }

    /// Session paths in creation order.
    pub fn guides(&self) -> &[Guide] {
        &self.guides
    }

    /// Painted sizing control, 0 coarse, 0.5 neutral, 1 fine.
    pub fn density(&self, point: u32) -> f32 {
        self.density.get(point as usize).copied().unwrap_or(0.5)
    }

    pub(crate) fn set_density(&mut self, point: u32, value: f32) {
        if self.density.is_empty() {
            self.density.resize(self.vertex_count(), 0.5);
        }
        self.density[point as usize] = value.clamp(0., 1.);
    }

    /// Manual features are independent of selection and inferred creases.
    /// Like SculptWerks' sharp marks, either edge direction has one key.
    pub fn is_feature(&self, a: u32, b: u32) -> bool {
        self.feature_tags.contains(&edge_key(a, b))
    }

    pub(crate) fn flip_feature(&mut self, a: u32, b: u32) {
        let key = edge_key(a, b);
        if !self.feature_tags.remove(&key) {
            self.feature_tags.insert(key);
        }
    }

    /// Number of points selected.
    pub fn selected_point_count(&self) -> usize {
        self.point_selected.iter().filter(|s| **s).count()
    }

    /// The vertex groups, in order.
    pub fn vertex_groups(&self) -> &[VertexGroup] {
        &self.groups
    }

    /// Adds a vertex group called `name`, no point in it, at `at` (or the
    /// end, if past it); returns where.
    pub fn insert_vertex_group(&mut self, at: usize, name: String) -> usize {
        let at = at.min(self.groups.len());
        self.groups.insert(
            at,
            VertexGroup {
                name,
                weights: vec![NOT_IN; self.positions.len()],
                locked: false,
            },
        );
        at
    }

    /// Puts back vertex group `group` at `at` (or the end, if past it); its
    /// weights are fitted to the points.
    pub fn restore_vertex_group(&mut self, at: usize, mut group: VertexGroup) {
        group.weights.resize(self.positions.len(), NOT_IN);
        self.groups.insert(at.min(self.groups.len()), group);
    }

    /// Takes vertex group `g` out, returning it.
    pub fn remove_vertex_group(&mut self, g: usize) -> Option<VertexGroup> {
        (g < self.groups.len()).then(|| self.groups.remove(g))
    }

    /// Renames vertex group `g`.
    pub fn rename_vertex_group(&mut self, g: usize, name: String) {
        if let Some(group) = self.groups.get_mut(g) {
            group.name = name;
        }
    }

    /// Moves vertex group `from` to `to` in the list, those between shifting.
    pub fn move_vertex_group(&mut self, from: usize, to: usize) {
        if from < self.groups.len() && to < self.groups.len() {
            let g = self.groups.remove(from);
            self.groups.insert(to, g);
        }
    }

    /// Locks or unlocks vertex group `g`'s weights.
    pub fn set_vertex_group_locked(&mut self, g: usize, locked: bool) {
        if let Some(group) = self.groups.get_mut(g) {
            group.locked = locked;
        }
    }

    /// Sets point `p`'s weight in group `g`: `None` takes it out.
    pub fn set_weight(&mut self, g: usize, p: usize, weight: Option<f32>) {
        if let Some(w) = self.groups.get_mut(g).and_then(|g| g.weights.get_mut(p)) {
            *w = weight.map_or(NOT_IN, |w| w.clamp(0.0, 1.0));
        }
    }

    /// Number of live faces selected.
    pub fn selected_count(&self) -> usize {
        self.selected
            .iter()
            .zip(&self.removed)
            .filter(|(s, r)| **s && !**r)
            .count()
    }

    /// Number of faces not removed.
    pub fn live_face_count(&self) -> usize {
        self.removed.iter().filter(|r| !**r).count()
    }

    /// Optional unit directions in sample order. Arbitrary geometry edits invalidate them.
    pub fn point_normals(&self) -> &[[f32; 3]] {
        &self.point_normals
    }

    /// Accept only complete unit normals on a point-only cloud.
    pub fn set_point_normals(&mut self, normals: Vec<[f32; 3]>) -> bool {
        if self.face_count() != 0
            || normals.len() != self.vertex_count()
            || normals
                .iter()
                .any(|n| !(0.999..=1.001).contains(&n.iter().map(|x| x * x).sum::<f32>()))
        {
            return false;
        }
        self.point_normals = normals;
        true
    }

    /// Uniform positive unit changes preserve point directions.
    pub fn scale_positions(&mut self, factor: f32) {
        if !factor.is_finite() || factor <= 0. {
            self.point_normals.clear();
        }
        for p in &mut self.positions {
            *p = p.map(|x| x * factor);
        }
    }

    /// Moves point `i` to `p`.
    pub fn set_position(&mut self, i: usize, p: [f32; 3]) {
        self.point_normals.clear();
        self.positions[i] = p;
    }

    /// Drops every face from `faces` on, as undo takes back faces an edit
    /// added at the end.
    pub fn truncate_faces(&mut self, faces: usize) {
        if faces < self.face_count() {
            self.face_index.truncate(self.face_start[faces] as usize);
            self.face_start.truncate(faces + 1);
            self.removed.truncate(faces);
            self.hidden.truncate(faces);
            self.selected.truncate(faces);
            self.object_of.truncate(faces);
        }
    }

    /// Drops every point from `points` on.
    pub fn truncate_points(&mut self, points: usize) {
        self.point_normals.truncate(points);
        self.positions.truncate(points);
        self.point_selected.truncate(points);
        self.density.truncate(points);
        let n = points as u32;
        self.edge_selected.retain(|e| e[1] < n);
        self.feature_tags.retain(|e| e[1] < n);
        for g in &mut self.groups {
            g.weights.truncate(points);
        }
    }

    /// A packed copy: live faces only, and only the points they use,
    /// renumbered in their order ([`Self::packed_points`]); selection,
    /// vertex groups and objects go with them.
    pub fn compacted(&self) -> RawMesh {
        let order = self.packed_points();
        let mut used = vec![u32::MAX; self.positions.len()];
        let mut out = RawMesh::new(self.name.clone());
        for &v in &order {
            let p = out.add_vertex(self.positions[v as usize]);
            used[v as usize] = p;
            out.point_selected[p as usize] = self.point_selected[v as usize];
            if !self.density.is_empty() {
                out.set_density(p, self.density(v));
            }
        }
        out.edge_selected = self
            .edge_selected
            .iter()
            .map(|e| (used[e[0] as usize], used[e[1] as usize]))
            .filter(|&(a, b)| a != u32::MAX && b != u32::MAX)
            .map(|(a, b)| edge_key(a, b))
            .collect();
        out.pole_actions = self
            .pole_actions
            .iter()
            .filter_map(|&action| {
                let pin = action.endpoints();
                let source = *used.get(pin.source as usize)?;
                let target = *used.get(pin.target as usize)?;
                if source == u32::MAX || target == u32::MAX {
                    return None;
                }
                let remapped = PolePin {
                    source,
                    target,
                    ..pin
                };
                Some(match action {
                    PoleAction::Move(_) => PoleAction::Move(remapped),
                    PoleAction::Cancel(_) => PoleAction::Cancel(remapped),
                })
            })
            .collect();
        let mut guide_faces = (!self.guides.is_empty()).then(|| vec![u32::MAX; self.face_count()]);
        let mut corners = Vec::new();
        for f in (0..self.face_count()).filter(|&f| self.is_live(f)) {
            if !self.feature_tags.is_empty() {
                for [a, b] in crate::selection::face_edges(self.face(f)) {
                    if self.is_feature(a, b) {
                        out.feature_tags
                            .insert(edge_key(used[a as usize], used[b as usize]));
                    }
                }
            }
            corners.clear();
            corners.extend(self.face(f).iter().map(|&v| used[v as usize]));
            if out.add_face(&corners) {
                let last = out.face_count() - 1;
                out.selected[last] = self.selected[f];
                out.hidden[last] = self.hidden[f];
                out.object_of[last] = self.object_of(f);
                if let Some(ids) = &mut guide_faces {
                    ids[f] = last as u32;
                }
            }
        }
        if let Some(ids) = guide_faces {
            for mut g in self.guides.iter().cloned() {
                for p in &mut g.points {
                    p.face = ids.get(p.face as usize).copied().unwrap_or(u32::MAX);
                }
                if g.points.iter().all(|p| p.face != u32::MAX) {
                    out.guides.push(g);
                }
            }
        }
        out.groups = self
            .groups
            .iter()
            .map(|g| VertexGroup {
                name: g.name.clone(),
                weights: order.iter().map(|&v| g.weights[v as usize]).collect(),
                locked: g.locked,
            })
            .collect();
        out.object_names = self.object_names.clone();
        out.active_object = self.active_object;
        out.object_visible = self.object_visible.clone();
        out.object_locked = self.object_locked.clone();
        out
    }

    /// The points live faces use, in the order [`Self::compacted`] numbers
    /// them: by first use, face by face.
    pub fn packed_points(&self) -> Vec<u32> {
        let mut seen = vec![false; self.positions.len()];
        let mut order = Vec::new();
        for f in (0..self.face_count()).filter(|&f| self.is_live(f)) {
            for &v in self.face(f) {
                if !std::mem::replace(&mut seen[v as usize], true) {
                    order.push(v);
                }
            }
        }
        order
    }

    /// Points no live face uses.
    pub fn loose_point_count(&self) -> usize {
        let mut used = vec![false; self.positions.len()];
        for f in (0..self.face_count()).filter(|&f| self.is_live(f)) {
            for &v in self.face(f) {
                used[v as usize] = true;
            }
        }
        used.iter().filter(|u| !**u).count()
    }

    /// Number of points.
    pub fn vertex_count(&self) -> usize {
        self.positions.len()
    }

    /// Number of faces.
    pub fn face_count(&self) -> usize {
        self.face_start.len().saturating_sub(1)
    }

    /// Every point, in index order.
    pub fn positions(&self) -> &[[f32; 3]] {
        &self.positions
    }

    /// Face `f`'s corners.
    pub fn face(&self, f: usize) -> &[u32] {
        let a = self.face_start[f] as usize;
        let b = self.face_start[f + 1] as usize;
        &self.face_index[a..b]
    }

    /// The smallest box holding every point, or `None` for an empty mesh.
    pub fn bounds(&self) -> Option<([f32; 3], [f32; 3])> {
        let first = *self.positions.first()?;
        Some(self.positions.iter().fold((first, first), |(lo, hi), p| {
            (
                [lo[0].min(p[0]), lo[1].min(p[1]), lo[2].min(p[2])],
                [hi[0].max(p[0]), hi[1].max(p[1]), hi[2].max(p[2])],
            )
        }))
    }

    /// Every face's first entry in the corner order of [`Self::face`]:
    /// corner `k` of face `f` is corner `face_offset(f) + k` overall.
    pub fn face_offset(&self, f: usize) -> usize {
        self.face_start[f] as usize
    }

    /// Number of corners over all faces.
    pub fn corner_count(&self) -> usize {
        self.face_index.len()
    }

    /// The place each point sits at, numbered from 0, and how many places
    /// there are: points at exactly the same position (`-0.0` and `0.0`
    /// alike) share a number. Found by sorting the points, not by a map per
    /// point.
    pub fn coincident_groups(&self) -> (Vec<u32>, usize) {
        let p = &self.positions;
        let key = |i: u32| p[i as usize].map(|v| if v == 0.0 { 0 } else { v.to_bits() });
        let mut order: Vec<u32> = (0..p.len() as u32).collect();
        order.sort_unstable_by_key(|&i| key(i));
        let mut group = vec![0u32; p.len()];
        let mut places = 0usize;
        for (n, &i) in order.iter().enumerate() {
            if n == 0 || key(order[n - 1]) != key(i) {
                places += 1;
            }
            group[i as usize] = (places - 1) as u32;
        }
        (group, places)
    }

    /// Number of triangles [`Self::triangles`] gives.
    pub fn triangle_count(&self) -> usize {
        (0..self.face_count())
            .filter(|&f| self.is_live(f))
            .map(|f| self.face(f).len() - 2)
            .sum()
    }

    /// Live triangles in display and BVH order, with their source face.
    /// Both the picker and brush must use the same fan for each polygon.
    pub fn display_triangles(&self) -> impl Iterator<Item = (usize, [u32; 3])> + '_ {
        (0..self.face_count())
            .filter(|&f| self.is_live(f))
            .flat_map(|f| {
                let c = self.face(f);
                (2..c.len()).map(move |i| (f, [c[0], c[i - 1], c[i]]))
            })
    }

    /// Every live face as display triangles, three indices per triangle.
    pub fn triangles(&self) -> Vec<u32> {
        let mut out = Vec::with_capacity(self.triangle_count() * 3);
        for (_, tri) in self.display_triangles() {
            out.extend_from_slice(&tri);
        }
        out
    }
}

/// The recovery block's magic ("MFR1") and format version. Bump the version
/// when the layout below changes; [`RawMesh::from_recovery_bytes`] rejects an
/// unknown version so an older MeshForge falls back to the triangulated copy.
const RECOVERY_MAGIC: u32 = 0x3152_464D;
const RECOVERY_VERSION: u32 = 1;

fn put_u32(b: &mut Vec<u8>, v: u32) {
    b.extend_from_slice(&v.to_le_bytes());
}

fn put_f32(b: &mut Vec<u8>, v: f32) {
    b.extend_from_slice(&v.to_le_bytes());
}

fn put_str(b: &mut Vec<u8>, s: &str) {
    put_u32(b, s.len() as u32);
    b.extend_from_slice(s.as_bytes());
}

fn put_u32s(b: &mut Vec<u8>, v: &[u32]) {
    put_u32(b, v.len() as u32);
    for &x in v {
        put_u32(b, x);
    }
}

fn put_f32s(b: &mut Vec<u8>, v: &[f32]) {
    put_u32(b, v.len() as u32);
    for &x in v {
        put_f32(b, x);
    }
}

fn put_bools(b: &mut Vec<u8>, v: &[bool]) {
    put_u32(b, v.len() as u32);
    for &x in v {
        b.push(u8::from(x));
    }
}

/// A little-endian cursor over the recovery block. Every read is bounds
/// checked, so a truncated or corrupt block yields `None` rather than a panic.
struct Reader<'a> {
    b: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    fn new(b: &'a [u8]) -> Self {
        Self { b, at: 0 }
    }

    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let s = self.b.get(self.at..self.at.checked_add(n)?)?;
        self.at += n;
        Some(s)
    }

    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }

    fn f32(&mut self) -> Option<f32> {
        Some(f32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }

    fn string(&mut self) -> Option<String> {
        let n = self.u32()? as usize;
        Some(String::from_utf8_lossy(self.take(n)?).into_owned())
    }

    fn u32s(&mut self) -> Option<Vec<u32>> {
        let n = self.u32()? as usize;
        let mut v = Vec::new();
        for _ in 0..n {
            v.push(self.u32()?);
        }
        Some(v)
    }

    fn f32s(&mut self) -> Option<Vec<f32>> {
        let n = self.u32()? as usize;
        let mut v = Vec::new();
        for _ in 0..n {
            v.push(self.f32()?);
        }
        Some(v)
    }

    fn bools(&mut self) -> Option<Vec<bool>> {
        let n = self.u32()? as usize;
        Some(self.take(n)?.iter().map(|&x| x != 0).collect())
    }

    fn positions(&mut self) -> Option<Vec<[f32; 3]>> {
        let n = self.u32()? as usize;
        let mut v = Vec::new();
        for _ in 0..n {
            v.push([self.f32()?, self.f32()?, self.f32()?]);
        }
        Some(v)
    }
}

impl RawMesh {
    /// The full editable state as a private byte block, for the crash-recovery
    /// snapshot (F04). Unlike a triangulated export this keeps native face
    /// loops (quads and n-gons), the object partition, per-object and per-face
    /// visibility, lock, selection, the active object and the vertex groups —
    /// so recovery restores an editable scene, not just a surface. Session
    /// extras not yet persisted (guides, poles, density paint, feature tags)
    /// are deliberately left out and return empty on reconstruction.
    pub fn to_recovery_bytes(&self) -> Vec<u8> {
        let mut b = Vec::new();
        put_u32(&mut b, RECOVERY_MAGIC);
        put_u32(&mut b, RECOVERY_VERSION);
        put_str(&mut b, &self.name);
        // Positions and optional point normals.
        put_u32(&mut b, self.positions.len() as u32);
        for p in &self.positions {
            for c in p {
                put_f32(&mut b, *c);
            }
        }
        put_u32(&mut b, self.point_normals.len() as u32);
        for p in &self.point_normals {
            for c in p {
                put_f32(&mut b, *c);
            }
        }
        // Native faces: the flat offset/index arrays, kept verbatim.
        put_u32s(&mut b, &self.face_start);
        put_u32s(&mut b, &self.face_index);
        // Per-face flags and the object partition.
        put_bools(&mut b, &self.removed);
        put_bools(&mut b, &self.hidden);
        put_bools(&mut b, &self.selected);
        put_u32s(&mut b, &self.object_of);
        // Selection of points and edges.
        put_bools(&mut b, &self.point_selected);
        put_u32(&mut b, self.edge_selected.len() as u32);
        for e in &self.edge_selected {
            put_u32(&mut b, e[0]);
            put_u32(&mut b, e[1]);
        }
        // Vertex groups: name, lock and the raw weights (NOT_IN kept verbatim).
        put_u32(&mut b, self.groups.len() as u32);
        for g in &self.groups {
            put_str(&mut b, &g.name);
            b.push(u8::from(g.locked));
            put_f32s(&mut b, &g.weights);
        }
        // Objects: names, visibility, lock and the active object.
        put_u32(&mut b, self.object_names.len() as u32);
        for n in &self.object_names {
            put_str(&mut b, n);
        }
        put_bools(&mut b, &self.object_visible);
        put_bools(&mut b, &self.object_locked);
        put_u32(&mut b, self.active_object);
        b
    }

    /// Reconstructs the mesh from [`RawMesh::to_recovery_bytes`]. Returns
    /// `None` for an unknown magic or version, or a block that is truncated or
    /// internally inconsistent, so the caller can fall back to the triangulated
    /// copy. Session extras not carried in the block start empty.
    pub fn from_recovery_bytes(bytes: &[u8]) -> Option<RawMesh> {
        let mut r = Reader::new(bytes);
        if r.u32()? != RECOVERY_MAGIC || r.u32()? != RECOVERY_VERSION {
            return None;
        }
        let name = r.string()?;
        let positions = r.positions()?;
        let point_normals = r.positions()?;
        let face_start = r.u32s()?;
        let face_index = r.u32s()?;
        let removed = r.bools()?;
        let hidden = r.bools()?;
        let selected = r.bools()?;
        let object_of = r.u32s()?;
        let point_selected = r.bools()?;
        let edge_count = r.u32()? as usize;
        let mut edge_selected = HashSet::new();
        for _ in 0..edge_count {
            edge_selected.insert(edge_key(r.u32()?, r.u32()?));
        }
        let group_count = r.u32()? as usize;
        let mut groups = Vec::new();
        for _ in 0..group_count {
            let name = r.string()?;
            let locked = r.take(1)?[0] != 0;
            let weights = r.f32s()?;
            groups.push(VertexGroup {
                name,
                weights,
                locked,
            });
        }
        let object_count = r.u32()? as usize;
        let mut object_names = Vec::new();
        for _ in 0..object_count {
            object_names.push(r.string()?);
        }
        let object_visible = r.bools()?;
        let object_locked = r.bools()?;
        let active_object = r.u32()?;

        // Reject anything whose arrays do not agree, so a corrupt block never
        // produces a mesh that later indexes out of bounds.
        let vcount = positions.len();
        let fcount = face_start.len().checked_sub(1)?;
        let ok = face_start.first() == Some(&0)
            && face_start.last() == Some(&(face_index.len() as u32))
            && face_start.windows(2).all(|w| w[0] <= w[1])
            && face_index.iter().all(|&i| (i as usize) < vcount)
            && removed.len() == fcount
            && hidden.len() == fcount
            && selected.len() == fcount
            && object_of.len() == fcount
            && point_selected.len() == vcount
            && (point_normals.is_empty() || point_normals.len() == vcount)
            && groups.iter().all(|g| g.weights.len() == vcount)
            && !object_names.is_empty()
            && object_visible.len() == object_names.len()
            && object_locked.len() == object_names.len()
            && object_of.iter().all(|&o| (o as usize) < object_names.len())
            && (active_object as usize) < object_names.len();
        if !ok {
            return None;
        }

        let mut m = RawMesh::new(name);
        m.positions = positions;
        m.point_normals = point_normals;
        m.point_selected = point_selected;
        m.face_start = face_start;
        m.face_index = face_index;
        m.removed = removed;
        m.hidden = hidden;
        m.selected = selected;
        m.object_of = object_of;
        m.edge_selected = edge_selected;
        m.groups = groups;
        m.object_names = object_names;
        m.object_visible = object_visible;
        m.object_locked = object_locked;
        m.active_object = active_object;
        Some(m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> RawMesh {
        let mut m = RawMesh::new("square");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 2.0],
        ] {
            m.add_vertex(p);
        }
        m
    }

    #[test]
    fn faces_of_any_size_are_kept() {
        let mut m = square();
        assert!(m.add_face(&[0, 1, 2, 3]));
        assert!(m.add_face(&[0, 1, 2]));
        assert_eq!(m.face_count(), 2);
        assert_eq!(m.face(0), [0, 1, 2, 3]);
        assert_eq!(m.face(1), [0, 1, 2]);
    }

    #[test]
    fn bad_faces_are_refused() {
        let mut m = square();
        assert!(!m.add_face(&[0, 1]));
        assert!(!m.add_face(&[0, 1, 9]));
        assert_eq!(m.face_count(), 0);
        assert!(m.triangles().is_empty());
    }

    #[test]
    fn faces_become_fans_of_triangles() {
        let mut m = square();
        m.add_face(&[0, 1, 2, 3]);
        assert_eq!(m.triangle_count(), 2);
        assert_eq!(m.triangles(), [0, 1, 2, 0, 2, 3]);
    }

    #[test]
    fn points_at_one_place_share_a_group() {
        let mut m = RawMesh::new("twins");
        for p in [
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [-0.0, 0.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        let (g, places) = m.coincident_groups();
        assert_eq!(places, 2);
        assert_eq!((g[0], g[1]), (g[2], g[3]));
        assert_ne!(g[0], g[1]);
        assert_eq!(RawMesh::new("e").coincident_groups(), (Vec::new(), 0));
    }

    #[test]
    fn removed_faces_are_skipped_and_packed_away() {
        let mut m = square();
        m.add_vertex([9.0, 9.0, 9.0]);
        m.add_face(&[0, 1, 2]);
        m.add_face(&[0, 2, 3]);
        m.set_removed(0, true);
        m.set_selected(1, true);
        assert_eq!((m.face_count(), m.live_face_count()), (2, 1));
        assert_eq!(m.selected_count(), 1);
        assert_eq!(m.triangles(), [0, 2, 3]);
        assert_eq!(m.loose_point_count(), 2, "point 1 and the far point");
        let packed = m.compacted();
        assert_eq!(packed.vertex_count(), 3);
        assert_eq!(packed.face(0), [0, 1, 2]);
        assert_eq!(packed.positions()[1], [1.0, 1.0, 0.0]);
        assert!(
            packed.is_selected(0),
            "the selection is packed with its face"
        );
        assert!(packed.vertex_groups().is_empty());
        m.truncate_faces(1);
        assert_eq!(m.face_count(), 1);
        m.truncate_points(4);
        assert_eq!(m.vertex_count(), 4);
    }

    #[test]
    fn bounds_hold_every_point() {
        assert_eq!(RawMesh::new("empty").bounds(), None);
        assert_eq!(square().bounds(), Some(([0.0, 0.0, 0.0], [1.0, 1.0, 2.0])));
    }

    #[test]
    fn vertex_groups_follow_their_points() {
        let mut m = square();
        let g = m.insert_vertex_group(0, "valve seat".into());
        m.set_weight(g, 1, Some(0.25));
        m.set_weight(g, 3, Some(2.0));
        assert_eq!(m.vertex_groups()[g].weight(1), Some(0.25));
        assert_eq!(m.vertex_groups()[g].weight(3), Some(1.0), "clamped");
        assert_eq!(m.vertex_groups()[g].weight(0), None);
        m.add_vertex([5.0, 5.0, 5.0]);
        assert_eq!(
            m.vertex_groups()[g].weight(4),
            None,
            "a new point is in none"
        );
        // Packed: point 0 unused, so point 1 becomes 0.
        m.add_face(&[1, 2, 3]);
        let packed = m.compacted();
        assert_eq!(packed.vertex_groups()[0].weights, [0.25, NOT_IN, 1.0]);
        m.truncate_points(4);
        assert_eq!(m.vertex_groups()[0].weights.len(), 4);
        let back = m.remove_vertex_group(0).unwrap();
        m.restore_vertex_group(0, back.clone());
        assert_eq!(m.vertex_groups()[0], back);
    }

    /// A two-object scene with a quad, a triangle, a removed face, selection,
    /// a group, visibility and a lock — the editable state F04 must keep.
    fn scene() -> RawMesh {
        let mut m = RawMesh::new("scene");
        for p in [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [2.0, 0.0, 0.0],
        ] {
            m.add_vertex(p);
        }
        m.insert_object(1, "lid".into());
        m.set_active_object(1);
        m.add_face(&[0, 1, 2, 3]); // a quad, in object 1
        m.set_active_object(0);
        m.add_face(&[1, 4, 2]); // a triangle, in object 0
        m.set_removed(1, true);
        m.set_selected(0, true);
        m.set_point_selected(4, true);
        m.set_edge_selected(1, 2, true);
        m.set_object_visible(1, false);
        m.set_object_locked(0, true);
        let g = m.insert_vertex_group(0, "rim".into());
        m.set_weight(g, 0, Some(0.5));
        m.set_weight(g, 2, Some(1.0));
        m
    }

    #[test]
    fn recovery_bytes_round_trip_the_whole_editable_scene() {
        let m = scene();
        let back = RawMesh::from_recovery_bytes(&m.to_recovery_bytes()).unwrap();
        // Native faces survive: the quad stays four-sided, not triangulated.
        assert_eq!(back.face_count(), 2);
        assert_eq!(back.face(0), [0, 1, 2, 3]);
        assert_eq!(back.face(1), [1, 4, 2]);
        // Objects, active, visibility and lock.
        assert_eq!(back.object_count(), 2);
        assert_eq!(back.object_name(1), "lid");
        assert_eq!(back.object_of(0), 1);
        assert_eq!(back.active_object(), 0);
        assert!(!back.object_visible(1) && back.object_locked(0));
        // Per-face flags and selection.
        assert!(!back.is_live(1) && back.is_live(0));
        assert!(back.is_selected(0) && back.is_point_selected(4));
        assert!(back.is_edge_selected(1, 2));
        // Groups with their weights, and point normals.
        assert_eq!(back.vertex_groups()[0].name, "rim");
        assert_eq!(back.vertex_groups()[0].weight(0), Some(0.5));
        assert_eq!(back.vertex_groups()[0].weight(2), Some(1.0));
        assert_eq!(back, m, "a full-fidelity round trip");
    }

    #[test]
    fn a_corrupt_recovery_block_is_refused() {
        assert!(RawMesh::from_recovery_bytes(b"").is_none());
        assert!(RawMesh::from_recovery_bytes(b"not a snapshot").is_none());
        let mut bytes = scene().to_recovery_bytes();
        bytes.truncate(bytes.len() - 1); // a torn tail
        assert!(RawMesh::from_recovery_bytes(&bytes).is_none());
    }
}
