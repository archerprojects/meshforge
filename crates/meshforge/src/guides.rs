//! MeshForge — Paths | v1.0.0 | Thursday 31 December 2026
//!
//! Session paths. Keep draft gestures off the mesh, then apply a single
//! history entry on release or Finish, as in SketchSmith's Edit Curve.

use crate::{brush::Spacer, canvas::Canvas, select::segment_distance};
use egui::{Color32, Key, PointerButton, Pos2, Response, Stroke, Ui};
use forge_field::{
    density::Surface,
    guides::{anchor, change, connected, curve, from_edges, position},
};
use forge_geom::DVec3;
use forge_mesh::{
    history::Edit,
    raw::{Guide, GuidePoint, PoleAction, PolePin, RawMesh},
};

#[derive(Default, Clone, Copy, PartialEq)]
enum Mode {
    #[default]
    Freehand,
    Points,
    Edit,
}
use crate::settings::FeatureSettings;
use forge_remesh::quad::{Pole, preview_pole};
use std::sync::mpsc::{self, Receiver, TryRecvError};

type Lines = Vec<[DVec3; 2]>;

#[derive(Default)]
struct Markers {
    three: Vec<(DVec3, DVec3, u32)>,
    five: Vec<(DVec3, DVec3, u32)>,
}

const THREE: Color32 = Color32::from_rgb(0, 103, 191);
const FIVE: Color32 = Color32::from_rgb(169, 45, 118);

impl Markers {
    fn detect(
        s: &Surface,
        m: &RawMesh,
        samples: &forge_field::guides::Samples,
        q: &[DVec3],
    ) -> Self {
        let mut markers = Self::default();
        samples.closed_fans(s, m, q, |v, p, n, fan| match preview_pole(fan) {
            Some(Pole::Three) => markers.three.push((p, n, v)),
            Some(Pole::Five) => markers.five.push((p, n, v)),
            None => {}
        });
        markers
    }

    fn indices(&self) -> std::collections::BTreeMap<u32, bool> {
        self.three
            .iter()
            .map(|v| (v.2, true))
            .chain(self.five.iter().map(|v| (v.2, false)))
            .collect()
    }

    // Hit testing and drawing share the same visibility and crowding rules.
    // A marker hidden by another in its screen cell cannot take a drop.
    fn visible<'a>(&'a self, c: &'a Canvas) -> impl Iterator<Item = (Pos2, Pos2, u32, bool)> + 'a {
        let mut used = std::collections::HashSet::new();
        self.three
            .iter()
            .map(|v| (v, true))
            .chain(self.five.iter().map(|v| (v, false)))
            .filter_map(move |(&(p, n, id), positive)| {
                let (from, to) = c.dot_line(p, n)?;
                let cell = ((to.x / 20.).floor() as i32, (to.y / 20.).floor() as i32);
                if used.contains(&cell) || !c.pole_visible(p) {
                    return None;
                }
                used.insert(cell);
                Some((from, to, id, positive))
            })
    }

    fn pick(&self, c: &Canvas, mouse: Pos2) -> Option<(u32, bool)> {
        self.visible(c)
            .filter_map(|(a, b, id, positive)| {
                let d = a.distance(mouse).min(b.distance(mouse));
                (d <= 11.).then_some((d, id, positive))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, id, sign)| (id, sign))
    }

    fn draw(&self, c: &Canvas, ui: &Ui) {
        let painter = ui.painter_at(c.rect());
        for (from, to, _, positive) in self.visible(c) {
            let (color, label) = if positive { (THREE, "T") } else { (FIVE, "F") };
            painter.line_segment([from, to], Stroke::new(1.5, color));
            painter.circle_filled(from, 2.5, color);
            painter.circle(to, 9., color, Stroke::new(1., Color32::WHITE));
            painter.text(
                to,
                egui::Align2::CENTER_CENTER,
                label,
                egui::FontId::proportional(12.),
                Color32::WHITE,
            );
        }
    }
}

type Change = (usize, Option<PoleAction>, PoleAction);

struct ResultField {
    lines: Lines,
    markers: Markers,
    change: Option<Change>,
    error: Option<&'static str>,
}

// Always reconstruct from the automatic field, including after undo. A
// proposal has to pass the same solve as a stored pin before entering history.
fn pin_field(
    s: &Surface,
    m: &RawMesh,
    f: &forge_field::guides::Samples,
    q: &mut [DVec3],
    proposal: Option<PoleAction>,
) -> Result<(Markers, Option<Change>), &'static str> {
    replay_actions(s, m, f, q, proposal, m.pole_actions().to_vec())
}

fn replay_actions(
    s: &Surface,
    m: &RawMesh,
    f: &forge_field::guides::Samples,
    q: &mut [DVec3],
    proposal: Option<PoleAction>,
    mut actions: Vec<PoleAction>,
) -> Result<(Markers, Option<Change>), &'static str> {
    use forge_field::guides::{PoleGraph, transport};
    let graph = PoleGraph::build(s, m, f, q);
    let mut change = None;
    if let Some(action) = proposal {
        let mut pin = action.endpoints();
        pin.target = graph
            .vertex(pin.target)
            .ok_or("Choose an interior vertex away from creases.")?;
        pin.source = graph
            .vertex(pin.source)
            .ok_or("The source is on a boundary or crease.")?;
        if pin.source == pin.target {
            return Err("Choose a different vertex.");
        }
        let mut index = actions.len();
        let next = match action {
            PoleAction::Cancel(_) => PoleAction::Cancel(pin),
            PoleAction::Move(_) => {
                if let Some(previous) = m.pins().iter().find(|p| p.target == pin.source) {
                    index = actions
                        .iter()
                        .rposition(|a| *a == PoleAction::Move(*previous))
                        .expect("active pin");
                    pin.source = previous.source;
                }
                PoleAction::Move(pin)
            }
        };
        let old = actions.get(index).copied();
        if old.is_some() {
            actions[index] = next;
        } else {
            actions.push(next);
        }
        change = Some((index, old, next));
    }
    let mut markers = Markers::detect(s, m, f, q);
    let mut pinned = std::collections::HashSet::new();
    let mut expected = markers.indices();
    for (index, action) in actions.into_iter().enumerate() {
        let pin = action.endpoints();
        let cancel = matches!(action, PoleAction::Cancel(_));
        let proposed = change.is_some_and(|c| c.0 == index);
        let Some(target) = graph.vertex(pin.target) else {
            if proposed || s.triangle_contains(pin.target) {
                return Err("A pin is blocked by a crease or boundary.");
            }
            continue;
        };
        let source = graph
            .vertex(pin.source)
            .ok_or("The source is on a boundary or crease.")?;
        if cancel {
            // Never substitute a nearby pole when replaying a cancellation.
            if expected.get(&source) != Some(&pin.positive)
                || expected.get(&target) != Some(&!pin.positive)
            {
                return Err("Cancellation requires one three-edge and one five-edge pole.");
            }
        } else if let Some(&sign) = expected.get(&target) {
            if sign != pin.positive || (proposed && source != target) || pinned.contains(&target) {
                return Err("A pole already occupies that vertex.");
            }
            pinned.insert(target);
            continue;
        }
        let eligible = |v| {
            if cancel {
                v == source
            } else {
                expected.get(&v) == Some(&pin.positive) && !pinned.contains(&v)
            }
        };
        let (start, route) = graph
            .route(target, source, eligible)
            .ok_or("No connected route to a matching pole.")?;
        if proposed && change.is_some_and(|c| c.1.is_none()) && start != source {
            return Err("Select a pole on the same surface.");
        }
        if !forge_remesh::quad::relocate_pole(
            q,
            &f.normals,
            &f.adjacent,
            &f.held,
            &route,
            pin.positive,
            transport,
        ) {
            return Err("Field constraints prevent this move.");
        }
        expected.remove(&start);
        if cancel {
            expected.remove(&target);
            pinned.remove(&start);
            pinned.remove(&target);
        } else {
            expected.insert(target, pin.positive);
            pinned.insert(target);
        }
        markers = Markers::detect(s, m, f, q);
        if markers.indices() != expected {
            return Err("Move would change other poles. Choose a different vertex.");
        }
    }
    Ok((markers, change))
}

#[derive(Clone, Copy, PartialEq)]
struct Request {
    shape: u64,
    objects: u64,
    active: u32,
    marks: u64,
    guides: u64,
    features: FeatureSettings,
    poles: bool,
    hatches: bool,
}

#[derive(Default)]
pub struct Preview {
    pub enabled: bool,
    pub show_poles: bool,
    markers: Markers,
    pub lines: Lines,
    shown: Option<Request>,
    worker: Option<(Request, Option<PoleAction>, Receiver<ResultField>)>,
    proposal: Option<PoleAction>,
    accepted: Option<Change>,
    error: Option<&'static str>,
    failed: bool,
}

impl Preview {
    fn clear(&mut self) {
        self.shown = None;
        self.proposal = None;
        self.accepted = None;
        self.error = None;
        self.lines.clear();
        self.markers = Markers::default();
        self.failed = false;
    }

    // One job at a time, with the same stale-result guard as Features.
    pub fn update(
        &mut self,
        input: Option<(&RawMesh, &Surface)>,
        shape: u64,
        history: &forge_mesh::history::History,
        features: FeatureSettings,
        ctx: &egui::Context,
    ) -> bool {
        let wanted = input
            .filter(|_| self.enabled || self.show_poles)
            .map(|(m, _)| Request {
                shape,
                objects: history.object_revision(),
                active: m.active_object(),
                marks: history.feature_revision(),
                guides: history.guide_revision(),
                features,
                poles: self.show_poles,
                hatches: self.enabled,
            });
        let mut dirty = false;
        if self.shown.is_some() && self.shown != wanted {
            self.clear();
            dirty = true;
        }
        if let Some((key, proposed, rx)) = &self.worker {
            let result = rx.try_recv();
            if matches!(result, Err(TryRecvError::Empty)) {
                return dirty;
            }
            if Some(*key) == wanted && *proposed == self.proposal {
                self.proposal = None;
                self.shown = wanted;
                match result {
                    Ok(result) => {
                        self.error = result.error;
                        self.accepted = result.change;
                        if result.error.is_none() || proposed.is_none() {
                            self.lines = result.lines;
                            self.markers = result.markers;
                        }
                    }
                    Err(_) => self.failed = true,
                }
                dirty = true;
            }
            self.worker = None;
        }
        if (self.shown != wanted || self.proposal.is_some())
            && let (Some(key), Some((mesh, surface))) = (wanted, input)
        {
            let proposal = self.proposal;
            let m = mesh.clone();
            let s = surface.clone();
            let (tx, rx) = mpsc::channel();
            let repaint = ctx.clone();
            std::thread::spawn(move || {
                let field = DirectionField::build(&m, &s, features);
                let mut q = field.directions;
                let samples = field.samples;
                let solved = if proposal.is_some() || !m.pole_actions().is_empty() {
                    pin_field(&s, &m, &samples, &mut q, proposal)
                } else if key.poles {
                    Ok((Markers::detect(&s, &m, &samples, &q), None))
                } else {
                    Ok((Markers::default(), None))
                };
                let result = match solved {
                    Ok((markers, change)) => ResultField {
                        lines: if key.hatches {
                            samples.hatches(&q)
                        } else {
                            Vec::new()
                        },
                        markers,
                        change,
                        error: None,
                    },
                    Err(reason) => ResultField {
                        lines: Vec::new(),
                        markers: Markers::default(),
                        change: None,
                        error: Some(reason),
                    },
                };
                let _ = tx.send(result);
                repaint.request_repaint();
            });
            self.worker = Some((key, proposal, rx));
        }
        dirty
    }
}

use forge_remesh::quad::QuadOptions;
use std::sync::{
    Arc,
    atomic::{AtomicBool, Ordering},
};

struct DirectionField {
    samples: forge_field::guides::Samples,
    directions: Vec<DVec3>,
    creases: Vec<[u32; 2]>,
}

fn sample_paths(
    m: &RawMesh,
    s: &Surface,
    features: FeatureSettings,
) -> (forge_field::guides::Samples, Vec<[u32; 2]>) {
    let groups = features.keep_groups.then_some(features.smooth_groups);
    let edges = forge_field::features::detect(m, features.angle, groups);
    let samples = forge_field::guides::samples(s, m, &edges);
    (samples, edges.into_iter().map(|e| e.0).collect())
}

fn scope_field(
    m: &RawMesh,
    sc: &forge_mesh::scope::Scoped,
    directions: &mut Vec<DVec3>,
    creases: &mut Vec<[u32; 2]>,
) -> Vec<u32> {
    let active = m.active_object();
    let mut display = m.display_triangles();
    directions.retain(|_| {
        display
            .next()
            .is_some_and(|(f, _)| m.object_of(f) == active)
    });
    let indices: Vec<_> = (0..sc.mesh().vertex_count() as u32).collect();
    let local = sc.full_point_array(&indices, m.vertex_count(), u32::MAX);
    for edge in creases.iter_mut() {
        *edge = edge.map(|v| local[v as usize]);
    }
    creases.retain(|edge| !edge.contains(&u32::MAX));
    local
}

fn pole_targets(actions: &[PoleAction]) -> std::collections::BTreeMap<u32, usize> {
    let mut poles = std::collections::BTreeMap::new();
    for action in actions {
        let pin = action.endpoints();
        match action {
            PoleAction::Move(_) => {
                poles.insert(pin.target, if pin.positive { 3 } else { 5 });
            }
            PoleAction::Cancel(_) => {
                poles.insert(pin.source, 4);
                poles.insert(pin.target, 4);
            }
        }
    }
    poles
}

/// Replay before scoping, while anchor and source IDs still refer to the
/// original mesh. A move must never be truncated at a selection boundary.
pub(crate) fn final_poles(
    m: &RawMesh,
    scoped: Option<&forge_mesh::scope::Scoped>,
    features: FeatureSettings,
    strength: f64,
    selected: bool,
    axes: [bool; 3],
) -> Result<Option<forge_remesh::quad::GuideField>, &'static str> {
    if m.pole_actions().is_empty() {
        return Ok(None);
    }
    let mut other = vec![false; m.vertex_count()];
    let mut active = vec![false; m.vertex_count()];
    let mut inside = vec![false; m.vertex_count()];
    for face in 0..m.face_count() {
        if !m.is_live(face) {
            continue;
        }
        if m.object_of(face) != m.active_object() {
            for &v in m.face(face) {
                other[v as usize] = true;
            }
            continue;
        }
        for &v in m.face(face) {
            active[v as usize] = true;
            inside[v as usize] |= !selected || m.is_selected(face);
        }
    }
    let mut actions = Vec::new();
    for &action in m.pole_actions() {
        let pin = action.endpoints();
        let ends = [pin.source as usize, pin.target as usize];
        if ends
            .iter()
            .all(|&i| active.get(i) == Some(&false) && other[i])
        {
            continue;
        }
        if ends.iter().any(|&i| inside.get(i) != Some(&true)) {
            return Err(
                "Pole edit outside the active region. Adjust the selection or disable Use Pole Edits.",
            );
        }
        if !selected
            && ends
                .iter()
                .any(|&i| (0..3).any(|a| axes[a] && m.positions()[i][a] < 0.))
        {
            return Err("Pole edit crosses or lies outside the retained mirror side.");
        }
        actions.push(action);
    }
    if actions.is_empty() {
        return Ok(None);
    }
    if !m.object_visible(m.active_object()) || m.object_locked(m.active_object()) {
        return Err("Select a visible, unlocked object");
    }
    let surface = Surface::build(m);
    let (mut samples, mut creases) = sample_paths(m, &surface, features);
    for v in &mut samples.guides {
        *v *= strength.clamp(0., 1.);
    }
    // Cut the routing graph at the region boundary so a route cannot leave
    // the selected patch and return to it from the other side.
    if selected {
        let kept: Vec<_> = m
            .display_triangles()
            .map(|(f, _)| m.is_selected(f))
            .collect();
        for (i, adj) in samples.adjacent.iter_mut().enumerate() {
            for j in adj {
                if *j != u32::MAX && kept[i] != kept[*j as usize] {
                    *j = u32::MAX;
                }
            }
        }
    }
    let mut directions = solve_paths(&samples);
    let mut poles = pole_targets(&actions);
    replay_actions(&surface, m, &samples, &mut directions, None, actions)?;
    if let Some(sc) = scoped {
        let local = scope_field(m, sc, &mut directions, &mut creases);
        poles = poles
            .into_iter()
            .map(|(v, k)| (local[v as usize], k))
            .collect();
        if poles.contains_key(&u32::MAX) {
            return Err("Pole constraint lost during object extraction.");
        }
    }
    Ok(Some(forge_remesh::quad::GuideField {
        directions,
        creases,
        poles,
    }))
}

/// Evaluate anchored paths before object extraction loses the full face IDs.
/// The final solver needs the raw influences, not draft pole edits.
pub(crate) fn final_field(
    m: &RawMesh,
    scoped: Option<&forge_mesh::scope::Scoped>,
    features: FeatureSettings,
    strength: f64,
) -> Option<forge_remesh::quad::GuideField> {
    if strength <= 0. || !strength.is_finite() || m.guides().is_empty() {
        return None;
    }
    let (samples, mut creases) = sample_paths(m, &Surface::build(m), features);
    let mut directions = samples.guides;
    if let Some(sc) = scoped {
        scope_field(m, sc, &mut directions, &mut creases);
    }
    for d in &mut directions {
        *d *= strength.min(1.);
    }
    directions
        .iter()
        .any(|d| *d != DVec3::ZERO)
        .then_some(forge_remesh::quad::GuideField {
            poles: Default::default(),
            directions,
            creases,
        })
}

fn solve_paths(samples: &forge_field::guides::Samples) -> Vec<DVec3> {
    forge_remesh::quad::preview_directions(
        &samples.normals,
        &samples.adjacent,
        &samples.held,
        &samples.guides,
    )
}

impl DirectionField {
    fn build(m: &RawMesh, s: &Surface, features: FeatureSettings) -> Self {
        let (samples, creases) = sample_paths(m, s, features);
        let directions = solve_paths(&samples);
        Self {
            samples,
            directions,
            creases,
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
pub struct DraftKey {
    pub shape: u64,
    pub changes: u64,
    pub options: QuadOptions,
    pub features: FeatureSettings,
}

struct Layout {
    lines: Lines,
    quads: usize,
    faces: usize,
}

fn extract_draft(
    m: &RawMesh,
    surface: Option<Surface>,
    key: DraftKey,
    cancel: &AtomicBool,
) -> Result<Layout, &'static str> {
    let active = m.active_object();
    if !m.object_visible(active) || m.object_locked(active) {
        return Err("Select a visible, unlocked object");
    }
    let s = surface.unwrap_or_else(|| Surface::build(m));
    if cancel.load(Ordering::Relaxed) {
        return Err("Draft dismissed");
    }
    let DirectionField {
        samples,
        mut directions,
        mut creases,
    } = DirectionField::build(m, &s, key.features);
    if !m.pole_actions().is_empty() {
        pin_field(&s, m, &samples, &mut directions, None)?;
    }
    let mut poles = pole_targets(m.pole_actions());
    drop(samples);
    drop(s);
    // Guides and pins refer to full-mesh anchors. Scope only after solving.
    // scope::extract visits live faces in original display order.
    let scoped = if forge_mesh::scope::scope_target(m).is_some() {
        Some(forge_mesh::scope::extract(m, active).ok_or("Empty active object")?)
    } else {
        None
    };
    if let Some(sc) = &scoped {
        let local = scope_field(m, sc, &mut directions, &mut creases);
        poles = poles
            .into_iter()
            .filter_map(|(v, k)| {
                let i = local[v as usize];
                (i != u32::MAX).then_some((i, k))
            })
            .collect();
    }
    let mesh = scoped.as_ref().map_or(m, |sc| sc.mesh());
    let result =
        forge_remesh::quad::draft(mesh, key.options, &directions, &creases, &poles, cancel)?;
    if cancel.load(Ordering::Relaxed) {
        return Err("Draft dismissed");
    }
    if result.quads == 0 {
        return Err("No draft quads at this target");
    }
    Ok(layout_edges(mesh, &result))
}

fn layout_edges(mesh: &RawMesh, result: &forge_remesh::quad::QuadRemeshed) -> Layout {
    let point = |v: u32| {
        let i = v as usize;
        let p = if i < mesh.vertex_count() {
            mesh.positions()[i]
        } else {
            result.edit.added_points[i - mesh.vertex_count()]
        };
        DVec3::from_array(p.map(f64::from))
    };
    let mut seen = std::collections::HashSet::new();
    let mut lines = Vec::new();
    for face in &result.edit.added_faces {
        for (&a, &b) in face.iter().zip(face.iter().cycle().skip(1)) {
            if a != b && seen.insert(forge_mesh::raw::edge_key(a, b)) {
                lines.push([point(a), point(b)]);
            }
        }
    }
    Layout {
        lines,
        quads: result.quads,
        faces: result.faces,
    }
}

struct DraftJob {
    key: DraftKey,
    stop: Arc<AtomicBool>,
    receive: Receiver<Result<Layout, &'static str>>,
}

/// A draft is only an overlay. A changed key invalidates the result but
/// never schedules work. An explicit Enter is the only scheduling event.
#[derive(Default)]
pub struct Draft {
    requested: Option<DraftKey>,
    job: Option<DraftJob>,
    layout: Option<Layout>,
    error: Option<&'static str>,
}

impl Draft {
    pub fn active(&self) -> bool {
        self.requested.is_some()
    }
    pub fn lines(&self) -> Option<&[[DVec3; 2]]> {
        self.layout.as_ref().map(|l| l.lines.as_slice())
    }
    pub fn dismiss(&mut self) {
        if let Some(job) = &self.job {
            job.stop.store(true, Ordering::Relaxed);
        }
        self.requested = None;
        self.layout = None;
        self.error = None;
    }
    pub fn panel(&self, ui: &mut Ui) {
        if let Some(l) = &self.layout {
            ui.label(format!("Draft · {} quads · {} faces", l.quads, l.faces));
            ui.weak("Enter rebuilds · Escape dismisses");
        } else if let Some(error) = self.error {
            ui.label(error);
        } else if self.requested.is_some() {
            ui.label("Extracting draft… · Escape dismisses");
        } else {
            ui.weak("Enter draws a draft using Features, Paths and poles.");
        }
    }
    pub fn update(
        &mut self,
        input: Option<(&RawMesh, Option<&Surface>, DraftKey)>,
        enter: bool,
        escape: bool,
        ctx: &egui::Context,
    ) -> bool {
        let key = input.map(|(_, _, k)| k);
        let mut dirty = false;
        if escape || self.requested != key && self.requested.is_some() {
            dirty = self.layout.is_some();
            self.dismiss();
        }
        if enter && !escape && key.is_some() {
            self.dismiss();
            self.requested = key;
            dirty = true;
        }
        if let Some(job) = &self.job {
            let result = job.receive.try_recv();
            if matches!(result, Err(TryRecvError::Empty)) {
                return dirty;
            }
            if self.requested == Some(job.key) && !job.stop.load(Ordering::Relaxed) {
                match result {
                    Ok(Ok(layout)) => self.layout = Some(layout),
                    Ok(Err(reason)) => self.error = Some(reason),
                    Err(_) => self.error = Some("Draft worker stopped"),
                }
                dirty = true;
                ctx.request_repaint();
            }
            self.job = None;
        }
        if self.requested.is_some()
            && self.layout.is_none()
            && self.error.is_none()
            && let Some((mesh, surface, key)) = input
        {
            let m = mesh.clone();
            let surface = surface.cloned();
            let stop = Arc::new(AtomicBool::new(false));
            let cancel = stop.clone();
            let (send, receive) = mpsc::channel();
            let repaint = ctx.clone();
            std::thread::spawn(move || {
                let result = extract_draft(&m, surface, key, &cancel);
                let _ = send.send(result);
                repaint.request_repaint();
            });
            self.job = Some(DraftJob { key, stop, receive });
            ctx.request_repaint();
        }
        dirty
    }
}

type Spans = Vec<Vec<DVec3>>;

#[derive(Default)]
pub struct Paths {
    pub open: bool,
    pub move_poles: bool,
    drag_pole: Option<(u32, bool)>,
    staged: Option<PoleAction>,
    pub preview: Preview,
    pub pending: Option<Edit>,
    mode: Mode,
    active: Option<usize>,
    drawing: Vec<GuidePoint>,
    moving: Option<(usize, Guide)>,
    spacing: Spacer,
    dragging: bool,
    closed: bool,
    pub reach: f64,
    cache: Vec<(usize, Spans)>,
    revision: Option<(u64, u64)>,
    notice: Option<&'static str>,
}

impl Paths {
    pub fn editing(&self) -> bool {
        self.open
            && (!self.drawing.is_empty()
                || self.dragging
                || self.moving.is_some()
                || self.drag_pole.is_some()
                || self.staged.is_some()
                || self.preview.proposal.is_some())
    }

    pub fn invalidate(&mut self) {
        self.preview.clear();
        self.cancel();
        self.pending = None;
        self.revision = None;
        self.active = None;
        self.cache.clear();
    }

    fn cancel(&mut self) {
        self.staged = None;
        self.drag_pole = None;
        self.preview.proposal = None;
        self.drawing.clear();
        self.moving = None;
        self.spacing = Spacer::default();
        self.dragging = false;
        self.notice = None;
    }

    pub fn sync(&mut self, m: Option<&RawMesh>, s: Option<&Surface>, key: (u64, u64)) {
        if !self.open || self.revision != Some(key) {
            self.cancel();
            self.cache.clear();
            self.revision = None;
        }
        if !self.open || self.revision.is_some() {
            return;
        }
        if let (Some(m), Some(s)) = (m, s) {
            self.cache = m
                .guides()
                .iter()
                .enumerate()
                .filter_map(|(i, g)| Some((i, curve(s, m, g)?)))
                .collect();
            if !self.cache.iter().any(|(i, _)| Some(*i) == self.active) {
                self.active = None;
            }
            if !self.move_poles
                && self.mode == Mode::Edit
                && let Some(index) = self.active
            {
                self.reach = m.guides()[index].reach;
            }
            self.revision = Some(key);
        }
    }

    fn select(&mut self, m: &RawMesh, index: usize) {
        self.cancel();
        self.active = Some(index);
        self.mode = Mode::Edit;
        self.reach = m.guides()[index].reach;
    }

    fn store(&mut self, m: &RawMesh, s: &Surface, index: usize, g: Guide) {
        if curve(s, m, &g).is_none() {
            self.notice = Some("Use distinct points on one surface.");
            return;
        }
        let edit = change(m, index, Some(g));
        self.cancel();
        if !edit.is_empty() {
            self.pending = Some(edit);
        }
        self.active = Some(index);
    }
    fn finish(&mut self, m: &RawMesh, s: &Surface) {
        if self.drawing.len() < if self.closed { 3 } else { 2 } {
            self.notice = Some("An open path needs two points, a loop needs three.");
            return;
        }
        if self.closed
            && self.drawing.len() > 3
            && position(m, self.drawing[0]) == position(m, *self.drawing.last().unwrap())
        {
            self.drawing.pop();
        }
        let g = Guide {
            points: self.drawing.clone(),
            closed: self.closed,
            reach: self.reach,
        };
        self.store(m, s, m.guides().len(), g);
    }

    pub fn panel(
        &mut self,
        ui: &mut Ui,
        m: &RawMesh,
        s: &Surface,
        features: &[([u32; 2], forge_field::features::Source)],
    ) {
        ui.checkbox(&mut self.preview.enabled, "Direction Preview")
            .on_hover_text("Show predicted quad directions using Features and finished paths.");
        if !self.move_poles {
            ui.checkbox(&mut self.preview.show_poles,"Show Poles")
           .on_hover_text("Predict three-edge and five-edge poles on the active surface. Zoom in to separate nearby markers.");
        }
        if self.preview.enabled || self.preview.show_poles {
            if self.preview.failed {
                ui.label("Direction preview failed");
            } else if self.preview.worker.is_some() {
                ui.label("Calculating directions…");
            } else if self.preview.show_poles && self.preview.shown.is_some_and(|k| k.poles) {
                ui.label("Predicted poles");
                ui.horizontal_wrapped(|ui| {
                    ui.colored_label(
                        THREE,
                        format!("T · 3-edge ({})", self.preview.markers.three.len()),
                    );
                    ui.colored_label(
                        FIVE,
                        format!("F · 5-edge ({})", self.preview.markers.five.len()),
                    );
                });
            }
        }
        if let Some(message) = self.preview.error {
            ui.label(message);
        }
        if self.move_poles {
            ui.label("Drag to a vertex to pin, or onto an opposite pole to cancel the pair. Enter solves. Escape discards.");
            if let Some(text) = self.notice {
                ui.label(text);
            }
            ui.weak("Poles can be moved or cancelled in pairs. A single pole cannot be deleted.");
            return;
        }
        let old = self.mode;
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.mode, Mode::Freehand, "Freehand");
            ui.selectable_value(&mut self.mode, Mode::Points, "Points");
            ui.selectable_value(&mut self.mode, Mode::Edit, "Edit");
        });
        if self.mode != old {
            self.cancel();
            if self.mode == Mode::Edit
                && let Some(i) = self.active.or_else(|| self.cache.last().map(|x| x.0))
            {
                self.select(m, i);
            }
        }
        ui.horizontal(|ui| {
            ui.label("Reach (mm)");
            ui.add(
                egui::DragValue::new(&mut self.reach)
                    .range(0.001..=1_000_000.)
                    .speed(0.),
            );
        });
        if self.mode == Mode::Edit {
            let mut selected = self.active;
            egui::ComboBox::from_id_salt("path_list")
                .selected_text(
                    selected.map_or_else(|| "Select Path".into(), |i| format!("Path {}", i + 1)),
                )
                .show_ui(ui, |ui| {
                    for (i, _) in &self.cache {
                        ui.selectable_value(&mut selected, Some(*i), format!("Path {}", i + 1));
                    }
                });
            if selected != self.active
                && let Some(i) = selected
            {
                self.select(m, i);
            }
            if let Some(i) = self.active
                && let Some(g) = m.guides().get(i)
            {
                let mut updated = g.clone();
                if ui.checkbox(&mut updated.closed, "Closed").changed() {
                    self.store(m, s, i, updated);
                }
                if ui.button("Set Reach").clicked() {
                    self.store(
                        m,
                        s,
                        i,
                        Guide {
                            reach: self.reach,
                            ..g.clone()
                        },
                    );
                }
                if ui.button("Delete Path").clicked() {
                    self.cancel();
                    self.pending = Some(change(m, i, None));
                    self.active = None;
                }
                ui.weak("Drag a point to move it. Click a line to insert. Right-click a point to remove it.");
            } else {
                ui.weak("Choose a path to edit.");
            }
        } else {
            ui.checkbox(&mut self.closed, "Closed");
            if self.mode == Mode::Points {
                ui.weak("Click points on the surface. Enter finishes. Esc cancels.");
                ui.horizontal(|ui| {
                    if ui.button("Finish").clicked() {
                        self.finish(m, s);
                    }
                    if ui.button("Cancel").clicked() {
                        self.cancel();
                    }
                });
            } else {
                ui.weak("Drag on the surface. Esc cancels.");
            }
            ui.horizontal_wrapped(|ui| {
                let selected = ui
                    .button("From Selection")
                    .on_hover_text("One selected edge chain or loop")
                    .clicked();
                let crease = ui
                    .add_enabled(!features.is_empty(), egui::Button::new("From Crease"))
                    .on_hover_text("Follow a selected feature up to each junction")
                    .on_disabled_hover_text("Show Features first")
                    .clicked();
                if selected || crease {
                    let edges = crease.then(|| features.iter().map(|x| x.0).collect::<Vec<_>>());
                    match from_edges(s, m, edges.as_deref(), self.reach) {
                        Ok(g) => self.store(m, s, m.guides().len(), g),
                        Err(reason) => self.notice = Some(reason),
                    }
                }
            });
        }
        if let Some(msg) = self.notice {
            ui.weak(msg);
        }
        if self.pending.is_some() {
            ui.ctx().request_repaint();
        }
    }

    pub fn take_pin_edit(&mut self) -> Option<Edit> {
        let pin = self.preview.accepted.take()?;
        self.staged = None;
        self.notice = None;
        Some(Edit {
            pin: Some(pin),
            ..Default::default()
        })
    }

    fn pole_input(&mut self, c: &Canvas, ui: &Ui, r: &Response, m: &RawMesh, s: &Surface) {
        if self.preview.worker.is_some() || self.preview.proposal.is_some() {
            return;
        }
        if r.drag_started_by(PointerButton::Primary) {
            self.staged = None;
            self.preview.error = None;
            self.notice = None;
            self.drag_pole = ui
                .input(|i| i.pointer.press_origin())
                .and_then(|p| self.preview.markers.pick(c, p));
        }
        if let Some((source, positive)) = self.drag_pole {
            self.notice = None;
            self.staged = r.interact_pointer_pos().and_then(|p| {
                // Marker tips stand off the mesh, so test them before the
                // surface under the pointer. Never infer a pair from a miss.
                if let Some((target, sign)) = self.preview.markers.pick(c, p)
                    && target != source
                {
                    if positive == sign {
                        self.notice = Some("Choose a pole of the opposite type.");
                        return None;
                    }
                    return Some(PoleAction::Cancel(PolePin {
                        source,
                        target,
                        positive,
                    }));
                }
                let hit = c.brush_hit(p)?;
                let target = forge_field::guides::pole_corner(s, m, hit.triangle, hit.point)?;
                Some(PoleAction::Move(PolePin {
                    source,
                    target,
                    positive,
                }))
            });
            if r.drag_stopped_by(PointerButton::Primary) || !ui.input(|i| i.pointer.primary_down())
            {
                self.drag_pole = None;
                self.notice = Some(match self.staged {
                    Some(PoleAction::Cancel(_)) => "Press Enter to cancel both poles.",
                    Some(PoleAction::Move(_)) => "Press Enter to solve.",
                    None => self.notice.unwrap_or("Drop on the active surface."),
                });
            }
        }
        if self.drag_pole.is_none()
            && !ui.ctx().egui_wants_keyboard_input()
            && ui.input(|i| i.key_pressed(Key::Enter))
        {
            self.preview.error = None;
            self.notice = None;
            if let Some(pin) = self.staged.take() {
                self.preview.proposal = Some(pin);
            } else {
                self.preview.shown = None;
            }
            ui.ctx().request_repaint();
        }
    }

    pub fn input(&mut self, c: &Canvas, ui: &Ui, r: &Response) {
        let (Some(m), Some(s)) = (c.mesh(), c.brush.surface.as_ref()) else {
            return;
        };
        if !ui.input(|i| i.focused) || ui.input(|i| i.key_pressed(Key::Escape)) {
            self.cancel();
            return;
        }
        if self.move_poles {
            self.pole_input(c, ui, r, m, s);
            return;
        }
        let primary = PointerButton::Primary;
        let pick = |p| {
            let h = c.brush_hit(p)?;
            anchor(s, m, h.triangle, h.point)
        };
        if self.mode == Mode::Edit {
            self.edit_input(c, ui, r, m, s);
            return;
        }
        if self.mode == Mode::Points {
            if r.clicked_by(primary)
                && let Some(p) = r.interact_pointer_pos().and_then(pick)
            {
                self.append(m, s, p);
            }
            if !ui.ctx().egui_wants_keyboard_input() && ui.input(|i| i.key_pressed(Key::Enter)) {
                self.finish(m, s);
            }
        } else {
            let mut samples = Vec::new();
            if r.drag_started_by(primary) {
                self.cancel();
                self.dragging = true;
                if let Some(p) = ui.input(|i| i.pointer.press_origin()) {
                    self.spacing.push(p, 14., &mut samples);
                }
            }
            if self.dragging && (r.dragged_by(primary) || r.drag_stopped_by(primary)) {
                let motion = crate::brush::pointer_samples(ui);
                for p in motion {
                    self.spacing.push(p, 14., &mut samples);
                }
                if let Some(p) = r.interact_pointer_pos() {
                    self.spacing.push(p, 14., &mut samples);
                    if r.drag_stopped_by(primary) {
                        samples.push(p);
                    }
                }
                for p in samples {
                    if let Some(a) = pick(p) {
                        self.append(m, s, a);
                    }
                }
                if r.drag_stopped_by(primary) {
                    self.dragging = false;
                    self.finish(m, s);
                    self.drawing.clear();
                }
            }
        }
    }

    fn append(&mut self, m: &RawMesh, s: &Surface, p: GuidePoint) {
        if let Some(&last) = self.drawing.last() {
            if !connected(s, last, p) {
                self.notice = Some("Stay on one connected surface.");
                return;
            }
            if position(m, last) == position(m, p) {
                return;
            }
        }
        self.notice = None;
        self.drawing.push(p);
    }

    fn edit_input(&mut self, c: &Canvas, ui: &Ui, r: &Response, m: &RawMesh, s: &Surface) {
        let Some(i) = self.active else {
            return;
        };
        let Some(g) = m.guides().get(i) else {
            return;
        };
        let pick = |p| {
            let h = c.brush_hit(p)?;
            anchor(s, m, h.triangle, h.point)
        };
        let handle = |p: Pos2| {
            g.points
                .iter()
                .enumerate()
                .filter_map(|(j, &a)| {
                    let d = c.project(position(m, a)?)?.distance(p);
                    (d <= 8.).then_some((j, d))
                })
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|v| v.0)
        };
        let primary = PointerButton::Primary;
        if r.drag_started_by(primary)
            && let Some(j) = ui.input(|i| i.pointer.press_origin()).and_then(handle)
        {
            self.moving = Some((j, g.clone()));
        }
        if let Some((j, updated)) = &mut self.moving {
            if let Some(p) = r.interact_pointer_pos().and_then(pick)
                && connected(s, g.points[*j], p)
            {
                updated.points[*j] = p;
            }
            if r.drag_stopped_by(primary) {
                let (_, updated) = self.moving.take().unwrap();
                self.store(m, s, i, updated);
            }
            return;
        }
        let Some(p) = r.interact_pointer_pos() else {
            return;
        };
        if r.clicked_by(PointerButton::Secondary)
            && let Some(j) = handle(p)
        {
            let mut updated = g.clone();
            updated.points.remove(j);
            self.store(m, s, i, updated);
        } else if r.clicked_by(primary)
            && handle(p).is_none()
            && let Some(a) = pick(p)
        {
            let mut nearest = None;
            let mut limit = 7.;
            for (id, lines) in &self.cache {
                for (j, line) in lines.iter().enumerate() {
                    for pair in line.windows(2) {
                        if let (Some(x), Some(y)) = (c.project(pair[0]), c.project(pair[1])) {
                            let d = segment_distance(p, x, y);
                            if d < limit {
                                limit = d;
                                nearest = Some((*id, j));
                            }
                        }
                    }
                }
            }
            if let Some((index, j)) = nearest {
                if index != i {
                    self.select(m, index);
                } else {
                    let mut updated = g.clone();
                    updated.points.insert(j + 1, a);
                    self.store(m, s, i, updated);
                }
            }
        }
    }

    pub fn draw(&self, c: &Canvas, ui: &Ui) {
        let (Some(m), Some(s)) = (c.mesh(), c.brush.surface.as_ref()) else {
            return;
        };
        let painter = ui.painter_at(c.rect());
        if self.preview.show_poles {
            self.preview.markers.draw(c, ui);
            if self.move_poles {
                let project = |v: u32| {
                    c.project(DVec3::from_array(
                        m.positions().get(v as usize)?.map(f64::from),
                    ))
                };
                for pin in m.pins() {
                    let group = if pin.positive {
                        &self.preview.markers.three
                    } else {
                        &self.preview.markers.five
                    };
                    if let Some(&(point, _, _)) = group.iter().find(|v| v.2 == pin.target)
                        && let Some(p) = project(pin.target)
                        && c.pole_visible(point)
                    {
                        painter.circle_stroke(p, 5., Stroke::new(1.5, Color32::WHITE));
                    }
                }
                if let Some(action) = self.staged.or(self.preview.proposal)
                    && let pin = action.endpoints()
                    && let (Some(a), Some(b)) = (project(pin.source), project(pin.target))
                {
                    if matches!(action, PoleAction::Cancel(_)) {
                        painter.circle_stroke(a, 6., Stroke::new(2., Color32::YELLOW));
                    }
                    painter.line_segment([a, b], Stroke::new(1.5, Color32::YELLOW));
                    painter.circle_stroke(b, 6., Stroke::new(2., Color32::YELLOW));
                }
            }
        }
        let draw = |lines: &Spans, active: bool| {
            let color = if active {
                Color32::from_rgb(255, 167, 35)
            } else {
                Color32::from_rgb(30, 218, 231)
            };
            for line in lines {
                let points: Vec<_> = line.iter().filter_map(|&v| c.project(v)).collect();
                if points.len() > 1 {
                    painter.add(egui::Shape::line(
                        points.clone(),
                        Stroke::new(4., Color32::BLACK),
                    ));
                    painter.add(egui::Shape::line(points, Stroke::new(2., color)));
                }
            }
        };
        let handles = |points: &[GuidePoint]| {
            for &a in points {
                if let Some(p) = position(m, a).and_then(|v| c.project(v)) {
                    painter.circle(p, 4., Color32::WHITE, Stroke::new(1.5, Color32::BLACK));
                }
            }
        };
        for (id, lines) in &self.cache {
            let active = Some(*id) == self.active;
            if active && let Some((_, updated)) = &self.moving {
                if let Some(temp) = curve(s, m, updated) {
                    draw(&temp, true);
                }
                handles(&updated.points);
            } else {
                draw(lines, active);
                if active && self.mode == Mode::Edit {
                    handles(&m.guides()[*id].points);
                }
            }
        }
        if !self.drawing.is_empty() {
            let draft = Guide {
                points: self.drawing.clone(),
                closed: self.closed && self.drawing.len() > 2,
                reach: self.reach,
            };
            if let Some(temp) = curve(s, m, &draft) {
                draw(&temp, true);
            }
            handles(&draft.points);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{Context, Event, Modifiers, RawInput, Rect, pos2};
    use forge_mesh::{history::History, test_meshes::quad_box};

    #[test]
    fn canvas_gestures_preview_cancel_and_commit_once() {
        let ctx = Context::default();
        let mut c = Canvas::new(None);
        let mut h = History::default();
        let rect = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        let frame = |c: &mut Canvas, h: &mut History, events| {
            c.prepare_brush(h, Default::default(), &ctx);
            let mut out = ctx.run_ui(
                RawInput {
                    screen_rect: Some(rect),
                    focused: true,
                    events,
                    ..Default::default()
                },
                |ui| c.ui(ui),
            );
            out.textures_delta.clear();
            if let Some(edit) = c.guides.pending.take() {
                c.edit_marks(|mesh| {
                    h.apply(mesh, edit);
                    true
                });
            }
        };
        frame(&mut c, &mut h, vec![]);
        c.set_mesh(quad_box(2.));
        c.toggle_paths(6.);
        let a = pos2(225., 250.);
        let b = pos2(275., 250.);
        let end = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while c.brush_hit(a).is_none() {
            assert!(std::time::Instant::now() < end);
            frame(&mut c, &mut h, vec![]);
        }
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        let key = |key| Event::Key {
            key,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: Modifiers::NONE,
        };
        for cancel in [true, false] {
            frame(
                &mut c,
                &mut h,
                vec![Event::PointerMoved(a), button(a, true)],
            );
            frame(&mut c, &mut h, vec![Event::PointerMoved(b)]);
            assert!(!c.guides.drawing.is_empty());
            if cancel {
                frame(&mut c, &mut h, vec![key(Key::Escape)]);
            }
            frame(&mut c, &mut h, vec![button(b, false)]);
            assert_eq!(h.can_undo(), !cancel);
        }
        assert_eq!(h.changes(), 1);
        assert_eq!(c.mesh().unwrap().guides()[0].reach, 6.);
        assert!(c.brush.map().is_none());
        c.guides.mode = Mode::Points;
        for p in [a, b] {
            frame(
                &mut c,
                &mut h,
                vec![Event::PointerMoved(p), button(p, true)],
            );
            frame(&mut c, &mut h, vec![button(p, false)]);
        }
        frame(&mut c, &mut h, vec![key(Key::Enter)]);
        assert_eq!(c.mesh().unwrap().guides().len(), 2);
        assert_eq!(h.changes(), 2);
        frame(&mut c, &mut h, vec![]);
        c.guides.mode = Mode::Edit;
        let to = a + egui::vec2(0., 25.);
        frame(
            &mut c,
            &mut h,
            vec![Event::PointerMoved(a), button(a, true)],
        );
        frame(&mut c, &mut h, vec![Event::PointerMoved(to)]);
        assert_eq!(h.changes(), 2);
        frame(&mut c, &mut h, vec![button(to, false)]);
        assert_eq!(h.changes(), 3);
        let m = c.mesh().unwrap();
        assert!(
            c.project(position(m, m.guides()[1].points[0]).unwrap())
                .unwrap()
                .distance(to)
                < 0.01
        );

        frame(&mut c, &mut h, vec![]);
        let middle = to.lerp(b, 0.5);
        frame(
            &mut c,
            &mut h,
            vec![Event::PointerMoved(middle), button(middle, true)],
        );
        frame(&mut c, &mut h, vec![button(middle, false)]);
        assert_eq!(c.mesh().unwrap().guides()[1].points.len(), 3);
        let right = |pressed| Event::PointerButton {
            pos: middle,
            button: PointerButton::Secondary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        frame(&mut c, &mut h, vec![right(true)]);
        frame(&mut c, &mut h, vec![right(false)]);
        assert_eq!(c.mesh().unwrap().guides()[1].points.len(), 2);
        assert_eq!(h.changes(), 5);
    }

    #[test]
    fn direction_worker_rejects_replaced_mesh_and_clears_on_close() {
        let ctx = Context::default();
        let h = History::default();
        let mut p = Preview {
            enabled: true,
            ..Default::default()
        };
        let mesh = quad_box(2.);
        let s = Surface::build(&mesh);
        let input = Some((&mesh, &s));
        p.update(input, 1, &h, Default::default(), &ctx);
        assert!(p.worker.is_some());
        let end = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while p.shown.is_none() {
            p.update(input, 2, &h, Default::default(), &ctx);
            assert!(std::time::Instant::now() < end);
            std::thread::yield_now();
        }
        assert_eq!(p.shown.unwrap().shape, 2);
        assert_eq!(p.lines.len(), mesh.triangle_count() * 2);
        assert!(p.update(None, 2, &h, Default::default(), &ctx));
        assert!(p.lines.is_empty());
    }

    // Split corners like STL. Every sector owns all three of its indices.
    fn fan(m: &mut RawMesh, x: f32, steps: usize) {
        for i in 0..steps {
            let p = m.vertex_count() as u32;
            m.add_vertex([x, 0., 0.]);
            for k in [i, (i + 1) % 8] {
                let (y, dx) = (std::f32::consts::FRAC_PI_4 * k as f32).sin_cos();
                m.add_vertex([x + dx, y, 0.]);
            }
            m.add_face(&[p, p + 1, p + 2]);
        }
    }

    fn winding(m: &RawMesh, turns: i32) -> Markers {
        let s = Surface::build(m);
        let samples = forge_field::guides::samples(&s, m, &[]);
        let q: Vec<_> = (0..m.triangle_count())
            .map(|i| {
                // Alternate equivalent axes so representation changes cannot
                // create false positives or flip a pole's sign.
                let angle = (turns as f64 * (i % 8) as f64 / 8. + (i % 4) as f64)
                    * std::f64::consts::FRAC_PI_2;
                let (y, x) = angle.sin_cos();
                DVec3::new(x, y, 0.)
            })
            .collect();
        Markers::detect(&s, m, &samples, &q)
    }

    #[test]
    fn pole_winding_distinguishes_three_five_and_regular_on_stl() {
        let mut m = RawMesh::new("split");
        fan(&mut m, 0., 8);
        for (turns, three, five) in [
            (1, 1, 0),
            (-1, 0, 1),
            (0, 0, 0),
            (2, 0, 0),
            (3, 0, 0),
            (4, 0, 0),
        ] {
            let p = winding(&m, turns);
            assert_eq!(
                (p.three.len(), p.five.len()),
                (three, five),
                "turns {turns}"
            );
        }
    }

    #[test]
    fn poles_require_one_complete_unlocked_fan() {
        let mut m = RawMesh::new("separate");
        fan(&mut m, 0., 8);
        fan(&mut m, 4., 7);
        let p = winding(&m, 1);
        assert_eq!(p.three.len(), 1);
        assert_eq!(p.three[0].0, DVec3::ZERO);
        m.set_object_locked(m.active_object(), true);
        assert!(winding(&m, 1).three.is_empty());
        m.set_object_locked(m.active_object(), false);
        fan(&mut m, 0., 1);
        assert!(winding(&m, 1).three.is_empty());
    }

    #[test]
    fn pole_worker_counts_box_corners_without_hatches_then_clears() {
        let ctx = Context::default();
        let h = History::default();
        let mut p = Preview {
            show_poles: true,
            ..Default::default()
        };
        let m = quad_box(2.);
        let s = Surface::build(&m);
        let input = Some((&m, &s));
        let settings = FeatureSettings {
            angle: 30.,
            ..Default::default()
        };
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while p.shown.is_none() {
            p.update(input, 1, &h, settings, &ctx);
            assert!(std::time::Instant::now() < deadline);
            std::thread::yield_now();
        }
        assert_eq!(p.markers.three.len(), 8);
        assert!(p.markers.five.is_empty());
        assert!(p.lines.is_empty());
        p.show_poles = false;
        assert!(p.update(input, 1, &h, settings, &ctx));
        assert!(p.markers.three.is_empty());
    }

    fn sheet(m: &mut RawMesh, z: f32) {
        let start = m.vertex_count() as u32;
        for y in -4..=4 {
            for x in -4..=4 {
                m.add_vertex([x as f32, y as f32, z]);
            }
        }
        for y in 0..8 {
            for x in 0..8 {
                let a = start + 9 * y + x;
                m.add_face(&[a, a + 1, a + 10, a + 9]);
            }
        }
    }
    fn vortex(m: &RawMesh, positive: bool, offset: f64) -> Vec<DVec3> {
        m.display_triangles()
            .map(|(_, ids)| {
                let p = ids
                    .map(|v| DVec3::from_array(m.positions()[v as usize].map(f64::from)))
                    .into_iter()
                    .sum::<DVec3>()
                    / 3.;
                let theta = p.y.atan2(p.x) * if positive { 0.25 } else { -0.25 } + offset;
                DVec3::new(theta.cos(), theta.sin(), 0.)
            })
            .collect()
    }

    #[test]
    fn final_five_pole_move() {
        let mut m = RawMesh::new("five");
        sheet(&mut m, 0.);
        let s = Surface::build(&m);
        let f = forge_field::guides::samples(&s, &m, &[]);
        let target = 41;
        let mut q = vortex(&m, false, 0.);
        let pin = PolePin {
            source: 40,
            target,
            positive: false,
        };
        pin_field(&s, &m, &f, &mut q, Some(PoleAction::Move(pin))).unwrap();
        let mut opt = draft_key().options;
        opt.target = forge_remesh::quad::QuadTarget::Length(1.35);
        let field = forge_remesh::quad::GuideField {
            directions: q,
            creases: vec![],
            poles: pole_targets(&[PoleAction::Move(pin)]),
        };
        let r = forge_remesh::quad::guided_remesh(&m, opt, false, field).unwrap();
        let at = DVec3::from_array(m.positions()[target as usize].map(f64::from));
        assert_eq!(
            layout_edges(&m, &r)
                .lines
                .iter()
                .filter(|line| line.contains(&at))
                .count(),
            5
        );
    }

    #[test]
    fn pole_move_changes_field_replays_and_undoes() {
        for positive in [true, false] {
            let mut m = RawMesh::new("patch");
            sheet(&mut m, 0.);
            let s = Surface::build(&m);
            let f = forge_field::guides::samples(&s, &m, &[]);
            let mut h = History::default();
            let original = m.clone();
            let mut q = vortex(&m, positive, 0.);
            let before = q.clone();
            let pin = PolePin {
                source: 40,
                target: 42,
                positive,
            };
            let (_, change) = pin_field(&s, &m, &f, &mut q, Some(PoleAction::Move(pin))).unwrap();
            assert_ne!(q, before);
            let detect = |m: &RawMesh, q: &[DVec3]| Markers::detect(&s, m, &f, q).indices();
            assert_eq!(
                detect(&m, &q).into_iter().collect::<Vec<_>>(),
                [(42, positive)]
            );
            h.apply(
                &mut m,
                Edit {
                    pin: change,
                    ..Default::default()
                },
            );
            assert_eq!(m.positions(), original.positions());
            let mut again = vortex(&m, positive, 0.32);
            pin_field(&s, &m, &f, &mut again, None).unwrap();
            assert_eq!(detect(&m, &again), detect(&m, &q));
            assert!(h.undo(&mut m));
            assert_eq!(m, original);
            assert!(h.redo(&mut m));
            assert_eq!(m.pins(), &[pin]);
            let mut q = vortex(&m, positive, 0.);
            let (_, change) = pin_field(
                &s,
                &m,
                &f,
                &mut q,
                Some(PoleAction::Move(PolePin {
                    source: 42,
                    target: 41,
                    positive,
                })),
            )
            .unwrap();
            h.apply(
                &mut m,
                Edit {
                    pin: change,
                    ..Default::default()
                },
            );
            assert_eq!(m.pins(), &[PolePin { target: 41, ..pin }]);
            assert!(h.undo(&mut m));
            assert_eq!(m.pins(), &[pin]);
        }
    }

    #[test]
    fn pole_move_rejects_other_sheet_border_and_feature_cut() {
        let mut m = RawMesh::new("two");
        sheet(&mut m, 0.);
        sheet(&mut m, 0.01);
        let s = Surface::build(&m);
        let edges: Vec<_> = (0..8)
            .map(|i| ([5 + i * 9, 14 + i * 9], forge_field::features::Source::Tag))
            .collect();
        let f = forge_field::guides::samples(&s, &m, &edges);
        for target in [0, 41, 42, 120] {
            let mut q = vortex(&m, true, 0.);
            let before = q.clone();
            assert!(
                pin_field(
                    &s,
                    &m,
                    &f,
                    &mut q,
                    Some(PoleAction::Move(PolePin {
                        source: 40,
                        target,
                        positive: true
                    }))
                )
                .is_err()
            );
            assert_eq!(q, before);
        }
    }

    fn pair_angle(p: DVec3) -> f64 {
        0.25 * (p.y.atan2(p.x + 2.) - p.y.atan2(p.x - 2.))
    }
    fn pair_field(m: &RawMesh) -> Vec<DVec3> {
        m.display_triangles()
            .map(|(_, ids)| {
                let p = ids
                    .map(|v| DVec3::from_array(m.positions()[v as usize].map(f64::from)))
                    .into_iter()
                    .sum::<DVec3>()
                    / 3.;
                let theta = pair_angle(p);
                DVec3::new(theta.cos(), theta.sin(), 0.)
            })
            .collect()
    }

    #[test]
    fn pole_pair_replays_in_both_directions_and_restores_pins() {
        for positive in [true, false] {
            let mut m = RawMesh::new("pairs");
            sheet(&mut m, 0.);
            sheet(&mut m, 0.1);
            let s = Surface::build(&m);
            let f = forge_field::guides::samples(&s, &m, &[]);
            let mut h = History::default();
            let base = pair_field(&m);
            let solve = |m: &RawMesh, proposal| {
                let mut q = base.clone();
                let (markers, change) = pin_field(&s, m, &f, &mut q, proposal).unwrap();
                assert_eq!(markers.indices(), Markers::detect(&s, m, &f, &q).indices());
                (markers.indices(), change)
            };
            for (source, target, positive) in [(38, 39, true), (42, 41, false), (119, 120, true)] {
                let (_, pin) = solve(
                    &m,
                    Some(PoleAction::Move(PolePin {
                        source,
                        target,
                        positive,
                    })),
                );
                h.apply(
                    &mut m,
                    Edit {
                        pin,
                        ..Default::default()
                    },
                );
            }
            let before = m.clone();
            let (source, target) = if positive { (39, 41) } else { (41, 39) };
            let (after, pin) = solve(
                &m,
                Some(PoleAction::Cancel(PolePin {
                    source,
                    target,
                    positive,
                })),
            );
            assert_eq!(
                after.into_iter().collect::<Vec<_>>(),
                [(120, true), (123, false)]
            );
            h.apply(
                &mut m,
                Edit {
                    pin,
                    ..Default::default()
                },
            );
            assert_eq!(m.pins(), &before.pins()[2..]);
            let replay = solve(&m, None).0;
            assert_eq!(replay.len(), 2);
            assert!(h.undo(&mut m));
            assert_eq!(m, before);
            assert_eq!(solve(&m, None).0.len(), 4);
            assert!(h.redo(&mut m));
            assert_eq!(solve(&m, None).0, replay);
            assert_eq!(m.positions(), before.positions());
        }
    }

    #[test]
    fn pole_pair_preserves_a_third_pole_on_the_same_sheet() {
        let mut m = RawMesh::new("three singularities");
        sheet(&mut m, 0.);
        let s = Surface::build(&m);
        let f = forge_field::guides::samples(&s, &m, &[]);
        let mut q = m
            .display_triangles()
            .map(|(_, ids)| {
                let p = ids
                    .map(|v| DVec3::from_array(m.positions()[v as usize].map(f64::from)))
                    .into_iter()
                    .sum::<DVec3>()
                    / 3.;
                let theta = pair_angle(p) + 0.25 * (p.y - 3.).atan2(p.x);
                DVec3::new(theta.cos(), theta.sin(), 0.)
            })
            .collect::<Vec<_>>();
        let initial = Markers::detect(&s, &m, &f, &q).indices();
        assert_eq!(initial.len(), 3);
        let pair = PoleAction::Cancel(PolePin {
            source: 38,
            target: 42,
            positive: true,
        });
        let (markers, _) = pin_field(&s, &m, &f, &mut q, Some(pair)).unwrap();
        assert_eq!(
            markers.indices().into_iter().collect::<Vec<_>>(),
            [(67, true)]
        );
    }

    #[test]
    fn pole_pair_rejects_missing_same_sign_disconnected_and_crease_targets() {
        let mut m = RawMesh::new("barriers");
        sheet(&mut m, 0.);
        sheet(&mut m, 0.1);
        let s = Surface::build(&m);
        let cut: Vec<_> = (0..8)
            .map(|i| ([4 + i * 9, 13 + i * 9], forge_field::features::Source::Tag))
            .collect();
        for target in [38, 39, 119, 123, 42] {
            let f = forge_field::guides::samples(&s, &m, if target == 42 { &cut } else { &[] });
            let mut q = pair_field(&m);
            let before = q.clone();
            let action = PoleAction::Cancel(PolePin {
                source: 38,
                target,
                positive: true,
            });
            assert!(pin_field(&s, &m, &f, &mut q, Some(action)).is_err());
            assert_eq!(q, before);
        }
    }

    #[test]
    fn pole_drag_stages_escape_cancels_enter_solves() {
        drag_gesture(false);
    }
    #[test]
    fn pole_pair_drag_marker_escape_then_enter() {
        drag_gesture(true);
    }
    fn drag_gesture(cancel_pair: bool) {
        let mut m = RawMesh::new("guided sheet");
        sheet(&mut m, 0.);
        let surface = Surface::build(&m);
        let mut setup = History::default();
        // Each centroid receives a known tangent via ordinary path constraints.
        let tris = m.display_triangles().collect::<Vec<_>>();
        for (i, (_, ids)) in tris.iter().enumerate() {
            let centre = ids
                .map(|v| DVec3::from_array(m.positions()[v as usize].map(f64::from)))
                .into_iter()
                .sum::<DVec3>()
                / 3.;
            let theta = if cancel_pair {
                pair_angle(centre)
            } else {
                centre.y.atan2(centre.x) * 0.25
            };
            let axis = DVec3::new(theta.cos(), theta.sin(), 0.);
            let g = Guide {
                points: [-0.05, 0.05]
                    .into_iter()
                    .map(|d| anchor(&surface, &m, i as u32, centre + d * axis).unwrap())
                    .collect(),
                reach: 0.02,
                closed: false,
            };
            let edit = change(&m, i, Some(g));
            setup.apply(&mut m, edit);
        }
        let ctx = Context::default();
        let mut c = Canvas::new(None);
        let mut h = History::default();
        let rect = Rect::from_min_max(pos2(0., 0.), pos2(500., 500.));
        let frame = |c: &mut Canvas, h: &mut History, events| {
            c.prepare_brush(h, Default::default(), &ctx);
            c.prepare_directions(h, Default::default(), &ctx);
            if let Some(edit) = c.guides.take_pin_edit() {
                c.edit_marks(|m| {
                    h.apply(m, edit);
                    true
                });
            }
            let mut output = ctx.run_ui(
                RawInput {
                    screen_rect: Some(rect),
                    focused: true,
                    events,
                    ..Default::default()
                },
                |ui| c.ui(ui),
            );
            output.textures_delta.clear();
        };
        frame(&mut c, &mut h, vec![]);
        c.set_mesh(m);
        c.toggle_guide_tool(5., true);
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(8);
        while c.brush_hit(rect.center()).is_none() || c.guides.preview.shown.is_none() {
            assert!(std::time::Instant::now() < deadline);
            frame(&mut c, &mut h, vec![]);
        }
        let start = c.guides.preview.markers.three[0];
        assert_eq!(start.2, if cancel_pair { 38 } else { 40 });
        let a = c.dot_line(start.0, start.1).unwrap().1;
        if cancel_pair {
            let mut crowded = Markers::default();
            crowded.three.push(start);
            let mut hidden = start;
            hidden.2 = 999;
            hidden.0.x += 0.0001;
            crowded.five.push(hidden);
            let tip = c.dot_line(hidden.0, hidden.1).unwrap().1;
            assert_eq!(crowded.pick(&c, tip), Some((38, true)));
        }
        let b = if cancel_pair {
            let end = c.guides.preview.markers.five[0];
            c.dot_line(end.0, end.1).unwrap().1
        } else {
            c.project(DVec3::new(1.97, 0.02, 0.)).unwrap()
        };
        let button = |pos, pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        for key in [Key::Escape, Key::Enter] {
            frame(
                &mut c,
                &mut h,
                vec![Event::PointerMoved(a), button(a, true)],
            );
            frame(&mut c, &mut h, vec![Event::PointerMoved(b)]);
            frame(&mut c, &mut h, vec![button(b, false)]);
            assert_eq!(c.guides.staged.unwrap().endpoints().target, 42);
            assert!(!h.can_undo());
            frame(
                &mut c,
                &mut h,
                vec![Event::Key {
                    key,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: Modifiers::NONE,
                }],
            );
            assert!(c.guides.staged.is_none());
            assert_eq!(c.guides.preview.proposal.is_some(), key == Key::Enter);
        }
        while !h.can_undo() {
            assert!(
                std::time::Instant::now() < deadline,
                "{:?}",
                c.guides.preview.error
            );
            frame(&mut c, &mut h, vec![]);
        }
        if cancel_pair {
            assert!(c.mesh().unwrap().pins().is_empty());
            assert!(c.guides.preview.markers.indices().is_empty());
        } else {
            assert_eq!(c.mesh().unwrap().pins()[0].target, 42);
            assert_eq!(c.guides.preview.markers.three[0].2, 42);
        }
        assert_eq!(h.changes(), 1);

        let mesh = c.mesh().unwrap();
        let mut key = draft_key();
        let run_final = |m: &RawMesh, options: QuadOptions, strength: f64| {
            let field = final_poles(m, None, key.features, strength, false, options.symmetry)?
                .ok_or("Missing field")?;
            forge_remesh::quad::guided_remesh(m, options, false, field)
        };
        if !cancel_pair {
            assert!(run_final(mesh, key.options, 1.).is_err());
            let mut partial = mesh.clone();
            partial.set_selected(0, true);
            assert!(final_poles(&partial, None, key.features, 1., true, [false; 3]).is_err());
            // The coarse extraction has four regular corners here. The
            // old rotation made the requested three-pole plus three others.
            assert!(matches!(
                extract_draft(mesh, None, key, &AtomicBool::new(false)),
                Err("No safe matching pole or regular fan. Try another variant or target.")
            ));
            // At this resolution the extractor supplies a real three-pole.
            key.options.target = forge_remesh::quad::QuadTarget::Length(1.35);
            key.options.variant = 2;
        }
        let layout = extract_draft(mesh, None, key, &AtomicBool::new(false)).unwrap();
        let result = run_final(mesh, key.options, 1.).unwrap();
        assert_eq!(layout_edges(mesh, &result).lines, layout.lines);
        // The source sheet can be the selected part or one scoped object.
        let mut pair = mesh.clone();
        sheet(&mut pair, 5.);
        for f in 0..64 {
            pair.set_selected(f, true);
        }
        let field = final_poles(&pair, None, key.features, 1., true, [false; 3])
            .unwrap()
            .unwrap();
        // Without square border alignment this fixture loses the matching
        // fan or falls back. Neither result can honour the pole request.
        assert!(matches!(
            forge_remesh::quad::guided_remesh(&pair, key.options, true, field),
            Err("Cannot verify poles on fallback extraction."
                | "No safe matching pole or regular fan. Try another variant or target.")
        ));
        let field = final_poles(&pair, None, key.features, 1., true, [false; 3])
            .unwrap()
            .unwrap();
        let mut frozen = key.options;
        frozen.freeze_border = true;
        let selected = forge_remesh::quad::guided_remesh(&pair, frozen, true, field).unwrap();
        assert_eq!(selected.edit.removed.len(), 64);
        assert!(selected.edit.removed.iter().all(|&f| f < 64));
        pair.insert_object(1, "untouched".into());
        for f in 64..128 {
            pair.set_object_of(f, 1);
        }
        let scoped = forge_mesh::scope::extract(&pair, 0).unwrap();
        let field = final_poles(&pair, Some(&scoped), key.features, 1., false, [false; 3])
            .unwrap()
            .unwrap();
        let scoped_result =
            forge_remesh::quad::guided_remesh(scoped.mesh(), key.options, false, field).unwrap();
        assert_eq!(
            layout_edges(scoped.mesh(), &scoped_result).lines,
            layout.lines
        );
        pair.set_active_object(1);
        assert!(
            final_poles(&pair, None, key.features, 1., false, [false; 3])
                .unwrap()
                .is_none()
        );
        let mut applied = mesh.clone();
        let mut history = History::default();
        history.apply(&mut applied, result.edit);
        assert!(history.undo(&mut applied));
        assert_eq!(applied.pole_actions(), mesh.pole_actions());
        assert_eq!(applied.positions(), mesh.positions());
        let mut tris = key.options;
        tris.output = forge_remesh::quad::QuadOutput::Triangles;
        let output = run_final(mesh, tris, 1.);
        // The existing open-sheet fixture contains coincident corners.
        assert!(matches!(output, Err("Degenerate field triangle")));
        assert!(layout.quads > 0 && !layout.lines.is_empty());
        let incident = |point| {
            layout
                .lines
                .iter()
                .filter(|line| line.contains(&point))
                .count()
        };
        if cancel_pair {
            for point in [-2. * DVec3::X, 2. * DVec3::X] {
                assert!(!matches!(incident(point), 3 | 5));
            }
        } else {
            assert_eq!(incident(2. * DVec3::X), 3);
            // A feature changes the extracted grid on this guided sheet.
            // Refuse a lost pin, then restore the exact layout on undo.
            let mut tagged = mesh.clone();
            let mut tags = History::default();
            tags.apply(
                &mut tagged,
                Edit {
                    toggled_features: (0..8).map(|i| [9 * i + 2, 9 * i + 11]).collect(),
                    ..Default::default()
                },
            );
            assert!(matches!(
                extract_draft(&tagged, None, key, &AtomicBool::new(false)),
                Err("No safe matching pole or regular fan. Try another variant or target.")
            ));
            assert!(run_final(&tagged, key.options, 1.).is_err());
            assert_eq!(tagged.pins(), mesh.pins());
            assert!(tags.undo(&mut tagged));
            let restored = extract_draft(&tagged, None, key, &AtomicBool::new(false)).unwrap();
            assert_eq!(layout.lines, restored.lines);
        }
        assert_eq!(h.changes(), 1);
        let mut original = mesh.clone();
        assert!(h.undo(&mut original));
        let prior = extract_draft(&original, None, key, &AtomicBool::new(false)).unwrap();
        assert_ne!(prior.lines, layout.lines);
    }

    fn draft_key() -> DraftKey {
        DraftKey {
            shape: 1,
            changes: 0,
            features: FeatureSettings::default(),
            options: QuadOptions {
                use_density: false,
                output: Default::default(),
                target: forge_remesh::quad::QuadTarget::Length(1.5),
                feature_angle: 30.,
                variant: 0,
                adaptive: None,
                symmetry: [false; 3],
                keep_groups: false,
                smooth_groups: 0.,
                freeze_border: false,
            },
        }
    }

    #[test]
    fn draft_edges_follow_diagonal_path_and_undo() {
        let mut m = RawMesh::new("guided plane");
        sheet(&mut m, 0.);
        let s = Surface::build(&m);
        let cancel = AtomicBool::new(false);
        let draft = |m: &RawMesh| extract_draft(m, Some(s.clone()), draft_key(), &cancel).unwrap();
        let before = draft(&m);
        let guide = Guide {
            points: (0..8)
                .map(|i| {
                    let x = i as f64 - 3.5;
                    anchor(&s, &m, i * 18, DVec3::new(x + 0.1, x, 0.)).unwrap()
                })
                .collect(),
            reach: 4.,
            closed: false,
        };
        let mut h = History::default();
        let edit = change(&m, 0, Some(guide));
        h.apply(&mut m, edit);
        let layout = draft(&m);
        let score = |l: &Layout| {
            let mut total = 0.;
            let mut aligned = 0.;
            for &[a, b] in &l.lines {
                let mid = (a + b) * 0.5;
                if mid.abs().max_element() > 2.8 || (mid.x - mid.y).abs() > 1.5 {
                    continue;
                }
                let d = b - a;
                total += d.length();
                if (d.x.abs() - d.y.abs()).abs() < 0.37 * d.length() {
                    aligned += d.length();
                }
            }
            aligned / total
        };
        let key = draft_key();
        assert!(final_field(&m, None, key.features, 0.).is_none());
        let mut scores = Vec::new();
        for strength in [0., 0.5, 1.] {
            let done = if let Some(field) = final_field(&m, None, key.features, strength) {
                forge_remesh::quad::guided_remesh(&m, key.options, false, field)
            } else {
                forge_remesh::quad::quad_remesh(&m, key.options)
            }
            .unwrap();
            let result = layout_edges(&m, &done);
            scores.push(score(&result));
            assert!(
                result
                    .lines
                    .iter()
                    .flatten()
                    .all(|p| p.z.abs() < 1e-6 && p.abs().max_element() <= 4.00001)
            );
            if strength == 1. {
                let mut applied = m.clone();
                let mut history = History::default();
                history.apply(&mut applied, done.edit);
                assert!(history.undo(&mut applied));
                assert_eq!(applied.guides(), m.guides());
                assert_eq!(applied.positions(), m.positions());
            }
        }
        assert!(
            scores[0] < scores[1] && scores[1] < scores[2] && scores[2] > 0.7,
            "{scores:?}"
        );
        // Either cross axis is valid. Require most of the nearby edge
        // length within 15 degrees of a diagonal, and a gain over baseline.
        assert!(score(&layout) > 0.7 && score(&layout) > score(&before) + 0.5);
        assert!(
            layout
                .lines
                .iter()
                .flatten()
                .all(|p| p.z.abs() < 1e-6 && p.abs().max_element() <= 4.00001)
        );
        assert!(h.undo(&mut m));
        assert!(m.guides().is_empty());
        assert!(final_field(&m, None, key.features, 1.).is_none());
        assert_eq!(before.lines, draft(&m).lines);
    }

    #[test]
    fn final_closed_path_scopes_to_second_object() {
        let mut m = RawMesh::new("two sheets");
        sheet(&mut m, 0.);
        sheet(&mut m, 5.);
        m.insert_object(1, "second".into());
        for f in 64..128 {
            m.set_object_of(f, 1);
        }
        m.set_active_object(1);
        let surface = Surface::build(&m);
        let points = [(1, 1), (6, 1), (6, 6), (1, 6)]
            .into_iter()
            .map(|(x, y)| {
                anchor(
                    &surface,
                    &m,
                    128 + 2 * (y * 8 + x),
                    DVec3::new(x as f64 - 3.4, y as f64 - 3.6, 5.),
                )
                .unwrap()
            })
            .collect();
        let edit = change(
            &m,
            0,
            Some(Guide {
                points,
                reach: 2.,
                closed: true,
            }),
        );
        History::default().apply(&mut m, edit);
        let scope = forge_mesh::scope::extract(&m, 1).unwrap();
        let key = draft_key();
        let field = final_field(&m, Some(&scope), key.features, 1.).unwrap();
        assert_eq!(field.directions.len(), scope.mesh().triangle_count());
        let done =
            forge_remesh::quad::guided_remesh(scope.mesh(), key.options, false, field).unwrap();
        assert!(done.faces > 0);
        let edit = scope.lift(&m, &done.edit);
        assert!(edit.removed.iter().all(|&f| m.object_of(f as usize) == 1));
        assert!(edit.added_points.iter().all(|p| (p[2] - 5.).abs() < 1e-6));
        m.set_active_object(0);
        assert!(final_field(&m, None, key.features, 1.).is_none());
    }

    #[test]
    fn draft_edges_track_tagged_and_detected_creases() {
        for folded in [false, true] {
            let mut m = RawMesh::new("ridge");
            sheet(&mut m, 0.);
            let mut h = History::default();
            if folded {
                for i in 0..m.vertex_count() {
                    let [x, y, _] = m.positions()[i];
                    m.set_position(i, [x, y, x.abs()]);
                }
            } else {
                h.apply(
                    &mut m,
                    Edit {
                        toggled_features: (0..8).map(|i| [9 * i + 4, 9 * i + 13]).collect(),
                        ..Default::default()
                    },
                );
            }
            let original = m.positions().to_vec();
            let l = extract_draft(&m, None, draft_key(), &AtomicBool::new(false)).unwrap();
            let key = draft_key();
            let surface = Surface::build(&m);
            let field = forge_remesh::quad::GuideField {
                poles: Default::default(),
                directions: vec![DVec3::new(0.7, 0.7, 0.); m.triangle_count()],
                creases: sample_paths(&m, &surface, key.features).1,
            };
            let done = forge_remesh::quad::guided_remesh(&m, key.options, false, field).unwrap();
            for l in [l, layout_edges(&m, &done)] {
                let ridge: Vec<_> = l
                    .lines
                    .iter()
                    .filter(|line| line.iter().all(|v| v.x.abs() < 0.05))
                    .collect();
                // Check continuous coverage, not just a handful of nearby points.
                let mut spans: Vec<_> = ridge
                    .iter()
                    .map(|[a, b]| (a.y.min(b.y), a.y.max(b.y)))
                    .collect();
                spans.sort_by(|a, b| a.0.total_cmp(&b.0));
                let mut end = -1.5;
                for (lo, hi) in spans {
                    if lo <= end + 1e-5 {
                        end = end.max(hi);
                    }
                }
                assert!(end >= 1.5);
                assert!(l.lines.iter().flatten().all(|p| {
                    let height = if folded { p.x.abs() } else { 0. };
                    (height - p.z).abs() < 1e-5 && p.x.abs() <= 4.00001 && p.y.abs() <= 4.00001
                }));
            }
            if !folded {
                assert!(h.undo(&mut m));
                assert!(!m.is_feature(4, 13));
            }
            assert_eq!(original, m.positions());
        }
    }

    #[test]
    fn draft_requires_enter_and_discards_stale_jobs() {
        let mut m = RawMesh::new("sheet");
        sheet(&mut m, 0.);
        let ctx = Context::default();
        let mut d = Draft::default();
        let key = draft_key();
        let input = Some((&m, None, key));
        d.update(input, false, false, &ctx);
        assert!(d.job.is_none() && !d.active());
        d.update(input, true, false, &ctx);
        assert!(d.job.is_some());
        let changed = Some((&m, None, DraftKey { changes: 1, ..key }));
        d.update(changed, false, false, &ctx);
        assert!(!d.active());
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(20);
        for enter in [false, true] {
            d.update(changed, enter, false, &ctx);
            while d.job.is_some() {
                assert!(std::time::Instant::now() < deadline);
                std::thread::sleep(std::time::Duration::from_millis(5));
                d.update(changed, false, false, &ctx);
            }
            assert_eq!(d.lines().is_some(), enter, "{:?}", d.error);
        }
        assert!(d.lines().unwrap().iter().flatten().all(|v| v.is_finite()));
        assert!(d.update(changed, false, true, &ctx));
        assert!(d.lines().is_none() && !d.active());
        assert_eq!(m.face_count(), 64);
    }

    #[test]
    fn draft_count_scopes_to_unlocked_active_object() {
        let mut m = RawMesh::new("two sheets");
        sheet(&mut m, 0.);
        sheet(&mut m, 5.);
        m.insert_object(1, "second".into());
        for f in 64..128 {
            m.set_object_of(f, 1);
        }
        m.set_active_object(1);
        let mut key = draft_key();
        key.options.target = forge_remesh::quad::QuadTarget::Count(32);
        let cancel = AtomicBool::new(false);
        let l = extract_draft(&m, None, key, &cancel).unwrap();
        assert!(!l.lines.is_empty());
        assert!(l.lines.iter().flatten().all(|v| (v.z - 5.).abs() < 1e-5));
        m.set_object_locked(1, true);
        assert!(extract_draft(&m, None, key, &cancel).is_err());
    }

    #[test]
    fn draft_only_draws_selected_faces() {
        let mut m = RawMesh::new("selection");
        sheet(&mut m, 0.);
        sheet(&mut m, 5.);
        for f in 64..128 {
            m.set_selected(f, true);
        }
        let l = extract_draft(&m, None, draft_key(), &AtomicBool::new(false)).unwrap();
        assert!(!l.lines.is_empty());
        assert!(l.lines.iter().flatten().all(|v| (v.z - 5.).abs() < 1e-5));
        assert_eq!(m.selected_count(), 64);
    }
}
