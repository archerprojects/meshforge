//! MeshForge — surface paths | v1.0.0 | Thursday 31 December 2026
//!
//! Smooth anchors inside a connected strip of display triangles. Cross
//! each shared side explicitly so even a coarse bend stays on the mesh.

use crate::density::Surface;
use forge_geom::{DVec3, closest::closest_on_triangle};
use forge_mesh::{
    history::{Edit, GuideChange},
    raw::{Guide, GuidePoint, RawMesh, edge_key},
};
use std::{
    cmp::Reverse,
    collections::{BTreeMap, BTreeSet, BinaryHeap, HashMap, HashSet},
};

fn at(m: &RawMesh, v: u32) -> DVec3 {
    DVec3::from_array(m.positions()[v as usize].map(f64::from))
}
fn tri(s: &Surface, m: &RawMesh, t: u32) -> [DVec3; 3] {
    s.triangles[t as usize].map(|i| at(m, i))
}
fn project(q: DVec3, [a, b, c]: [DVec3; 3]) -> (DVec3, [f64; 3]) {
    closest_on_triangle(q, a, b, c)
}

/// Recover a display triangle even after other faces have been removed.
pub fn triangle(s: &Surface, p: GuidePoint) -> Option<u32> {
    let t = s.faces.partition_point(|&f| f < p.face) + p.fan as usize;
    (s.faces.get(t) == Some(&p.face) && s.accepts(t as u32)).then_some(t as u32)
}

/// Convert a picked sample to face-relative coordinates.
pub fn anchor(s: &Surface, m: &RawMesh, t: u32, q: DVec3) -> Option<GuidePoint> {
    let face = *s.faces.get(t as usize)?;
    if !s.accepts(t) {
        return None;
    }
    let fan = t - s.faces.partition_point(|&f| f < face) as u32;
    let (_, weights) = project(q, tri(s, m, t));
    weights
        .iter()
        .all(|x| x.is_finite())
        .then_some(GuidePoint { face, fan, weights })
}

/// The current position of an anchor on its live polygon.
pub fn position(m: &RawMesh, p: GuidePoint) -> Option<DVec3> {
    let f = p.face as usize;
    if f >= m.face_count() || !m.is_live(f) {
        return None;
    }
    let c = m.face(f);
    let i = p.fan as usize + 1;
    let [a, b, d] = p.weights;
    Some(at(m, c[0]) * a + at(m, *c.get(i)?) * b + at(m, *c.get(i + 1)?) * d)
}

/// Whether two points share an editable sheet.
pub fn connected(s: &Surface, a: GuidePoint, b: GuidePoint) -> bool {
    matches!((triangle(s,a),triangle(s,b)),(Some(x),Some(y)) if s.island[x as usize]==s.island[y as usize])
}

/// A single reversible list operation, including non-last deletions.
pub fn change(m: &RawMesh, index: usize, after: Option<Guide>) -> Edit {
    let before = m.guides().get(index).cloned();
    if before == after || index > m.guides().len() {
        return Edit::default();
    }
    Edit {
        guide: Some(GuideChange {
            index,
            before,
            after,
        }),
        ..Default::default()
    }
}

// MeshForge Outline's A* search on the dual graph. Moving through shared
// sides instead of vertices avoids crossings at point contacts.
fn strip(s: &Surface, m: &RawMesh, start: u32, end: u32) -> Option<Vec<u32>> {
    if start == end {
        return Some(vec![start]);
    }
    if s.island[start as usize] != s.island[end as usize] {
        return None;
    }
    let centre = |t| {
        let [a, b, c] = tri(s, m, t);
        (a + b + c) / 3.
    };
    let goal = centre(end);
    let mut heap = BinaryHeap::from([Reverse((0u64, start))]);
    let mut best = HashMap::from([(start, (0f64, start))]);
    let mut visited = HashSet::new();
    while let Some(Reverse((_, t))) = heap.pop() {
        if t == end {
            let mut route = vec![t];
            let mut v = t;
            while v != start {
                v = best[&v].1;
                route.push(v);
            }
            route.reverse();
            return Some(route);
        }
        if !visited.insert(t) {
            continue;
        }
        let origin = centre(t);
        for u in s.neighbours[t as usize] {
            if u == u32::MAX || visited.contains(&u) {
                continue;
            }
            let next = centre(u);
            let cost = best[&t].0 + origin.distance(next);
            if best.get(&u).is_none_or(|old| cost < old.0) {
                best.insert(u, (cost, t));
                // Nonnegative IEEE distances sort in bit order.
                heap.push(Reverse(((cost + next.distance(goal)).to_bits(), u)));
            }
        }
    }
    None
}

// SculptWerks curve_insert.rs: Catmull-Rom through the two middle knots.
fn catmull(a: DVec3, b: DVec3, c: DVec3, d: DVec3, t: f64) -> DVec3 {
    let (t2, t3) = (t * t, t * t * t);
    (2. * b + (c - a) * t + (2. * a - 5. * b + 4. * c - d) * t2 + (3. * b - a - 3. * c + d) * t3)
        * 0.5
}

// Closest point along a shared side to the current curve chord.
fn crossing(a: DVec3, b: DVec3, x: DVec3, y: DVec3) -> DVec3 {
    let edge = y - x;
    let dir = (b - a).normalize_or_zero();
    let across = edge - dir * edge.dot(dir);
    let u = if across.length_squared() > edge.length_squared() * 1e-20 {
        (a - x).dot(across) / across.length_squared()
    } else {
        ((a + b) * 0.5 - x).dot(edge) / edge.length_squared()
    };
    x + edge * u.clamp(0., 1.)
}

/// One polyline per control span, in order. Every adjacent pair lies
/// in one triangle. Invalid anchors never bridge disconnected surfaces.
pub fn curve(s: &Surface, m: &RawMesh, g: &Guide) -> Option<Vec<Vec<DVec3>>> {
    trace(s, m, g, |_, _, _| {})
}

fn trace(
    s: &Surface,
    m: &RawMesh,
    g: &Guide,
    mut segment: impl FnMut(u32, DVec3, DVec3),
) -> Option<Vec<Vec<DVec3>>> {
    let n = g.points.len();
    if n < 2 || (g.closed && n < 3) {
        return None;
    }
    let pts = g
        .points
        .iter()
        .map(|&p| position(m, p))
        .collect::<Option<Vec<_>>>()?;
    let ids = g
        .points
        .iter()
        .map(|&p| triangle(s, p))
        .collect::<Option<Vec<_>>>()?;
    let mut spans = Vec::new();
    for i in 0..if g.closed { n } else { n - 1 } {
        let j = (i + 1) % n;
        let (b, c) = (pts[i], pts[j]);
        if b == c {
            return None;
        }
        let a = if i == 0 && !g.closed {
            2. * b - c
        } else {
            pts[(i + n - 1) % n]
        };
        let d = if j == n - 1 && !g.closed {
            2. * c - b
        } else {
            pts[(j + 1) % n]
        };
        let route = strip(s, m, ids[i], ids[j])?;
        let mut line = vec![b];
        let mut k = 0;
        for step in 1..=8 {
            let q = catmull(a, b, c, d, step as f64 / 8.);
            let (next, p) = if step == 8 {
                (route.len() - 1, c)
            } else {
                (k..route.len())
                    .map(|l| (l, project(q, tri(s, m, route[l])).0))
                    .min_by(|x, y| x.1.distance_squared(q).total_cmp(&y.1.distance_squared(q)))?
            };
            let prev = *line.last()?;
            while k < next {
                let t = route[k];
                let e = s.neighbours[t as usize]
                    .iter()
                    .position(|&id| id == route[k + 1])?;
                let vertices = tri(s, m, t);
                line.push(crossing(prev, p, vertices[e], vertices[(e + 1) % 3]));
                segment(t, line[line.len() - 2], *line.last()?);
                k += 1;
            }
            segment(route[k], *line.last()?, p);
            line.push(p);
        }
        line.dedup();
        spans.push(line);
    }
    Some(spans)
}

/// Order a selected chain or loop. For a crease, follow one selected
/// feature in both directions, stopping at junctions.
pub fn from_edges(
    s: &Surface,
    m: &RawMesh,
    features: Option<&[[u32; 2]]>,
    reach: f64,
) -> Result<Guide, &'static str> {
    let requested: HashSet<_> = match features {
        None => m.selected_edges().clone(),
        Some(edges) => edges.iter().copied().collect(),
    };
    if requested.is_empty() {
        return Err("Select Edges or Show Features");
    }
    // One physical STL crease may be selected on the opposite indexed
    // side. Match both endpoints within the same connected sheet.
    let key = |row: usize, v: u32| {
        (
            s.island[row],
            m.positions()[v as usize].map(|x| if x == 0. { 0 } else { x.to_bits() }),
        )
    };
    let mut selected = BTreeSet::new();
    let mut graph = BTreeMap::<_, BTreeSet<_>>::new();
    let mut points = HashMap::new();

    for (row, &vs) in s.triangles.iter().enumerate() {
        if !s.accepts(row as u32) {
            continue;
        }
        for i in 0..3 {
            let [a, b] = edge_key(vs[i], vs[(i + 1) % 3]);
            let marked = m.is_edge_selected(a, b);
            if !marked && !requested.contains(&[a, b]) {
                continue;
            }
            let (u, v) = (key(row, a), key(row, b));
            if marked {
                selected.insert((u.min(v), u.max(v)));
            }
            if !requested.contains(&[a, b]) {
                continue;
            }
            if u == v {
                continue;
            }
            for (x, y, id) in [(u, v, a), (v, u, b)] {
                let p = anchor(s, m, row as u32, at(m, id)).ok_or("Invalid Edge")?;
                if let Some(&old) = points.get(&x)
                    && !connected(s, old, p)
                {
                    return Err("Separate Surfaces");
                }
                points.insert(x, p);
                graph.entry(x).or_default().insert(y);
            }
        }
    }
    if points.is_empty() {
        return Err("No Edges on Active Object");
    }
    let seeds: BTreeSet<_> = selected
        .into_iter()
        .filter(|(a, b)| graph.get(a).is_some_and(|ns| ns.contains(b)))
        .collect();
    let mut edges = BTreeSet::new();
    if features.is_some() && !seeds.is_empty() {
        let &(a, b) = seeds.first().unwrap();
        edges.insert((a, b));
        for (mut prev, mut v) in [(a, b), (b, a)] {
            loop {
                if graph[&v].len() != 2 {
                    break;
                }
                let next = *graph[&v].iter().find(|&&w| w != prev).unwrap();
                if !edges.insert((v.min(next), v.max(next))) {
                    break;
                }
                prev = v;
                v = next;
            }
        }
        if !seeds.is_subset(&edges) {
            return Err("Select One Crease");
        }
        graph.retain(|&u, vs| {
            vs.retain(|&v| edges.contains(&(u.min(v), u.max(v))));
            !vs.is_empty()
        });
    } else if features.is_some() && !m.selected_edges().is_empty() {
        return Err("Select a Feature Edge");
    }
    if graph.values().any(|v| v.len() > 2) {
        return Err("Select One Unbranched Chain");
    }
    let start = *graph
        .iter()
        .find(|(_, v)| v.len() == 1)
        .map_or_else(|| graph.keys().next().unwrap(), |(k, _)| k);
    let mut seen = HashSet::new();
    let mut controls = Vec::new();
    let mut v = start;
    while seen.insert(v) {
        controls.push(points[&v]);
        let Some(&next) = graph[&v].iter().find(|x| !seen.contains(*x)) else {
            break;
        };
        v = next;
    }
    if seen.len() != graph.len() {
        return Err("Select One Connected Chain");
    }
    Ok(Guide {
        points: controls,
        closed: graph[&start].len() == 2,
        reach,
    })
}

// SketchSmith sweep's Rodrigues transport, applied to successive face normals.
// As in SculptWerks curve frames, carry a tangent through the shortest turn.
/// Carry a tangent between neighbouring surface normals.
pub fn transport(x: DVec3, from: DVec3, to: DVec3) -> DVec3 {
    let axis = from.cross(to);
    let sin = axis.length();
    if sin < 1e-12 {
        return x;
    }
    let k = axis / sin;
    let cos = from.dot(to);
    x * cos + k.cross(x) * sin + k * k.dot(x) * (1. - cos)
}

impl Surface {
    /// Does an editable triangle still use this raw index?
    pub fn triangle_contains(&self, v: u32) -> bool {
        self.triangles
            .iter()
            .enumerate()
            .any(|(i, t)| self.accepts(i as u32) && t.contains(&v))
    }
}

/// Snap a surface pick to a corner of its display triangle.
pub fn pole_corner(s: &Surface, m: &RawMesh, t: u32, p: DVec3) -> Option<u32> {
    s.triangles
        .get(t as usize)?
        .iter()
        .copied()
        .min_by(|&a, &b| {
            at(m, a)
                .distance_squared(p)
                .total_cmp(&at(m, b).distance_squared(p))
        })
}

/// Paths along interior edges. Each step records the pair of triangles
/// crossed counterclockwise around the departing vertex.
pub struct PoleGraph {
    canonical: Vec<u32>,
    edges: Vec<Vec<(u32, u32, u32)>>,
}
impl PoleGraph {
    /// Only closed, unbranched fans are eligible. Treat both endpoints
    /// of a cut as fixed so a path cannot slip through a crease vertex.
    pub fn build(s: &Surface, m: &RawMesh, f: &Samples, q: &[DVec3]) -> Self {
        let (places, count) = m.coincident_groups();
        let mut ids = vec![u32::MAX; count];
        f.closed_fans(s, m, q, |v, _, _, _| ids[places[v as usize] as usize] = v);
        let mut canonical: Vec<_> = places.iter().map(|&id| ids[id as usize]).collect();
        let mut fixed = vec![false; m.vertex_count()];
        for (i, vs) in s.triangles.iter().enumerate() {
            if !s.accepts(i as u32) {
                continue;
            }
            for k in 0..3 {
                if f.adjacent[i][k] != s.neighbours[i][k] {
                    for v in [vs[k], vs[(k + 1) % 3]] {
                        if let Some(mark) = fixed.get_mut(canonical[v as usize] as usize) {
                            *mark = true;
                        }
                    }
                }
            }
        }
        let mut edges = vec![Vec::new(); m.vertex_count()];
        for (i, vs) in s.triangles.iter().enumerate() {
            if !s.accepts(i as u32) {
                continue;
            }
            let vs = vs.map(|v| canonical[v as usize]);
            for k in 0..3 {
                let (u, v) = (vs[(k + 1) % 3], vs[k]);
                if u != u32::MAX && v != u32::MAX && !fixed[u as usize] && !fixed[v as usize] {
                    edges[u as usize].push((v, i as u32, f.adjacent[i][k]));
                }
            }
        }
        for id in &mut canonical {
            if fixed.get(*id as usize) == Some(&true) {
                *id = u32::MAX;
            }
        }
        Self { canonical, edges }
    }

    /// Canonical raw index shared by coincident STL corners.
    pub fn vertex(&self, v: u32) -> Option<u32> {
        self.canonical
            .get(v as usize)
            .copied()
            .filter(|&id| id != u32::MAX)
    }

    /// Find a connected source, preferring the original pole after a
    /// re-solve. Never take a pole from a different sheet.
    pub fn route(
        &self,
        target: u32,
        source: u32,
        eligible: impl Fn(u32) -> bool,
    ) -> Option<(u32, Vec<(u32, u32)>)> {
        let target = self.vertex(target)?;
        let mut queue = std::collections::VecDeque::from([target]);
        let mut parent = HashMap::from([(target, (target, 0, 0))]);
        let mut first = None;
        let mut reached_source = false;
        while let Some(u) = queue.pop_front() {
            if eligible(u) {
                first.get_or_insert(u);
                if u == source {
                    first = Some(u);
                }
            }
            reached_source |= u == source;
            if reached_source && first.is_some() {
                break;
            }
            for &(v, i, j) in &self.edges[u as usize] {
                if let std::collections::hash_map::Entry::Vacant(slot) = parent.entry(v) {
                    slot.insert((u, j, i));
                    queue.push_back(v);
                }
            }
        }
        if !reached_source {
            return None;
        }
        let start = first?;
        let mut v = start;
        let mut route = Vec::new();
        while v != target {
            let (u, i, j) = parent[&v];
            route.push((i, j));
            v = u;
        }
        Some((start, route))
    }
}

/// Triangle samples for a read-only direction preview.
pub struct Samples {
    /// Unit normals. Zero excludes inactive and degenerate triangles.
    pub normals: Vec<DVec3>,
    /// Adjacent triangles across unconstrained edges.
    pub adjacent: Vec<[u32; 3]>,
    /// Tangents fixed by features.
    pub held: Vec<DVec3>,
    /// Weighted four-way mean of nearby guide directions.
    pub guides: Vec<DVec3>,
    centres: Vec<DVec3>,
    radius: Vec<f64>,
}

impl Samples {
    /// Visit each closed, consistently wound triangle fan once. Use the
    /// physical adjacency before feature cuts, so a crease is not a hole.
    /// The callback receives the point, outward normal and ordered field
    /// transitions. The temporary transition slice is reused across fans.
    pub fn closed_fans(
        &self,
        s: &Surface,
        m: &RawMesh,
        q: &[DVec3],
        mut visit: impl FnMut(u32, DVec3, DVec3, &[(DVec3, DVec3, DVec3, f64)]),
    ) {
        let (places, count) = m.coincident_groups();
        let mut incident = vec![0u32; count];
        for (t, vs) in s.triangles.iter().enumerate() {
            if s.accepts(t as u32) {
                for &v in vs {
                    incident[places[v as usize] as usize] += 1;
                }
            }
        }
        let mut fan = Vec::new();
        for (t, vs) in s.triangles.iter().enumerate() {
            if !s.accepts(t as u32) {
                continue;
            }
            'corner: for (k, &v) in vs.iter().enumerate() {
                let id = places[v as usize];
                let degree = std::mem::take(&mut incident[id as usize]) as usize;
                if degree < 3 {
                    continue;
                }
                let point = at(m, v);
                let mut outward = DVec3::ZERO;
                fan.clear();
                let (mut i, mut c) = (t, k);
                loop {
                    let side = (c + 2) % 3;
                    let next = s.neighbours[i][side];
                    if next == u32::MAX || fan.len() == degree {
                        continue 'corner;
                    }
                    let j = next as usize;
                    let (n, nj) = (self.normals[i], self.normals[j]);
                    if n == DVec3::ZERO || nj == DVec3::ZERO || n.dot(nj) < -1. + 1e-12 {
                        continue 'corner;
                    }
                    let row = s.triangles[i];
                    let edge = row[side];
                    let other = s.triangles[j];
                    let Some(h) = other.iter().position(|&w| places[w as usize] == id) else {
                        continue 'corner;
                    };
                    // The shared side must be traversed in reverse.
                    if s.neighbours[j][h] != i as u32
                        || places[other[(h + 1) % 3] as usize] != places[edge as usize]
                    {
                        continue 'corner;
                    }
                    let a = at(m, row[(c + 1) % 3]) - point;
                    let b = at(m, edge) - point;
                    let angle = a.cross(b).length().atan2(a.dot(b));
                    fan.push((transport(q[i], n, nj), q[j], nj, angle));
                    outward += n * angle;
                    (i, c) = (j, h);
                    if (i, c) == (t, k) {
                        break;
                    }
                }
                // More than one fan at the same physical point is ambiguous.
                if fan.len() == degree {
                    visit(v, point, outward.normalize_or_zero(), &fan);
                }
            }
        }
    }

    /// Form two perpendicular strokes inside each sampled triangle.
    pub fn hatches(&self, directions: &[DVec3]) -> Vec<[DVec3; 2]> {
        let mut lines = Vec::new();
        let stride = self
            .radius
            .iter()
            .filter(|&&r| r > 0.)
            .count()
            .div_ceil(40000)
            .max(1);
        for (i, &dir) in directions
            .iter()
            .enumerate()
            .filter(|(i, _)| self.radius[*i] > 0.)
            .step_by(stride)
        {
            let p = self.centres[i];
            for axis in [dir, self.normals[i].cross(dir)] {
                let offset = axis * self.radius[i];
                lines.push([p - offset, p + offset]);
            }
        }
        lines
    }

    // Multi-source shortest walk for one path. Only the nearest chord
    // contributes per sample, independently of the input stroke spacing.
    fn influence(&self, s: &Surface, m: &RawMesh, g: &Guide, sums: &mut [DVec3]) {
        let mut best = HashMap::<usize, (f64, DVec3)>::new();
        let mut queue = BinaryHeap::new();
        if !g.reach.is_finite() || g.reach <= 0. {
            return;
        }
        if trace(s, m, g, |t, a, b| {
            let i = t as usize;
            let Some(dir) = (b - a).try_normalize() else {
                return;
            };
            let p = self.centres[i];
            let dist = p.distance(a + dir * (p - a).dot(dir).clamp(0., a.distance(b)));
            if self.radius[i] > 0. && dist < g.reach && best.get(&i).is_none_or(|old| dist < old.0)
            {
                best.insert(i, (dist, dir));
                queue.push(Reverse((dist.to_bits(), i)));
            }
        })
        .is_none()
        {
            return;
        }
        while let Some(Reverse((bits, i))) = queue.pop() {
            let (dist, dir) = best[&i];
            if bits != dist.to_bits() {
                continue;
            }
            let n = self.normals[i];
            let x = n.any_orthonormal_vector();
            let angle = 4. * dir.dot(n.cross(x)).atan2(dir.dot(x));
            let w = 1. - dist / g.reach;
            sums[i].x += w * angle.cos();
            sums[i].y += w * angle.sin();
            sums[i].z = sums[i].z.max(w);
            for (side, &j) in self.adjacent[i].iter().enumerate() {
                if j == u32::MAX {
                    continue;
                }
                let j = j as usize;
                if self.radius[j] == 0. {
                    continue;
                }
                let corners = tri(s, m, i as u32);
                let via = (corners[side] + corners[(side + 1) % 3]) * 0.5;
                let d = dist + self.centres[i].distance(via) + via.distance(self.centres[j]);
                if d < g.reach && best.get(&j).is_none_or(|old| d < old.0) {
                    best.insert(j, (d, transport(dir, n, self.normals[j])));
                    queue.push(Reverse((d.to_bits(), j)));
                }
            }
        }
    }
}

/// Resolve physical feature sides on both indexed and split-corner STL meshes.
pub fn samples(
    s: &Surface,
    m: &RawMesh,
    features: &[([u32; 2], crate::features::Source)],
) -> Samples {
    let count = s.triangles.len();
    let mut out = Samples {
        normals: vec![DVec3::ZERO; count],
        adjacent: s.neighbours.as_ref().clone(),
        held: vec![DVec3::ZERO; count],
        guides: vec![DVec3::ZERO; count],
        centres: vec![DVec3::ZERO; count],
        radius: vec![0.; count],
    };
    let marked: HashSet<_> = features.iter().map(|&([a, b], _)| edge_key(a, b)).collect();
    for (i, &ids) in s.triangles.iter().enumerate() {
        if !s.accepts(i as u32) {
            continue;
        }
        let corners = tri(s, m, i as u32);
        let [a, b, c] = corners;
        let cross = (b - a).cross(c - a);
        let Some(n) = cross.try_normalize() else {
            continue;
        };
        out.normals[i] = n;
        out.centres[i] = (a + b + c) / 3.;
        let mut longest = 0_f64;
        for k in 0..3 {
            let h = (k + 1) % 3;
            let edge = corners[h] - corners[k];
            longest = longest.max(edge.length());
            if marked.contains(&edge_key(ids[k], ids[h])) {
                let j = s.neighbours[i][k];
                out.adjacent[i][k] = u32::MAX;
                if edge.length_squared() > out.held[i].length_squared() {
                    out.held[i] = edge;
                }
                if j != u32::MAX {
                    let j = j as usize;
                    if let Some(side) = s.neighbours[j].iter().position(|&t| t == i as u32) {
                        out.adjacent[j][side] = u32::MAX;
                        if edge.length_squared() > out.held[j].length_squared() {
                            out.held[j] = edge;
                        }
                    }
                }
            }
        }
        // 85 percent of the centroid's distance to the closest side.
        out.radius[i] = 0.85 * cross.length() / (3. * longest);
    }
    for v in &mut out.held {
        *v = v.normalize_or_zero();
    }
    if !m.guides().is_empty() {
        let mut sums = vec![DVec3::ZERO; count];
        for g in m.guides() {
            out.influence(s, m, g, &mut sums);
        }
        for (i, v) in sums.into_iter().enumerate() {
            if v.x.hypot(v.y) < 1e-12 {
                continue;
            }
            let n = out.normals[i];
            let x = n.any_orthonormal_vector();
            let (sin, cos) = (0.25 * v.y.atan2(v.x)).sin_cos();
            out.guides[i] = (x * cos + n.cross(x) * sin) * v.z;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use forge_mesh::{history::History, test_meshes::quad_box};

    fn folded() -> RawMesh {
        let mut m = RawMesh::new("fold");
        for p in [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [0., 0., 1.],
            [0., 0., 0.01],
            [1., 0., 0.01],
            [0., 1., 0.01],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[1, 0, 3]);
        m.add_face(&[4, 5, 6]);
        m
    }
    fn guide(m: &RawMesh, s: &Surface) -> Guide {
        Guide {
            reach: 4.,
            closed: false,
            points: vec![
                anchor(s, m, 0, DVec3::new(0.2, 0.6, 0.)).unwrap(),
                anchor(s, m, 1, DVec3::new(0.2, 0., 0.6)).unwrap(),
            ],
        }
    }
    #[test]
    fn curve_segments_do_not_cut_through_a_fold() {
        let m = folded();
        let s = Surface::build(&m);
        let mut g = guide(&m, &s);
        let lines = curve(&s, &m, &g).unwrap();
        for pair in lines[0].windows(2) {
            let mid = (pair[0] + pair[1]) * 0.5;
            assert!(mid.y.abs() < 1e-10 || mid.z.abs() < 1e-10);
        }
        g.points[1] = anchor(&s, &m, 2, DVec3::new(0.2, 0.6, 0.01)).unwrap();
        assert!(curve(&s, &m, &g).is_none());
    }

    #[test]
    fn paths_survive_motion_and_unrelated_face_removal() {
        let mut m = folded();
        let s = Surface::build(&m);
        let p = anchor(&s, &m, 2, at(&m, 4)).unwrap();
        m.set_removed(0, true);
        m.set_position(4, [0., 0., 0.5]);
        let s = Surface::build(&m);
        assert_eq!(triangle(&s, p), Some(1));
        assert_eq!(position(&m, p), Some(DVec3::Z * 0.5));
        m.set_removed(2, true);
        assert!(position(&m, p).is_none());
    }

    #[test]
    fn undo_non_last_deletion_and_control_edit() {
        let mut m = folded();
        let s = Surface::build(&m);
        let mut h = History::default();
        for i in 0..3 {
            let mut g = guide(&m, &s);
            g.reach = i as f64 + 1.;
            let edit = change(&m, i, Some(g));
            assert!(edit.keeps_shape());
            h.apply(&mut m, edit);
        }
        let before = m.guides().to_vec();
        let edit = change(&m, 1, None);
        h.apply(&mut m, edit);
        assert_eq!(m.guides()[1].reach, 3.);
        assert!(h.undo(&mut m));
        assert_eq!(m.guides(), before);
        assert!(h.redo(&mut m));
        assert_eq!(m.guides().len(), 2);
        let mut g = m.guides()[0].clone();
        g.points
            .insert(1, anchor(&s, &m, 0, DVec3::X * 0.5).unwrap());
        g.closed = true;
        assert_eq!(curve(&s, &m, &g).unwrap().len(), 3);
        let edit = change(&m, 0, Some(g));
        h.apply(&mut m, edit);
        assert!(h.undo(&mut m));
        assert_eq!(m.guides()[0], before[0]);
        assert!(h.redo(&mut m));
        assert!(m.guides()[0].closed);
    }

    #[test]
    fn selected_chain_loop_branch_and_crease() {
        let mut m = quad_box(2.);
        let s = Surface::build(&m);
        m.set_edge_selected(1, 0, true);
        let g = from_edges(&s, &m, Some(&[[0, 1], [1, 2], [2, 3], [4, 5]]), 8.).unwrap();
        assert!(!g.closed);
        assert_eq!(g.points.len(), 4);
        m.set_edge_selected(1, 2, true);
        m.set_edge_selected(2, 3, true);
        m.set_edge_selected(3, 0, true);
        let g = from_edges(&s, &m, None, 5.).unwrap();
        assert!(g.closed);
        assert_eq!(g.points.len(), 4);
        let spans = curve(&s, &m, &g).unwrap();
        assert_eq!(spans.len(), 4);
        assert!(spans.iter().flatten().all(|p| p.z.abs() < 1e-8));
        m.set_edge_selected(0, 4, true);
        assert!(from_edges(&s, &m, None, 5.).is_err());
    }

    #[test]
    fn opposite_stl_side_selects_the_same_crease() {
        let mut m = RawMesh::new("split corners");
        for p in [
            [0., 0., 0.],
            [1., 0., 0.],
            [0., 1., 0.],
            [1., 0., 0.],
            [0., 0., 0.],
            [0., 0., 1.],
        ] {
            m.add_vertex(p);
        }
        m.add_face(&[0, 1, 2]);
        m.add_face(&[3, 4, 5]);
        m.set_edge_selected(3, 4, true);
        let g = from_edges(&Surface::build(&m), &m, Some(&[[0, 1]]), 4.).unwrap();
        assert_eq!(g.points.len(), 2);
    }

    #[test]
    fn compaction_keeps_live_path_anchors() {
        let mut m = folded();
        m.set_edge_selected(4, 5, true);
        let path = from_edges(&Surface::build(&m), &m, None, 4.).unwrap();
        let edit = change(&m, 0, Some(path.clone()));
        History::default().apply(&mut m, edit);
        m.set_removed(0, true);
        let packed = m.compacted();
        assert_eq!(packed.guides()[0].points[0].face, 1);
        assert_eq!(
            position(&packed, packed.guides()[0].points[0]),
            position(&m, path.points[0])
        );
        m.set_removed(2, true);
        assert!(m.compacted().guides().is_empty());
    }

    #[test]
    fn separate_edge_chains_and_locked_objects_are_rejected() {
        let mut m = folded();
        m.set_edge_selected(0, 1, true);
        m.set_edge_selected(4, 5, true);
        assert!(from_edges(&Surface::build(&m), &m, None, 5.).is_err());
        m.set_edge_selected(4, 5, false);
        m.set_object_locked(0, true);
        assert!(from_edges(&Surface::build(&m), &m, None, 5.).is_err());
    }

    fn straight(m: &RawMesh, s: &Surface, dir: DVec3, reach: f64) -> Guide {
        let mid = (DVec3::X + DVec3::Y) / 3.;
        Guide {
            reach,
            closed: false,
            points: [-0.1, 0.1]
                .into_iter()
                .map(|d| anchor(s, m, 0, mid + d * dir).unwrap())
                .collect(),
        }
    }

    #[test]
    fn preview_reach_fades_along_folds_and_never_jumps_sheets() {
        let mut m = folded();
        let s = Surface::build(&m);
        let mut h = History::default();
        for reach in [0.2, 2.] {
            let edit = change(&m, 0, Some(straight(&m, &s, DVec3::Y, reach)));
            h.apply(&mut m, edit);
            let f = samples(&s, &m, &[]);
            assert!((f.guides[0].length() - 1.).abs() < 1e-8);
            assert_eq!(f.guides[2], DVec3::ZERO);
            if reach < 1. {
                assert_eq!(f.guides[1], DVec3::ZERO);
            } else {
                assert!(f.guides[1].length() > 0. && f.guides[1].length() < 1.);
                assert!(f.guides[1].dot(f.normals[1]).abs() < 1e-10);
            }
        }
        let f = samples(&s, &m, &[([0, 1], crate::features::Source::Tag)]);
        assert_eq!(f.guides[1], DVec3::ZERO);
        assert_eq!(f.held[0], DVec3::X);
        assert_eq!(f.held[1], DVec3::X);
    }

    #[test]
    fn crossing_blends_fourfold_and_hatches_stay_inside_their_triangle() {
        let mut m = folded();
        let s = Surface::build(&m);
        let mut h = History::default();
        for (i, angle) in [0_f64, 70.].into_iter().enumerate() {
            let (y, x) = angle.to_radians().sin_cos();
            let edit = change(&m, i, Some(straight(&m, &s, DVec3::new(x, y, 0.), 1.)));
            h.apply(&mut m, edit);
        }
        let f = samples(&s, &m, &[]);
        let (y, x) = (-10_f64).to_radians().sin_cos();
        let expected = DVec3::new(x, y, 0.);
        let q = f.guides[0];
        assert!(
            q.dot(expected)
                .abs()
                .max(q.dot(DVec3::Z.cross(expected)).abs())
                > 0.9999
        );
        let lines = f.hatches(&[q, DVec3::X, DVec3::Y]);
        assert_eq!(lines.len(), 6);
        for (i, axes) in lines.as_chunks::<2>().0.iter().enumerate() {
            let [a, b] = axes[0];
            let [c, d] = axes[1];
            assert!((b - a).dot(d - c).abs() < 1e-10);
            for p in [a, b, c, d] {
                assert!(project(p, tri(&s, &m, i as u32)).0.distance(p) < 1e-9);
            }
        }
    }
}
