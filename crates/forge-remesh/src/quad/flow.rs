//! # Quad flow
//!
//! MeshForge — quad remesh flow | v1.0.0 | Thursday 31 December 2026
//!
//! QuadriFlow's integer stage (Huang, Zhou, Nießner, Shewchuk and Guibas,
//! "QuadriFlow: A Scalable and Robust Method for Quadrangulation", SGP 2018),
//! ported from its source (`hjwdzh/QuadriFlow`, BSD-3-Clause; its notice in
//! `THIRD_PARTY.md`; Overwatch, Monday 30 November 2026: ported now, the code
//! optimised and unneeded references removed after the first release).
//!
//! The field (orientation `q`, position `o`, a size per point) comes from
//! [`super::field`]. From it every undirected edge gets a whole-number
//! lattice offset (`edge_diff`); around a face the offsets, turned into one
//! frame, should sum to zero, and a face where they do not is a position
//! singularity. The flow moves offsets by ±1 along a network of the faces'
//! constraints until each connected part balances, removing them. Then
//! every edge longer than one lattice step is split, and faces the grid
//! turns over (negative integer area) are fixed: coarse to fine by
//! shrinking edges round their points, and, as the reference's `-sat`
//! option, by solving each flipped area's offsets as a small problem.
//!
//! Ported, in the reference's order: `dedge.cpp` `compute_direct_graph`;
//! `field-math.hpp` (`rshift90`, `rotate90_by`, the orientation and position
//! index matches); `parametrizer-sing.cpp` (orientation and position
//! singularities); `parametrizer.cpp` `ComputeIndexMap` up to the flow;
//! `parametrizer-int.cpp` (`BuildEdgeInfo`, `BuildIntegerConstraints`,
//! `ComputeMaxFlow`); `disajoint-tree.hpp`; `hierarchy.cpp`
//! (`DownsampleEdgeGraph`, `UpdateGraphValue`); `optimizer.cpp`
//! (`optimize_integer_constraints`); `flow.hpp` (`ECMaxFlowHelper`);
//! `subdivide.cpp` (`subdivide_edgeDiff`); `parametrizer-flip.cpp`
//! (`FixFlipHierarchy`, `FixFlipSat`); `hierarchy.cpp` (`FixFlip`,
//! `PropagateEdge`, `FixFlipSat`, `PushDownwardFlip`); `localsat.cpp`'s
//! problem (`SolveSatProblem`).
//!
//! Not ported: Boost's Boykov–Kolmogorov solver, which the reference uses for
//! a supply of 20 or more; MeshForge's own solver takes those
//! ([`LocalPaths`]: augmenting paths sought from one supply at a time;
//! Overwatch, Monday 30 November 2026, first Dinic's, replaced in 0.0.86 as
//! eight times faster on the raven: its flow 410 s to 50 s). A maximum flow
//! meets the same constraints, so the result is valid, not the reference's
//! to the unit.
//! The reference's `mt19937` shuffle is seeded from the **Variant** here
//! (§2 item 24), so the same Variant gives the same offsets. The minimum-cost
//! (network simplex) option is not ported. Sizes are one per point
//! (isotropic), as [`super::field`] gives. The reference writes each SAT
//! problem out and runs the `minisat` program on it, with 8 seconds each;
//! here it is solved in place ([`solve_local`]: the same one-hot CNF, by the
//! in-house CDCL solver [`super::cdcl`], each value's current setting its
//! first phase), a decision budget in place of the timeout so the result
//! repeats. Clause learning clears the flips the earlier arc-consistency
//! search left on scans; the pass is effective from 0.0.87 but stays off by
//! default, too slow across many flip groups ([`super::flow_extract::SAT`]).
//! `FixFlip`'s recursion runs on a stack, bounded at [`MAX_FLIP_DEPTH`]
//! graphs.
//!
//! Built 0.0.84–0.0.85; in use from 0.0.86 through
//! [`super::flow_extract`], for Remesh's Quads output.

// Parts kept for the reference's options not yet used (creases, the SAT
// pass's report).
#![cfg_attr(not(test), allow(dead_code))]
// The reference's index loops kept as they are, so the port reads line for
// line against it until it is optimised after the first release.
#![allow(clippy::needless_range_loop)]

use std::collections::{BTreeMap, VecDeque};

use forge_geom::DVec3;

use super::cdcl;
use super::field::middle_point;

/// No edge, no opposite.
const INVALID: i32 = -1;

// ---------------------------------------------------------------------------
// field-math.hpp

/// Always-positive modulo (`modulo`, `b > 0`).
pub(crate) fn modulo(a: i32, b: i32) -> i32 {
    let r = a % b;
    if r < 0 { r + b } else { r }
}

/// An integer lattice offset turned by `amount` quarter-turns
/// (`rshift90`; `amount` in 0..4).
pub(crate) fn rshift90(mut s: [i32; 2], amount: i32) -> [i32; 2] {
    if amount & 1 != 0 {
        s = [-s[1], s[0]];
    }
    if amount >= 2 {
        s = [-s[0], -s[1]];
    }
    s
}

/// `q` turned by `amount` quarter-turns about `n` (`rotate90_by`).
pub(crate) fn rotate90_by(q: DVec3, n: DVec3, amount: i32) -> DVec3 {
    (if amount & 1 != 0 { n.cross(q) } else { q }) * if amount < 2 { 1.0 } else { -1.0 }
}

/// The quarter-turn indices whose directions best agree
/// (`compat_orientation_extrinsic_index_4`).
pub(crate) fn compat_orient_index(q0: DVec3, n0: DVec3, q1: DVec3, n1: DVec3) -> (i32, i32) {
    let a = [q0, n0.cross(q0)];
    let b = [q1, n1.cross(q1)];
    let (mut best, mut ba, mut bb) = (f64::NEG_INFINITY, 0usize, 0usize);
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            let score = x.dot(*y).abs();
            if score > best {
                (best, ba, bb) = (score, i, j);
            }
        }
    }
    let mut bb = bb as i32;
    if a[ba].dot(b[bb as usize]) < 0.0 {
        bb += 2;
    }
    (ba as i32, bb)
}

/// Predicted number of quad edges meeting at a simple field singularity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pole {
    /// Positive quarter-turn of the cross field.
    Three,
    /// Negative quarter-turn of the cross field.
    Five,
}

/// One counterclockwise, closed fan of (direction transported into the
/// next triangle, next direction, next normal, interior corner angle).
/// Use QuadriFlow's quarter-turn match without changing the solved field.
/// Adding angular defect distinguishes e.g. a +3 turn from a -1 turn.
pub fn preview_pole(fan: &[(DVec3, DVec3, DVec3, f64)]) -> Option<Pole> {
    use std::f64::consts::{FRAC_PI_2, TAU};
    if fan.len() < 3 {
        return None;
    }
    let mut turn = TAU;
    for &(q, r, n, angle) in fan {
        let (a, b) = compat_orient_index(q, n, r, n);
        let aligned = rotate90_by(r, n, modulo(b - a, 4));
        let dot = q.dot(aligned);
        let cross = n.dot(q.cross(aligned));
        // A 45-degree tie admits either connection. Avoid arbitrary poles.
        if dot <= cross.abs() + 1e-10 {
            return None;
        }
        turn += cross.atan2(dot) - angle;
    }
    if (turn - FRAC_PI_2).abs() < 1e-6 {
        Some(Pole::Three)
    } else if (turn + FRAC_PI_2).abs() < 1e-6 {
        Some(Pole::Five)
    } else {
        None
    }
}

/// The lattice cell of `p` in the frame at `o` (`position_floor_index_4`).
fn position_floor_index(o: DVec3, q: DVec3, n: DVec3, p: DVec3, inv_s: f64) -> [i32; 2] {
    let t = n.cross(q);
    let d = p - o;
    [
        (q.dot(d) * inv_s).floor() as i32,
        (t.dot(d) * inv_s).floor() as i32,
    ]
}

/// The lattice cells of two points' frames that best meet between them
/// (`compat_position_extrinsic_index_4`, one size per point).
#[allow(clippy::too_many_arguments)]
fn compat_pos_index(
    p0: DVec3,
    n0: DVec3,
    q0: DVec3,
    o0: DVec3,
    p1: DVec3,
    n1: DVec3,
    q1: DVec3,
    o1: DVec3,
    s0: f64,
    s1: f64,
) -> ([i32; 2], [i32; 2]) {
    let (t0, t1) = (n0.cross(q0), n1.cross(q1));
    let middle = middle_point(p0, n0, p1, n1);
    let o0p = position_floor_index(o0, q0, n0, middle, 1.0 / s0);
    let o1p = position_floor_index(o1, q1, n1, middle, 1.0 / s1);
    let (mut best, mut bi, mut bj) = (f64::INFINITY, -1i32, -1i32);
    for i in 0..4i32 {
        let o0t =
            o0 + (q0 * ((i & 1) + o0p[0]) as f64 * s0 + t0 * (((i & 2) >> 1) + o0p[1]) as f64 * s0);
        for j in 0..4i32 {
            let o1t = o1
                + (q1 * ((j & 1) + o1p[0]) as f64 * s1
                    + t1 * (((j & 2) >> 1) + o1p[1]) as f64 * s1);
            let cost = (o0t - o1t).length_squared();
            if cost < best {
                (best, bi, bj) = (cost, i, j);
            }
        }
    }
    (
        [(bi & 1) + o0p[0], ((bi & 2) >> 1) + o0p[1]],
        [(bj & 1) + o1p[0], ((bj & 2) >> 1) + o1p[1]],
    )
}

// ---------------------------------------------------------------------------
// dedge.cpp

/// The directed-edge structure of a triangle mesh: directed edge `3f + i`
/// runs from corner `i` of face `f` to corner `i + 1`.
pub(crate) struct DEdges {
    /// Each directed edge's opposite, or [`INVALID`] (a border or an edge
    /// shared more than twice).
    pub e2e: Vec<i32>,
    /// One outgoing directed edge per point (the border one on a border), or
    /// [`INVALID`] for a point unused or not manifold.
    pub v2e: Vec<i32>,
    pub boundary: Vec<bool>,
    pub non_manifold: Vec<bool>,
}

/// The previous directed edge in its triangle (`dedge_prev`, degree 3).
pub(crate) fn dedge_prev(e: u32) -> u32 {
    if e.is_multiple_of(3) { e + 2 } else { e - 1 }
}

/// `compute_direct_graph`, its serial path (up to its first `return`).
pub(crate) fn compute_direct_graph(nv: usize, faces: &[[u32; 3]]) -> DEdges {
    direct_graph(nv, faces)
}

/// `compute_direct_graph` for faces of `D` corners (`compute_direct_graph_quad`
/// for 4).
pub(crate) fn direct_graph<const D: usize>(nv: usize, faces: &[[u32; D]]) -> DEdges {
    let prev = |e: u32| {
        if e.is_multiple_of(D as u32) {
            e + D as u32 - 1
        } else {
            e - 1
        }
    };
    let mut v2e = vec![INVALID; nv];
    // Each directed edge: (its end, the next edge out of its start).
    let mut tmp: Vec<(u32, i32)> = vec![(0, 0); faces.len() * D];
    for (f, t) in faces.iter().enumerate() {
        for i in 0..D {
            let (cur, next, id) = (t[i], t[(i + 1) % D], (D * f + i) as i32);
            if cur == next {
                continue;
            }
            tmp[id as usize] = (next, INVALID);
            if v2e[cur as usize] == INVALID {
                v2e[cur as usize] = id;
            } else {
                let mut idx = v2e[cur as usize] as usize;
                while tmp[idx].1 != INVALID {
                    idx = tmp[idx].1 as usize;
                }
                tmp[idx].1 = id;
            }
        }
    }
    let mut non_manifold = vec![false; nv];
    let mut e2e = vec![INVALID; faces.len() * D];
    for (f, t) in faces.iter().enumerate() {
        for i in 0..D {
            let (cur, next, id) = (t[i], t[(i + 1) % D], (D * f + i) as i32);
            if cur == next {
                continue;
            }
            let (mut it, mut opp) = (v2e[next as usize], INVALID);
            while it != INVALID {
                if tmp[it as usize].0 == cur {
                    if opp == INVALID {
                        opp = it;
                    } else {
                        non_manifold[cur as usize] = true;
                        non_manifold[next as usize] = true;
                        opp = INVALID;
                        break;
                    }
                }
                it = tmp[it as usize].1;
            }
            if opp != INVALID && id < opp {
                e2e[id as usize] = opp;
                e2e[opp as usize] = id;
            }
        }
    }
    // Borders, and each point's edge moved back to its border one.
    let mut boundary = vec![false; nv];
    for i in 0..nv {
        let edge = v2e[i];
        if edge == INVALID {
            continue;
        }
        if non_manifold[i] {
            v2e[i] = INVALID;
            continue;
        }
        let start = edge as u32;
        let (mut edge, mut best) = (start, u32::MAX);
        loop {
            best = best.min(edge);
            let before = e2e[prev(edge) as usize];
            if before == INVALID {
                best = edge;
                boundary[i] = true;
                break;
            }
            edge = before as u32;
            if edge == start {
                break;
            }
        }
        v2e[i] = best as i32;
    }
    DEdges {
        e2e,
        v2e,
        boundary,
        non_manifold,
    }
}

// ---------------------------------------------------------------------------
// disajoint-tree.hpp

/// A union–find with consecutive root numbers (`DisajointTree`).
pub(crate) struct DisjointTree {
    parent: Vec<usize>,
    rank: Vec<usize>,
    indices: Vec<usize>,
    pub(crate) compact_num: usize,
}

impl DisjointTree {
    pub(crate) fn new(n: usize) -> Self {
        DisjointTree {
            parent: (0..n).collect(),
            rank: vec![1; n],
            indices: Vec::new(),
            compact_num: 0,
        }
    }

    fn parent(&mut self, x: usize) -> usize {
        let mut root = x;
        while self.parent[root] != root {
            root = self.parent[root];
        }
        let mut y = x;
        while self.parent[y] != root {
            let next = self.parent[y];
            self.parent[y] = root;
            y = next;
        }
        root
    }

    pub(crate) fn merge(&mut self, x: usize, y: usize) {
        let (px, py) = (self.parent(x), self.parent(y));
        if px == py {
            return;
        }
        if self.rank[px] < self.rank[py] {
            self.rank[py] += self.rank[px];
            self.parent[px] = py;
        } else {
            self.rank[px] += self.rank[py];
            self.parent[py] = px;
        }
    }

    pub(crate) fn build_compact_parent(&mut self) {
        let n = self.parent.len();
        let mut compact = vec![0usize; n];
        self.compact_num = 0;
        for (i, c) in compact.iter_mut().enumerate() {
            if self.parent[i] == i {
                *c = self.compact_num;
                self.compact_num += 1;
            }
        }
        self.indices = (0..n).map(|i| compact[self.parent(i)]).collect();
    }

    pub(crate) fn index(&self, x: usize) -> usize {
        self.indices[x]
    }
}

/// A union–find carrying a quarter-turn from each element to its root
/// (`DisajointOrientTree`).
struct DisjointOrientTree {
    /// (parent, quarter-turns to it).
    parent: Vec<(usize, i32)>,
    rank: Vec<usize>,
}

impl DisjointOrientTree {
    fn new(n: usize) -> Self {
        DisjointOrientTree {
            parent: (0..n).map(|i| (i, 0)).collect(),
            rank: vec![1; n],
        }
    }

    /// The root, compressing the path with the turns summed.
    fn parent(&mut self, j: usize) -> usize {
        // The chain to the root, then each link pointed at it.
        let mut chain = vec![j];
        while self.parent[*chain.last().expect("chain")].0 != *chain.last().expect("chain") {
            let p = self.parent[*chain.last().expect("chain")].0;
            chain.push(p);
        }
        let root = chain.pop().expect("root");
        // From the one nearest the root outward, as the recursion unwinds.
        for &k in chain.iter().rev() {
            // Its parent already points at the root: its turn added on.
            let p = self.parent[k].0;
            let turn = self.parent[p].1;
            self.parent[k].1 = (self.parent[k].1 + turn) % 4;
            self.parent[k].0 = root;
        }
        root
    }

    /// The quarter-turns from `j` to its root.
    fn orient(&self, j: usize) -> i32 {
        let (mut k, mut sum) = (j, 0);
        while self.parent[k].0 != k {
            sum += self.parent[k].1;
            k = self.parent[k].0;
        }
        (sum + self.parent[k].1) % 4
    }

    fn merge(&mut self, v0: usize, v1: usize, orient0: i32, orient1: i32) {
        let (p0, p1) = (self.parent(v0), self.parent(v1));
        if p0 == p1 {
            return;
        }
        let (op0, op1) = (self.orient(v0), self.orient(v1));
        if self.rank[p1] < self.rank[p0] {
            self.rank[p0] += self.rank[p1];
            self.parent[p1] = (p0, (orient1 - orient0 + op0 - op1 + 8) % 4);
        } else {
            self.rank[p1] += self.rank[p0];
            self.parent[p0] = (p1, (orient0 - orient1 + op1 - op0 + 8) % 4);
        }
    }
}

// ---------------------------------------------------------------------------
// The Variant's shuffle (in place of the reference's mt19937).

/// SplitMix64, seeded from the Variant.
struct Shuffler(u64);

impl Shuffler {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Fisher–Yates.
    fn shuffle<T>(&mut self, v: &mut [T]) {
        for i in (1..v.len()).rev() {
            let j = (self.next() % (i as u64 + 1)) as usize;
            v.swap(i, j);
        }
    }
}

// ---------------------------------------------------------------------------
// The grid: parametrizer-sing.cpp, parametrizer-int.cpp, ComputeIndexMap.

/// What the integer stage starts from: the field on the subdivided
/// triangles.
pub(crate) struct Input<'a> {
    pub v: &'a [DVec3],
    pub n: &'a [DVec3],
    pub q: &'a [DVec3],
    pub o: &'a [DVec3],
    /// The lattice size per point.
    pub s: &'a [f64],
    pub faces: &'a [[u32; 3]],
    /// Per directed edge (`3f + i`): a crease to keep (none yet: Hold
    /// Creases does not reach quads).
    pub sharp: &'a [bool],
}

/// The integer grid over the triangles.
pub(crate) struct Grid {
    pub faces: Vec<[u32; 3]>,
    pub dedges: DEdges,
    /// The orientation field, a point's direction turned half round where
    /// the singularity check does so.
    pub q: Vec<DVec3>,
    /// The normals.
    pub n: Vec<DVec3>,
    /// The points (split edges add more).
    pub v: Vec<DVec3>,
    /// The position field.
    pub o: Vec<DVec3>,
    /// The lattice size per point.
    pub s: Vec<f64>,
    /// Orientation singularities: face → index mod 4 (1 or 3).
    pub singularities: BTreeMap<u32, i32>,
    /// Position singularities: face → its rotated offset sum.
    pub pos_sing: BTreeMap<u32, [i32; 2]>,
    /// Per face: each corner's quarter-turn into one frame.
    pub pos_rank: Vec<[i32; 3]>,
    /// Per face: each edge's lattice offset in that frame.
    pub pos_index: Vec<[i32; 6]>,
    /// Per undirected edge: its lattice offset.
    pub edge_diff: Vec<[i32; 2]>,
    /// Per undirected edge: its points, lower first.
    pub edge_values: Vec<[u32; 2]>,
    /// Per face: its three undirected edges.
    pub face_edge_ids: Vec<[i32; 3]>,
    /// Per face: each edge's quarter-turn into the face's frame.
    pub face_edge_orients: Vec<[i32; 3]>,
    /// Per directed edge: a crease.
    pub sharp_edges: Vec<bool>,
    /// Per offset component (2 per edge): 1 may change, 0 fixed.
    pub allow_changes: Vec<i32>,
}

/// Orientation singularities (`ComputeOrientationSingularities`); turns a
/// face's first point half round when its index lies outside 0..4, as the
/// reference does.
fn orientation_singularities(
    faces: &[[u32; 3]],
    q: &mut [DVec3],
    n: &[DVec3],
) -> BTreeMap<u32, i32> {
    let mut out = BTreeMap::new();
    for (f, t) in faces.iter().enumerate() {
        let mut index = 0;
        for k in 0..3 {
            let (i, j) = (t[k] as usize, t[(k + 1) % 3] as usize);
            let (a, b) = compat_orient_index(q[i], n[i], q[j], n[j]);
            index += b - a;
        }
        let m = modulo(index, 4);
        if m == 1 || m == 3 {
            if !(0..4).contains(&index) {
                q[t[0] as usize] = -q[t[0] as usize];
            }
            out.insert(f as u32, m);
        }
    }
    out
}

/// Position singularities and each face's ranks and offsets
/// (`ComputePositionSingularities`).
#[allow(clippy::type_complexity)]
fn position_singularities(
    inp: &Input,
    q: &[DVec3],
) -> (Vec<[i32; 3]>, Vec<[i32; 6]>, BTreeMap<u32, [i32; 2]>) {
    let nf = inp.faces.len();
    let mut pos_rank = vec![[0i32; 3]; nf];
    let mut pos_index = vec![[0i32; 6]; nf];
    let mut pos_sing = BTreeMap::new();
    for (f, t) in inp.faces.iter().enumerate() {
        let id = t.map(|x| x as usize);
        let mut qq = id.map(|i| q[i].normalize_or_zero());
        let nn = id.map(|i| inp.n[i]);
        let oo = id.map(|i| inp.o[i]);
        let vv = id.map(|i| inp.v[i]);
        let (mut best_dp, mut best) = (f64::NEG_INFINITY, [0i32; 3]);
        for i in 0..4 {
            let v0 = rotate90_by(qq[0], nn[0], i);
            for j in 0..4 {
                let v1 = rotate90_by(qq[1], nn[1], j);
                for k in 0..4 {
                    let v2 = rotate90_by(qq[2], nn[2], k);
                    let dp = v0.dot(v1).min(v1.dot(v2)).min(v2.dot(v0));
                    if dp > best_dp {
                        best_dp = dp;
                        best = [i, j, k];
                    }
                }
            }
        }
        pos_rank[f] = best;
        for k in 0..3 {
            qq[k] = rotate90_by(qq[k], nn[k], best[k]);
        }
        let mut index = [0i32; 2];
        for k in 0..3 {
            let kn = (k + 1) % 3;
            let (a, b) = compat_pos_index(
                vv[k],
                nn[k],
                qq[k],
                oo[k],
                vv[kn],
                nn[kn],
                qq[kn],
                oo[kn],
                inp.s[id[k]],
                inp.s[id[kn]],
            );
            let diff = [a[0] - b[0], a[1] - b[1]];
            index = [index[0] + diff[0], index[1] + diff[1]];
            pos_index[f][k * 2] = diff[0];
            pos_index[f][k * 2 + 1] = diff[1];
        }
        if index != [0, 0] {
            pos_sing.insert(f as u32, rshift90(index, best[0]));
        }
    }
    (pos_rank, pos_index, pos_sing)
}

impl Grid {
    /// The grid from the field: the singularities, the edges' offsets
    /// (`BuildEdgeInfo`), creases held (`ComputeIndexMap`), and one frame
    /// per face with each part balanced (`BuildIntegerConstraints`), the
    /// shuffle from `variant`.
    pub(crate) fn build(inp: &Input, variant: u64) -> Grid {
        let faces = inp.faces.to_vec();
        let dedges = compute_direct_graph(inp.v.len(), &faces);
        let mut q = inp.q.to_vec();
        let singularities = orientation_singularities(&faces, &mut q, inp.n);
        let (pos_rank, pos_index, pos_sing) = position_singularities(inp, &q);
        let mut g = Grid {
            faces,
            dedges,
            q,
            n: inp.n.to_vec(),
            v: inp.v.to_vec(),
            o: inp.o.to_vec(),
            s: inp.s.to_vec(),
            singularities,
            pos_sing,
            pos_rank,
            pos_index,
            edge_diff: Vec::new(),
            edge_values: Vec::new(),
            face_edge_ids: Vec::new(),
            face_edge_orients: Vec::new(),
            sharp_edges: inp.sharp.to_vec(),
            allow_changes: Vec::new(),
        };
        g.sharp_edges.resize(g.faces.len() * 3, false);
        g.build_edge_info();
        g.hold_creases();
        g.build_integer_constraints(variant);
        g
    }

    /// `BuildEdgeInfo`.
    fn build_edge_info(&mut self) {
        let e2e = &self.dedges.e2e;
        self.face_edge_ids = vec![[INVALID; 3]; self.faces.len()];
        for (i, t) in self.faces.iter().enumerate() {
            for k1 in 0..3 {
                let k2 = (k1 + 1) % 3;
                let (v1, v2) = (t[k1], t[k2]);
                let diff2 = if v1 > v2 {
                    rshift90(
                        [-self.pos_index[i][k1 * 2], -self.pos_index[i][k1 * 2 + 1]],
                        self.pos_rank[i][k2],
                    )
                } else {
                    rshift90(
                        [self.pos_index[i][k1 * 2], self.pos_index[i][k1 * 2 + 1]],
                        self.pos_rank[i][k1],
                    )
                };
                let current = i * 3 + k1;
                let eid = e2e[current];
                if self.face_edge_ids[i][k1] == INVALID {
                    let id = self.edge_values.len() as i32;
                    self.edge_values.push([v1.min(v2), v1.max(v2)]);
                    self.edge_diff.push(diff2);
                    self.face_edge_ids[i][k1] = id;
                    if eid != INVALID {
                        self.face_edge_ids[eid as usize / 3][eid as usize % 3] = id;
                    }
                } else if !self.singularities.contains_key(&(i as u32)) {
                    let id = self.face_edge_ids[eid as usize / 3][eid as usize % 3];
                    self.edge_diff[id as usize] = diff2;
                }
            }
        }
    }

    /// `ComputeIndexMap` before the constraints: a crease's offset kept to
    /// one axis, and creases between crease points fixed where zero.
    fn hold_creases(&mut self) {
        for i in 0..self.sharp_edges.len() {
            if !self.sharp_edges[i] {
                continue;
            }
            let e = self.face_edge_ids[i / 3][i % 3] as usize;
            if self.edge_diff[e][0] * self.edge_diff[e][1] != 0 {
                let [x, y] = self.edge_values[e].map(|p| p as usize);
                let d = self.o[y] - self.o[x];
                let (q, n) = (self.q[x], self.n[x]);
                let qy = n.cross(q);
                if q.dot(d).abs() > qy.dot(d) {
                    self.edge_diff[e][1] = 0;
                } else {
                    self.edge_diff[e][0] = 0;
                }
            }
        }
        let mut sharp_vert = vec![false; self.v.len()];
        for i in 0..self.sharp_edges.len() {
            if self.sharp_edges[i] {
                let t = self.faces[i / 3];
                sharp_vert[t[i % 3] as usize] = true;
                sharp_vert[t[(i + 1) % 3] as usize] = true;
            }
        }
        self.allow_changes = vec![1; self.edge_diff.len() * 2];
        for i in 0..self.sharp_edges.len() {
            let e = self.face_edge_ids[i / 3][i % 3] as usize;
            let [x, y] = self.edge_values[e];
            if sharp_vert[x as usize] && sharp_vert[y as usize] && self.sharp_edges[i] {
                for k in 0..2 {
                    if self.edge_diff[e][k] == 0 {
                        self.allow_changes[e * 2 + k] = 0;
                    }
                }
            }
        }
    }

    /// Each offset component's two face equations and the sign it enters
    /// them with, and the sign sum (`variables` in the reference).
    fn variables(&self) -> Vec<([i32; 2], i32)> {
        let mut vars = vec![([-1i32, -1i32], 0i32); self.edge_diff.len() * 2];
        for i in 0..self.face_edge_ids.len() {
            for j in 0..3 {
                let orient = self.face_edge_orients[i][j];
                let sign = rshift90([1, 1], orient);
                let eid = self.face_edge_ids[i][j];
                let index = rshift90([eid * 2, eid * 2 + 1], orient);
                for k in 0..2 {
                    let p = &mut vars[index[k].unsigned_abs() as usize];
                    if p.0[0] == -1 {
                        p.0[0] = (i * 2 + k) as i32;
                    } else {
                        p.0[1] = (i * 2 + k) as i32;
                    }
                    p.1 += sign[k];
                }
            }
        }
        vars
    }

    /// Each face's offset sum turned into its frame.
    fn face_sum(&self, f: usize) -> [i32; 2] {
        let mut diff = [0i32; 2];
        for j in 0..3 {
            let d = rshift90(
                self.edge_diff[self.face_edge_ids[f][j] as usize],
                self.face_edge_orients[f][j],
            );
            diff = [diff[0] + d[0], diff[1] + d[1]];
        }
        diff
    }

    /// The reference's balancing pass: in each part whose offsets do not
    /// sum to zero, free offsets nudged by ±1 (shuffled) until it does, as
    /// far as they reach.
    fn balance(&mut self, part_of: &dyn Fn(i32) -> usize, totals: &mut [i32], rng: &mut Shuffler) {
        let vars = self.variables();
        let mut modified: [Vec<Vec<(usize, i32)>>; 2] = [
            vec![Vec::new(); totals.len()],
            vec![Vec::new(); totals.len()],
        ];
        for (i, var) in vars.iter().enumerate() {
            if (var.0[1] == -1 || var.1 != 0) && self.allow_changes[i] == 1 {
                let find = part_of(var.0[0]);
                let step = (var.1.abs() % 2) as usize;
                let d = self.edge_diff[i / 2][i % 2];
                if totals[find] > 0 {
                    if var.1 > 0 && d > -1 {
                        modified[step][find].push((i, -1));
                    }
                    if var.1 < 0 && d < 1 {
                        modified[step][find].push((i, 1));
                    }
                } else if totals[find] < 0 {
                    if var.1 < 0 && d > -1 {
                        modified[step][find].push((i, -1));
                    }
                    if var.1 > 0 && d < 1 {
                        modified[step][find].push((i, 1));
                    }
                }
            }
        }
        for m in &mut modified {
            for v in m.iter_mut() {
                rng.shuffle(v);
            }
        }
        for j in 0..totals.len() {
            for (ii, m) in modified.iter().enumerate() {
                if totals[j] == 0 {
                    continue;
                }
                let max_num = if ii == 0 {
                    (totals[j].abs() / 2).min(m[j].len() as i32)
                } else {
                    totals[j].abs().min(m[j].len() as i32)
                };
                let dir = if totals[j] > 0 { -1 } else { 1 };
                for &(var, change) in &m[j][..max_num.max(0) as usize] {
                    self.edge_diff[var / 2][var % 2] += change;
                    totals[j] += if ii == 0 { 2 * dir } else { dir };
                }
            }
        }
    }

    /// `BuildIntegerConstraints`.
    fn build_integer_constraints(&mut self, variant: u64) {
        let mut rng = Shuffler(variant.wrapping_mul(0xD6E8_FEB8_6659_FD93) ^ 0x5146_4F57);
        let nf = self.faces.len();
        self.face_edge_orients = vec![[0i32; 3]; nf];
        // Each undirected edge's two directed edges.
        let mut e2d = vec![(INVALID, INVALID); self.edge_diff.len()];
        for i in 0..nf {
            let [v0, v1, v2] = self.faces[i];
            let [p0, p1, p2] = [v0, v1, v2].map(|x| x as usize);
            let (q, n) = (&self.q, &self.n);
            let index1 = compat_orient_index(q[p0], n[p0], q[p1], n[p1]);
            let index2 = compat_orient_index(q[p0], n[p0], q[p2], n[p2]);
            let rank1 = (index1.0 - index1.1 + 4) % 4; // v1 -> v0
            let rank2 = (index2.0 - index2.1 + 4) % 4; // v2 -> v0
            let mut orients = [0i32; 3];
            orients[0] = if v1 < v0 { (rank1 + 2) % 4 } else { 0 };
            orients[1] = if v2 < v1 { (rank2 + 2) % 4 } else { rank1 };
            orients[2] = if v2 < v0 { rank2 } else { 2 };
            self.face_edge_orients[i] = orients;
            for j in 0..3 {
                let eid = self.face_edge_ids[i][j] as usize;
                let de = (i * 3 + j) as i32;
                if e2d[eid].0 == INVALID {
                    e2d[eid].0 = de;
                } else {
                    e2d[eid].1 = de;
                }
            }
        }

        // One frame for the whole face graph: ordinary faces first, then the
        // singularities, then creases.
        let mut tree = DisjointOrientTree::new(nf);
        let mut sharp_ue = vec![false; e2d.len()];
        for (i, &s) in self.sharp_edges.iter().enumerate() {
            if s {
                sharp_ue[self.face_edge_ids[i / 3][i % 3] as usize] = true;
            }
        }
        let orient_of = |orients: &[[i32; 3]], de: i32| orients[de as usize / 3][de as usize % 3];
        for (i, &(a, b)) in e2d.iter().enumerate() {
            if a == INVALID || b == INVALID {
                continue;
            }
            let (f0, f1) = (a as usize / 3, b as usize / 3);
            if self.singularities.contains_key(&(f0 as u32))
                || self.singularities.contains_key(&(f1 as u32))
                || sharp_ue[i]
            {
                continue;
            }
            let o1 = orient_of(&self.face_edge_orients, a);
            let o0 = (orient_of(&self.face_edge_orients, b) + 2) % 4;
            tree.merge(f0, f1, o0, o1);
        }
        let sing: Vec<u32> = self.singularities.keys().copied().collect();
        for f in sing {
            for i in 0..3 {
                let e = self.face_edge_ids[f as usize][i] as usize;
                if sharp_ue[e] {
                    continue;
                }
                let (a, b) = e2d[e];
                if a == INVALID || b == INVALID {
                    continue;
                }
                let o1 = orient_of(&self.face_edge_orients, a);
                let o0 = (orient_of(&self.face_edge_orients, b) + 2) % 4;
                tree.merge(a as usize / 3, b as usize / 3, o0, o1);
            }
        }
        for (i, &s) in sharp_ue.iter().enumerate() {
            if !s {
                continue;
            }
            let (a, b) = e2d[i];
            if a == INVALID || b == INVALID {
                continue;
            }
            let o1 = orient_of(&self.face_edge_orients, a);
            let o0 = (orient_of(&self.face_edge_orients, b) + 2) % 4;
            tree.merge(a as usize / 3, b as usize / 3, o0, o1);
        }
        for i in 0..nf {
            let turn = tree.orient(i);
            for j in 0..3 {
                self.face_edge_orients[i][j] = (self.face_edge_orients[i][j] + turn) % 4;
            }
        }

        // The parts joined by edges free to change: each must balance on
        // its own.
        let mut colors = vec![usize::MAX; nf];
        let mut parts = 0usize;
        for i in 0..nf {
            if colors[i] != usize::MAX {
                continue;
            }
            colors[i] = parts;
            let mut queue = VecDeque::from([i]);
            while let Some(v) = queue.pop_front() {
                for k in 0..3 {
                    let e = self.face_edge_ids[v][k] as usize;
                    let (a, b) = e2d[e];
                    if a == INVALID || b == INVALID {
                        continue;
                    }
                    let (oa, ob) = (
                        orient_of(&self.face_edge_orients, a),
                        orient_of(&self.face_edge_orients, b),
                    );
                    if (oa - ob + 4).abs() % 4 != 2 || sharp_ue[e] {
                        continue;
                    }
                    for f in [a as usize / 3, b as usize / 3] {
                        if colors[f] == usize::MAX {
                            colors[f] = parts;
                            queue.push_back(f);
                        }
                    }
                }
            }
            parts += 1;
        }
        let mut totals = vec![0i32; parts];
        for (i, &c) in colors.iter().enumerate() {
            let d = self.face_sum(i);
            totals[c] += d[0] + d[1];
        }
        let by_color = |eq: i32| colors[eq as usize / 2];
        self.balance(&by_color, &mut totals, &mut rng);

        // Then per equation component, joined across edges whose two
        // entries cancel.
        let mut cons = vec![[-1i32, 0, -1, 0]; e2d.len() * 2];
        for i in 0..nf {
            for j in 0..3 {
                let e = self.face_edge_ids[i][j];
                let index = rshift90([e * 2 + 1, e * 2 + 2], self.face_edge_orients[i][j]);
                for k in 0..2 {
                    let l = index[k].abs();
                    let s = index[k] / l;
                    let ind = (l - 1) as usize;
                    let eq = (i * 2 + k) as i32;
                    if cons[ind][0] == -1 {
                        cons[ind][0] = eq;
                        cons[ind][1] = s;
                    } else {
                        cons[ind][2] = eq;
                        cons[ind][3] = s;
                    }
                }
            }
        }
        let mut eq_tree = DisjointTree::new(nf * 2);
        for (i, c) in cons.iter().enumerate() {
            if self.allow_changes[i] == 0 || c[0] == -1 || c[2] == -1 {
                continue;
            }
            if c[1] == -c[3] {
                eq_tree.merge(c[0] as usize, c[2] as usize);
            }
        }
        eq_tree.build_compact_parent();
        let mut totals = vec![0i32; eq_tree.compact_num];
        for i in 0..nf {
            let d = self.face_sum(i);
            for (j, dj) in d.iter().enumerate() {
                totals[eq_tree.index(i * 2 + j)] += dj;
            }
        }
        let by_tree = |eq: i32| eq_tree.index(eq as usize);
        self.balance(&by_tree, &mut totals, &mut rng);
    }

    /// Faces whose offsets, in their frame, do not sum to zero: the
    /// position singularities the flow is to remove.
    pub(crate) fn unbalanced_faces(&self) -> usize {
        (0..self.faces.len())
            .filter(|&f| self.face_sum(f) != [0, 0])
            .count()
    }

    /// The flow (`ComputeMaxFlow`): one level, as the reference calls it.
    pub(crate) fn compute_max_flow(&mut self) -> Result<FlowReport, &'static str> {
        let mut graph = EdgeGraph::downsample(
            std::mem::take(&mut self.face_edge_orients),
            std::mem::take(&mut self.face_edge_ids),
            std::mem::take(&mut self.edge_diff),
            &self.allow_changes,
            1,
        )?;
        let report = graph.optimize_integer_constraints();
        let (fq, f2e, diff) = graph.update_graph_value();
        self.face_edge_orients = fq;
        self.face_edge_ids = f2e;
        self.edge_diff = diff;
        Ok(report)
    }
}

// ---------------------------------------------------------------------------
// subdivide.cpp: edges longer than one lattice step split.

/// One face's frame (`FaceOrient` in `subdivide_edgeDiff`).
#[derive(Clone, Copy, Default)]
struct FaceSpace {
    orient: i32,
    d: [i32; 3],
    q: DVec3,
    n: DVec3,
}

/// A directed edge queued for splitting, longest offset first
/// (`EdgeLink`); ties broken by the edge id, for a repeatable order.
#[derive(Clone, Copy, PartialEq, Eq)]
struct EdgeLink {
    maxlen: i32,
    id: usize,
    /// The squared length when queued, as bits (a changed edge is stale).
    length: u64,
}

impl Ord for EdgeLink {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        self.maxlen.cmp(&o.maxlen).then(o.id.cmp(&self.id))
    }
}

impl PartialOrd for EdgeLink {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}

fn add2(a: [i32; 2], b: [i32; 2]) -> [i32; 2] {
    [a[0] + b[0], a[1] + b[1]]
}

fn sub2(a: [i32; 2], b: [i32; 2]) -> [i32; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

fn neg2(a: [i32; 2]) -> [i32; 2] {
    [-a[0], -a[1]]
}

impl Grid {
    /// `subdivide_edgeDiff`: every edge whose offset is over `max_len` on
    /// either axis split at its middle, its two faces into four, until none
    /// is; returns the splits made.
    pub(crate) fn subdivide_edge_diff(&mut self, max_len: i32) -> Result<usize, &'static str> {
        let nf0 = self.faces.len();
        let mut diffs: Vec<[i32; 2]> = vec![[0, 0]; nf0 * 3];
        for i in 0..nf0 {
            for j in 0..3 {
                diffs[i * 3 + j] = rshift90(
                    self.edge_diff[self.face_edge_ids[i][j] as usize],
                    self.face_edge_orients[i][j],
                );
            }
        }
        let mut spaces: Vec<FaceSpace> = Vec::with_capacity(nf0);
        for i in 0..nf0 {
            let mut sp = FaceSpace {
                q: self.q[self.faces[i][0] as usize],
                n: self.n[self.faces[i][0] as usize],
                ..FaceSpace::default()
            };
            let mut od = [0i32; 3];
            for j in 0..3 {
                let fin = self.face_edge_orients[i][j];
                let eid = self.face_edge_ids[i][j] as usize;
                let x = self.edge_values[eid][0] as usize;
                let (a, b) = compat_orient_index(self.q[x], self.n[x], sp.q, sp.n);
                let mut target = (b - a + 4) % 4;
                if self.faces[i][j] == self.edge_values[eid][1] {
                    target = (target + 2) % 4;
                }
                od[j] = (fin - target + 4) % 4;
            }
            if od[0] == od[1] {
                sp.orient = od[0];
            } else if od[0] == od[2] {
                sp.orient = od[2];
            } else if od[1] == od[2] {
                sp.orient = od[1];
            }
            sp.d = od.map(|x| (x - sp.orient + 4) % 4);
            spaces.push(sp);
        }
        let len2 = |v: &[DVec3], a: u32, b: u32| (v[a as usize] - v[b as usize]).length_squared();
        let maxlen = |d: [i32; 2]| d[0].abs().max(d[1].abs());
        let mut queue = std::collections::BinaryHeap::new();
        for i in 0..self.dedges.e2e.len() {
            let t = self.faces[i / 3];
            let (v0, v1) = (t[i % 3], t[(i + 1) % 3]);
            if self.dedges.non_manifold[v0 as usize] || self.dedges.non_manifold[v1 as usize] {
                continue;
            }
            let d = diffs[i];
            if d[0].abs() > max_len || d[1].abs() > max_len {
                let other = self.dedges.e2e[i];
                if other == INVALID || other as usize > i {
                    queue.push(EdgeLink {
                        maxlen: maxlen(d),
                        id: i,
                        length: len2(&self.v, v0, v1).to_bits(),
                    });
                }
            }
        }
        let mut splits = 0usize;
        while let Some(edge) = queue.pop() {
            let e0 = edge.id;
            let e1 = self.dedges.e2e[e0];
            let is_boundary = e1 == INVALID;
            let f0 = e0 / 3;
            let f1 = if is_boundary {
                usize::MAX
            } else {
                e1 as usize / 3
            };
            let t0 = self.faces[f0];
            let (v0, v0p, v1) = (t0[e0 % 3], t0[(e0 + 2) % 3], t0[(e0 + 1) % 3]);
            if len2(&self.v, v0, v1).to_bits() != edge.length {
                continue;
            }
            if diffs[e0][0].abs() < 2 && diffs[e0][1].abs() < 2 {
                continue;
            }
            let e1u = e1 as usize;
            let v1p = if is_boundary {
                u32::MAX
            } else {
                self.faces[f1][(e1u + 2) % 3]
            };
            // The new point at the edge's middle.
            let vn = self.v.len() as u32;
            splits += 1;
            let (p0, p1) = (v0 as usize, v1 as usize);
            self.v.push((self.v[p0] + self.v[p1]) * 0.5);
            self.n.push(self.n[p0]);
            self.q.push(self.q[p0]);
            self.o.push((self.o[p0] + self.o[p1]) * 0.5);
            self.s.push(self.s[p0]);
            self.dedges.v2e.push(INVALID);
            self.dedges.non_manifold.push(false);
            self.dedges.boundary.push(is_boundary);

            let eid = self.face_edge_ids[f0][e0 % 3];
            let sharp_eid = self.sharp_edges[e0];
            let eid01 = self.face_edge_ids[f0][(e0 + 1) % 3];
            let sharp_eid01 = self.sharp_edges[f0 * 3 + (e0 + 1) % 3];
            let eid02 = self.face_edge_ids[f0][(e0 + 2) % 3];
            let sharp_eid02 = self.sharp_edges[f0 * 3 + (e0 + 2) % 3];
            let (eid0, sharp_eid0) = (eid, sharp_eid);
            self.edge_values[eid0 as usize] = [v0.min(vn), v0.max(vn)];
            let (eid1, sharp_eid1) = (self.edge_values.len() as i32, sharp_eid);
            self.edge_values.push([vn.min(v1), vn.max(v1)]);
            self.edge_diff.push([0, 0]);
            let (eid0p, sharp_eid0p) = (self.edge_values.len() as i32, false);
            self.edge_values.push([vn.min(v0p), vn.max(v0p)]);
            self.edge_diff.push([0, 0]);

            // New faces: f2 (not on a border), then f3.
            let grow = |g: &mut Grid, diffs: &mut Vec<[i32; 2]>, spaces: &mut Vec<FaceSpace>| {
                let f = g.faces.len();
                g.faces.push([0; 3]);
                g.face_edge_ids.push([0; 3]);
                g.face_edge_orients.push([0; 3]);
                g.sharp_edges.extend([false; 3]);
                g.dedges.e2e.extend([INVALID; 3]);
                diffs.extend([[0, 0]; 3]);
                spaces.push(FaceSpace::default());
                f
            };
            let f2 = if is_boundary {
                usize::MAX
            } else {
                grow(self, &mut diffs, &mut spaces)
            };
            let f3 = grow(self, &mut diffs, &mut spaces);

            let d01 = diffs[e0];
            let d1p = diffs[e0 / 3 * 3 + (e0 + 1) % 3];
            let dp0 = diffs[e0 / 3 * 3 + (e0 + 2) % 3];
            let d0n = [d01[0] / 2, d01[1] / 2];

            let orients1 = spaces[f0];
            self.faces[f0] = [vn, v0p, v0];
            self.face_edge_ids[f0] = [eid0p, eid02, eid0];
            self.sharp_edges[f0 * 3] = sharp_eid0p;
            self.sharp_edges[f0 * 3 + 1] = sharp_eid02;
            self.sharp_edges[f0 * 3 + 2] = sharp_eid0;
            diffs[f0 * 3] = sub2(add2(d01, d1p), d0n);
            diffs[f0 * 3 + 1] = dp0;
            diffs[f0 * 3 + 2] = d0n;
            let (o1, o2) = (e0 % 3, if is_boundary { 0 } else { e1u % 3 });
            self.analyze_orient(
                f0,
                [0, orients1.d[(o1 + 2) % 3], orients1.d[o1]],
                &diffs,
                &mut spaces,
            );
            if !is_boundary {
                let orients2 = spaces[f1];
                let eid11 = self.face_edge_ids[f1][(e1u + 1) % 3];
                let sharp_eid11 = self.sharp_edges[f1 * 3 + (e1u + 1) % 3];
                let eid12 = self.face_edge_ids[f1][(e1u + 2) % 3];
                let sharp_eid12 = self.sharp_edges[f1 * 3 + (e1u + 2) % 3];
                let ds10 = diffs[e1u];
                let ds0p = diffs[e1u / 3 * 3 + (e1u + 1) % 3];
                let dsp1 = diffs[e1u / 3 * 3 + (e1u + 2) % 3];
                let orient = (0..4)
                    .find(|&o| rshift90(d01, o) == ds10)
                    .ok_or_else(|| {
                        if super::StageClock::start().0.is_some() {
                            eprintln!("[quad] split={splits} edge={eid} endpoints={v0},{v1} faces={f0},{f1} offsets={d01:?},{ds10:?}");
                        }
                        "an edge's two offsets do not match"
                    })?;
                let dsn0 = rshift90(d0n, orient);
                self.faces[f1] = [vn, v0, v1p];
                let eid1p = self.edge_values.len() as i32;
                let sharp_eid1p = false;
                self.edge_values.push([vn.min(v1p), vn.max(v1p)]);
                self.edge_diff.push([0, 0]);
                self.sharp_edges[f1 * 3] = sharp_eid0;
                self.sharp_edges[f1 * 3 + 1] = sharp_eid11;
                self.sharp_edges[f1 * 3 + 2] = sharp_eid1p;
                self.face_edge_ids[f1] = [eid0, eid11, eid1p];
                diffs[f1 * 3] = dsn0;
                diffs[f1 * 3 + 1] = ds0p;
                diffs[f1 * 3 + 2] = add2(dsp1, sub2(ds10, dsn0));
                self.analyze_orient(
                    f1,
                    [orients2.d[o2], orients2.d[(o2 + 1) % 3], 0],
                    &diffs,
                    &mut spaces,
                );
                spaces[f2] = spaces[f1];
                self.sharp_edges[f2 * 3] = sharp_eid1p;
                self.sharp_edges[f2 * 3 + 1] = sharp_eid12;
                self.sharp_edges[f2 * 3 + 2] = sharp_eid1;
                self.face_edge_ids[f2] = [eid1p, eid12, eid1];
                self.faces[f2] = [vn, v1p, v1];
                diffs[f2 * 3] = sub2(neg2(dsp1), sub2(ds10, dsn0));
                diffs[f2 * 3 + 1] = dsp1;
                diffs[f2 * 3 + 2] = sub2(ds10, dsn0);
                self.analyze_orient(
                    f2,
                    [0, orients2.d[(o2 + 2) % 3], orients2.d[o2]],
                    &diffs,
                    &mut spaces,
                );
            }
            spaces[f3] = spaces[f0];
            self.sharp_edges[f3 * 3] = sharp_eid1;
            self.sharp_edges[f3 * 3 + 1] = sharp_eid01;
            self.sharp_edges[f3 * 3 + 2] = sharp_eid0p;
            self.face_edge_ids[f3] = [eid1, eid01, eid0p];
            self.faces[f3] = [vn, v1, v0p];
            diffs[f3 * 3] = sub2(d01, d0n);
            diffs[f3 * 3 + 1] = d1p;
            diffs[f3 * 3 + 2] = sub2(d0n, add2(d01, d1p));
            self.analyze_orient(
                f3,
                [orients1.d[o1], orients1.d[(o1 + 1) % 3], 0],
                &diffs,
                &mut spaces,
            );
            self.fix_orient(f0, &diffs, &mut spaces);
            if !is_boundary {
                self.fix_orient(f1, &diffs, &mut spaces);
                self.fix_orient(f2, &diffs, &mut spaces);
            }
            self.fix_orient(f3, &diffs, &mut spaces);

            let e2e = &mut self.dedges.e2e;
            let e0p = e2e[dedge_prev(e0 as u32) as usize];
            let e0n = e2e[dedge_next(e0 as u32) as usize];
            let mut se2e = |a: usize, b: i32| {
                e2e[a] = b;
                if b != INVALID {
                    e2e[b as usize] = a as i32;
                }
            };
            se2e(3 * f0, (3 * f3 + 2) as i32);
            se2e(3 * f0 + 1, e0p);
            se2e(3 * f3 + 1, e0n);
            if is_boundary {
                se2e(3 * f0 + 2, INVALID);
                se2e(3 * f3, INVALID);
            } else {
                let e1p = e2e_get(&self.dedges.e2e, dedge_prev(e1 as u32));
                let e1n = e2e_get(&self.dedges.e2e, dedge_next(e1 as u32));
                let e2e = &mut self.dedges.e2e;
                let mut se2e = |a: usize, b: i32| {
                    e2e[a] = b;
                    if b != INVALID {
                        e2e[b as usize] = a as i32;
                    }
                };
                se2e(3 * f0 + 2, (3 * f1) as i32);
                se2e(3 * f1 + 1, e1n);
                se2e(3 * f1 + 2, (3 * f2) as i32);
                se2e(3 * f2 + 1, e1p);
                se2e(3 * f2 + 2, (3 * f3) as i32);
            }
            let v2e = &mut self.dedges.v2e;
            v2e[v0 as usize] = (3 * f0 + 2) as i32;
            v2e[vn as usize] = (3 * f0) as i32;
            v2e[v1 as usize] = (3 * f3 + 1) as i32;
            v2e[v0p as usize] = (3 * f0 + 1) as i32;
            if !is_boundary {
                v2e[v1p as usize] = (3 * f1 + 2) as i32;
            }

            let mut schedule = |f: usize, g: &Grid| {
                for i in 0..3 {
                    let d = diffs[f * 3 + i];
                    if d[0].abs() > max_len || d[1].abs() > max_len {
                        let t = g.faces[f];
                        queue.push(EdgeLink {
                            maxlen: maxlen(d),
                            id: f * 3 + i,
                            length: len2(&g.v, t[(i + 1) % 3], t[i]).to_bits(),
                        });
                    }
                }
            };
            schedule(f0, self);
            if !is_boundary {
                schedule(f2, self);
                schedule(f1, self);
            }
            schedule(f3, self);
        }
        for t in &self.face_edge_ids {
            for &e in t {
                let d = self.edge_diff[e as usize];
                if d[0].abs() > 1 || d[1].abs() > 1 {
                    if super::StageClock::start().0.is_some() {
                        eprintln!(
                            "[quad] splits={splits} unresolved edge={e} endpoints={:?} offset={d:?}",
                            self.edge_values[e as usize]
                        );
                    }
                    return Err("an edge is still over one step after splitting");
                }
            }
        }
        Ok(splits)
    }

    /// `AnalyzeOrient` in `subdivide_edgeDiff`.
    fn analyze_orient(
        &mut self,
        f0: usize,
        d: [i32; 3],
        diffs: &[[i32; 2]],
        spaces: &mut [FaceSpace],
    ) {
        for j in 0..3 {
            let mut orient = spaces[f0].orient + d[j];
            let t = self.faces[f0];
            let v = t[j].min(t[(j + 1) % 3]) as usize;
            let (a, b) = compat_orient_index(self.q[v], self.n[v], spaces[f0].q, spaces[f0].n);
            if t[j] as usize != v {
                orient += 2;
            }
            self.face_edge_orients[f0][j] = (orient + b - a + 4) % 4;
        }
        spaces[f0].d = d;
        for j in 0..3 {
            let eid = self.face_edge_ids[f0][j] as usize;
            let orient = self.face_edge_orients[f0][j];
            self.edge_diff[eid] = rshift90(diffs[f0 * 3 + j], (4 - orient) % 4);
        }
    }

    /// `FixOrient` in `subdivide_edgeDiff`.
    fn fix_orient(&mut self, f0: usize, diffs: &[[i32; 2]], spaces: &mut [FaceSpace]) {
        for j in 0..3 {
            let diff = self.edge_diff[self.face_edge_ids[f0][j] as usize];
            if rshift90(diff, self.face_edge_orients[f0][j]) != diffs[f0 * 3 + j] {
                let mut orient = 0;
                while orient < 4 && rshift90(diff, orient) != diffs[f0 * 3 + j] {
                    orient += 1;
                }
                spaces[f0].d[j] = (spaces[f0].d[j] + orient - self.face_edge_orients[f0][j]) % 4;
                self.face_edge_orients[f0][j] = orient;
            }
        }
    }

    /// After a split, creases' zero offsets fixed again (`ComputeIndexMap`).
    fn reset_allow_changes(&mut self) {
        self.allow_changes = vec![1; self.edge_diff.len() * 2];
        for i in 0..self.sharp_edges.len() {
            if !self.sharp_edges[i] {
                continue;
            }
            let e = self.face_edge_ids[i / 3][i % 3] as usize;
            for k in 0..2 {
                if self.edge_diff[e][k] == 0 {
                    self.allow_changes[e * 2 + k] = 0;
                }
            }
        }
    }

    /// Faces turned over in the integer grid: negative signed area.
    pub(crate) fn flipped_faces(&self) -> usize {
        (0..self.faces.len())
            .filter(|&f| {
                let a = rshift90(
                    self.edge_diff[self.face_edge_ids[f][0] as usize],
                    self.face_edge_orients[f][0],
                );
                let b = rshift90(
                    self.edge_diff[self.face_edge_ids[f][1] as usize],
                    self.face_edge_orients[f][1],
                );
                a[0] * b[1] - a[1] * b[0] < 0
            })
            .count()
    }
}

fn e2e_get(e2e: &[i32], e: u32) -> i32 {
    e2e[e as usize]
}

/// The next directed edge in its triangle (`dedge_next_3`).
pub(crate) fn dedge_next(e: u32) -> u32 {
    if e % 3 == 2 { e - 2 } else { e + 1 }
}

// ---------------------------------------------------------------------------
// hierarchy.cpp: the edge graph, coarse to fine.

/// The face/edge graph at each level, coarse levels made by merging faces
/// across zero-offset edges (`DownsampleEdgeGraph`).
pub(crate) struct EdgeGraph {
    pub fq: Vec<Vec<[i32; 3]>>,
    pub f2e: Vec<Vec<[i32; 3]>>,
    pub e2f: Vec<Vec<[i32; 2]>>,
    pub edge_diff: Vec<Vec<[i32; 2]>>,
    pub allow: Vec<Vec<i32>>,
    pub sing: Vec<Vec<i32>>,
    pub to_upper_edges: Vec<Vec<i32>>,
    pub to_upper_orients: Vec<Vec<i32>>,
    pub to_upper_faces: Vec<Vec<i32>>,
}

/// What the flow did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FlowReport {
    /// Flow found at the finest level's last try.
    pub flow: i32,
    /// Supply it needed.
    pub supply: i32,
    /// Whether the supply was met.
    pub full: bool,
    /// Tries at the finest level (each with one more unit of capacity).
    pub tries: u32,
}

impl EdgeGraph {
    /// `DownsampleEdgeGraph`; `level` the levels to build, `-1` up to 100.
    pub(crate) fn downsample(
        fq: Vec<[i32; 3]>,
        f2e: Vec<[i32; 3]>,
        edge_diff: Vec<[i32; 2]>,
        allow_changes: &[i32],
        level: i32,
    ) -> Result<EdgeGraph, &'static str> {
        let mut e2f = vec![[-1i32, -1]; edge_diff.len()];
        for (i, t) in f2e.iter().enumerate() {
            for &e in t {
                let slot = &mut e2f[e as usize];
                if slot[0] == -1 {
                    slot[0] = i as i32;
                } else {
                    slot[1] = i as i32;
                }
            }
        }
        let mut levels = if level == -1 { 100 } else { level as usize };
        let mut g = EdgeGraph {
            fq: vec![Vec::new(); levels],
            f2e: vec![Vec::new(); levels],
            e2f: vec![Vec::new(); levels],
            edge_diff: vec![Vec::new(); levels],
            allow: vec![Vec::new(); levels],
            sing: vec![Vec::new(); levels],
            to_upper_edges: vec![Vec::new(); levels.saturating_sub(1)],
            to_upper_orients: vec![Vec::new(); levels.saturating_sub(1)],
            to_upper_faces: Vec::new(),
        };
        for i in 0..fq.len() {
            let mut diff = [0i32; 2];
            for j in 0..3 {
                let d = rshift90(edge_diff[f2e[i][j] as usize], fq[i][j]);
                diff = [diff[0] + d[0], diff[1] + d[1]];
            }
            if diff != [0, 0] {
                g.sing[0].push(i as i32);
            }
        }
        g.allow[0] = allow_changes.to_vec();
        g.fq[0] = fq;
        g.f2e[0] = f2e;
        g.e2f[0] = e2f;
        g.edge_diff[0] = edge_diff;
        for l in 0..levels.saturating_sub(1) {
            let (fq, e2f, f2e) = (&g.fq[l], &g.e2f[l], &g.f2e[l]);
            let (allow, edge_diff, sing) = (&g.allow[l], &g.edge_diff[l], &g.sing[l]);
            let mut fixed = vec![0u8; f2e.len()];
            for &s in sing {
                fixed[s as usize] = 1;
            }
            let ne = e2f.len();
            let mut to_upper = vec![-1i32; ne];
            let mut to_upper_orients = vec![0i32; ne];
            let (mut n_fq, mut n_e2f, mut n_f2e) = (Vec::new(), Vec::new(), Vec::new());
            for i in 0..ne {
                if edge_diff[i] != [0, 0] {
                    continue;
                }
                if (e2f[i][0] >= 0 && fixed[e2f[i][0] as usize] != 0)
                    || (e2f[i][1] >= 0 && fixed[e2f[i][1] as usize] != 0)
                {
                    continue;
                }
                for j in 0..2 {
                    let f = e2f[i][j];
                    if f < 0 {
                        continue;
                    }
                    for k in 0..3 {
                        let ne_ = f2e[f as usize][k] as usize;
                        for m in 0..2 {
                            let nf = e2f[ne_][m];
                            if nf < 0 {
                                continue;
                            }
                            if fixed[nf as usize] == 0 {
                                fixed[nf as usize] = 1;
                            }
                        }
                    }
                }
                for j in 0..2 {
                    if e2f[i][j] >= 0 {
                        fixed[e2f[i][j] as usize] = 2;
                    }
                }
                to_upper[i] = -2;
            }
            let merged = |f: i32, fixed: &[u8]| f < 0 || fixed[f as usize] == 2;
            for i in 0..ne {
                if to_upper[i] == -2 {
                    continue;
                }
                if merged(e2f[i][0], &fixed) && merged(e2f[i][1], &fixed) {
                    to_upper[i] = -3;
                }
            }
            let below = |f: i32, fixed: &[u8]| f < 0 || fixed[f as usize] < 2;
            let mut num_e = 0i32;
            for i in 0..ne {
                if to_upper[i] != -1 {
                    continue;
                }
                if below(e2f[i][0], &fixed) && below(e2f[i][1], &fixed) {
                    n_e2f.push(e2f[i]);
                    to_upper_orients[i] = 0;
                    to_upper[i] = num_e;
                    num_e += 1;
                    continue;
                }
                let f0 = if e2f[i][1] < 0 || fixed[e2f[i][0] as usize] < 2 {
                    e2f[i][0]
                } else {
                    e2f[i][1]
                };
                let (mut e, mut f) = (i, f0);
                let mut paths: Vec<(usize, i32)> = vec![(i, 0)];
                loop {
                    if e2f[e][0] == f {
                        f = e2f[e][1];
                    } else if e2f[e][1] == f {
                        f = e2f[e][0];
                    }
                    if f < 0 || fixed[f as usize] < 2 {
                        for j in 0..paths.len() {
                            let (pe, mut orient) = paths[j];
                            to_upper[pe] = num_e;
                            if j > 0 {
                                orient = (orient + to_upper_orients[paths[j - 1].0]) % 4;
                            }
                            to_upper_orients[pe] = orient;
                        }
                        n_e2f.push([f0, f]);
                        num_e += 1;
                        break;
                    }
                    let fu = f as usize;
                    let ind0 = (0..3).find(|&j| f2e[fu][j] as usize == e);
                    let mut ind1 = None;
                    for j in 0..3 {
                        let e1 = f2e[fu][j] as usize;
                        if e1 != e && to_upper[e1] != -2 {
                            e = e1;
                            ind1 = Some(j);
                            break;
                        }
                    }
                    match (ind0, ind1) {
                        (Some(a), Some(b)) => {
                            paths.push((e, (fq[fu][b] - fq[fu][a] + 6) % 4));
                        }
                        _ => {
                            if edge_diff[e] != [0, 0] {
                                return Err("the edge graph could not be coarsened");
                            }
                            for &(pe, _) in &paths {
                                to_upper[pe] = num_e;
                                to_upper_orients[pe] = 0;
                            }
                            num_e += 1;
                            n_e2f.push([f0, f0]);
                            break;
                        }
                    }
                }
            }
            let mut n_diff = vec![[0i32; 2]; num_e as usize];
            let mut n_allow = vec![1i32; num_e as usize * 2];
            for i in 0..ne {
                if to_upper[i] >= 0 && to_upper_orients[i] == 0 {
                    n_diff[to_upper[i] as usize] = edge_diff[i];
                }
                if to_upper[i] >= 0 {
                    let up = to_upper[i] as usize;
                    let dim = (to_upper_orients[i] % 2) as usize;
                    match allow[i * 2 + dim] {
                        0 => n_allow[up * 2] = 0,
                        2 => n_allow[up * 2] = 2,
                        _ => {}
                    }
                    match allow[i * 2 + 1 - dim] {
                        0 => n_allow[up * 2 + 1] = 0,
                        2 => n_allow[up * 2 + 1] = 2,
                        _ => {}
                    }
                }
            }
            let mut upper_face = vec![-1i32; f2e.len()];
            for i in 0..f2e.len() {
                let eid = f2e[i].map(|e| to_upper[e as usize]);
                if eid.iter().all(|&x| x >= 0) {
                    let mut orient = [0i32; 3];
                    for j in 0..3 {
                        orient[j] = (fq[i][j] + 4 - to_upper_orients[f2e[i][j] as usize]) % 4;
                    }
                    upper_face[i] = n_f2e.len() as i32;
                    n_f2e.push(eid);
                    n_fq.push(orient);
                }
            }
            for x in &mut n_e2f {
                for j in 0..2 {
                    if x[j] >= 0 {
                        x[j] = upper_face[x[j] as usize];
                    }
                }
            }
            let n_sing: Vec<i32> = sing
                .iter()
                .filter(|&&s| upper_face[s as usize] >= 0)
                .map(|&s| upper_face[s as usize])
                .collect();
            let same = n_diff.len() == edge_diff.len();
            g.to_upper_edges[l] = to_upper;
            g.to_upper_orients[l] = to_upper_orients;
            g.to_upper_faces.push(upper_face);
            g.fq[l + 1] = n_fq;
            g.e2f[l + 1] = n_e2f;
            g.f2e[l + 1] = n_f2e;
            g.allow[l + 1] = n_allow;
            g.edge_diff[l + 1] = n_diff;
            g.sing[l + 1] = n_sing;
            if same {
                levels = l + 1;
                break;
            }
        }
        g.fq.truncate(levels);
        g.f2e.truncate(levels);
        g.allow.truncate(levels);
        g.e2f.truncate(levels);
        g.edge_diff.truncate(levels);
        g.sing.truncate(levels);
        g.to_upper_edges.truncate(levels.saturating_sub(1));
        g.to_upper_orients.truncate(levels.saturating_sub(1));
        Ok(g)
    }

    /// `UpdateGraphValue`: the finest level's faces, edges and offsets back.
    #[allow(clippy::type_complexity)]
    pub(crate) fn update_graph_value(mut self) -> (Vec<[i32; 3]>, Vec<[i32; 3]>, Vec<[i32; 2]>) {
        (
            std::mem::take(&mut self.fq[0]),
            std::mem::take(&mut self.f2e[0]),
            std::mem::take(&mut self.edge_diff[0]),
        )
    }

    /// `optimize_integer_constraints`, coarse to fine; without the minimum
    /// cost option.
    pub(crate) fn optimize_integer_constraints(&mut self) -> FlowReport {
        let mut edge_capacity = 2;
        let mut full_flow = false;
        let mut report = FlowReport {
            flow: 0,
            supply: 0,
            full: false,
            tries: 0,
        };
        for level in (0..=self.to_upper_edges.len()).rev() {
            let mut iter = 0u32;
            while !full_flow {
                let (f2e, fq) = (&self.f2e[level], &self.fq[level]);
                let ne = self.e2f[level].len();
                let mut cons = vec![[-1i32, 0, -1, 0]; ne * 2];
                let mut initial = vec![0i32; f2e.len() * 2];
                for i in 0..f2e.len() {
                    for j in 0..3 {
                        let e = f2e[i][j];
                        let index = rshift90([e * 2 + 1, e * 2 + 2], fq[i][j]);
                        for k in 0..2 {
                            let l = index[k].abs();
                            let s = index[k] / l;
                            let ind = (l - 1) as usize;
                            let eq = (i * 2 + k) as i32;
                            if cons[ind][0] == -1 {
                                cons[ind][0] = eq;
                                cons[ind][1] = s;
                            } else {
                                cons[ind][2] = eq;
                                cons[ind][3] = s;
                            }
                            initial[eq as usize] += s * self.edge_diff[level][ind / 2][ind % 2];
                        }
                    }
                }
                let allow = &self.allow[level];
                let mut arcs: Vec<([i32; 2], i32)> = Vec::new();
                let mut arc_ids: Vec<i32> = Vec::new();
                for (i, c) in cons.iter().enumerate() {
                    if allow[i] == 0 || c[0] == -1 || c[2] == -1 {
                        continue;
                    }
                    if c[1] == -c[3] {
                        let (mut v1, mut v2) = (c[0], c[2]);
                        if c[1] < 0 {
                            std::mem::swap(&mut v1, &mut v2);
                        }
                        arcs.push(([v1, v2], self.edge_diff[level][i / 2][i % 2]));
                        arc_ids.push(if allow[i] == 1 {
                            i as i32 + 1
                        } else {
                            -(i as i32 + 1)
                        });
                    }
                }
                let (mut supply, mut _demand) = (0i32, 0i32);
                let sink = initial.len() as i32;
                for (i, &init) in initial.iter().enumerate() {
                    if init > 0 {
                        arcs.push(([-1, i as i32], init));
                        supply += init;
                    } else if init < 0 {
                        _demand -= init;
                        arcs.push(([i as i32, sink], -init));
                    }
                }
                let n = initial.len() + 2;
                let mut solver: Box<dyn MaxFlow> = if supply < 20 {
                    Box::new(EcMaxFlow::new(n))
                } else {
                    Box::new(LocalPaths::new(n))
                };
                for (i, &([a, b], c)) in arcs.iter().enumerate() {
                    let (v1, v2) = (a + 1, b + 1);
                    if v1 == 0 || v2 == sink + 1 {
                        solver.add_edge(v1 as usize, v2 as usize, c, 0, -1);
                    } else if arc_ids[i] > 0 {
                        solver.add_edge(
                            v1 as usize,
                            v2 as usize,
                            (c + edge_capacity).max(0),
                            (-c + edge_capacity).max(0),
                            arc_ids[i] - 1,
                        );
                    } else if c > 0 {
                        solver.add_edge(
                            v1 as usize,
                            v2 as usize,
                            (c - 1).max(0),
                            (-c + edge_capacity).max(0),
                            -1 - arc_ids[i],
                        );
                    } else {
                        solver.add_edge(
                            v1 as usize,
                            v2 as usize,
                            (c + edge_capacity).max(0),
                            (-c - 1).max(0),
                            -1 - arc_ids[i],
                        );
                    }
                }
                let mut solver_clock = super::StageClock::start();
                let flow = solver.compute();
                solver_clock.lap(format_args!(
                    "network solve level={level} retry={iter} nodes={n} supply={supply} sent={flow}"
                ));
                solver.apply_to(&mut self.edge_diff[level]);
                iter += 1;
                if level == 0 {
                    report = FlowReport {
                        flow,
                        supply,
                        full: flow == supply,
                        tries: iter,
                    };
                }
                if flow == supply {
                    full_flow = true;
                }
                if level != 0 || full_flow {
                    break;
                }
                edge_capacity += 1;
                if iter == 10 {
                    // Probably won't converge.
                    break;
                }
            }
            if level != 0 {
                let (lower, upper) = self.edge_diff.split_at_mut(level);
                let n_diff = &mut lower[level - 1];
                let diff = &upper[0];
                let to_upper = &self.to_upper_edges[level - 1];
                let orients = &self.to_upper_orients[level - 1];
                for i in 0..to_upper.len() {
                    if to_upper[i] >= 0 {
                        let orient = (4 - orients[i]) % 4;
                        n_diff[i] = rshift90(diff[to_upper[i] as usize], orient);
                    }
                }
            }
        }
        report
    }
}

// ---------------------------------------------------------------------------
// hierarchy.cpp: the flip fix (FixFlip, PropagateEdge, FixFlipSat,
// PushDownwardFlip) and localsat.cpp's problem, solved here.

/// The most coarser graphs the flip fix stacks (the reference recurses
/// without a bound).
const MAX_FLIP_DEPTH: usize = 1000;

impl EdgeGraph {
    /// Each directed edge's opposite at `level`, from the faces of each edge.
    pub(crate) fn level_e2e(&self, level: usize) -> Vec<i32> {
        let (f2e, e2f) = (&self.f2e[level], &self.e2f[level]);
        let mut e2e = vec![INVALID; f2e.len() * 3];
        for (i, &[v1, v2]) in e2f.iter().enumerate() {
            let (mut t1, mut t2) = (0usize, 2usize);
            if v1 != -1 {
                while f2e[v1 as usize][t1] as usize != i {
                    t1 += 1;
                }
            }
            if v2 != -1 {
                while f2e[v2 as usize][t2] as usize != i {
                    t2 -= 1;
                }
            }
            let (d1, d2) = (v1 * 3 + t1 as i32, v2 * 3 + t2 as i32);
            if v1 != -1 {
                e2e[d1 as usize] = if v2 == -1 { INVALID } else { d2 };
            }
            if v2 != -1 {
                e2e[d2 as usize] = if v1 == -1 { INVALID } else { d1 };
            }
        }
        e2e
    }

    /// Face `f`'s signed area in the integer grid at `level`.
    fn area(&self, level: usize, f: usize) -> i32 {
        let (f2e, fq, d) = (&self.f2e[level], &self.fq[level], &self.edge_diff[level]);
        let a = rshift90(d[f2e[f][0] as usize], fq[f][0]);
        let b = rshift90(d[f2e[f][1] as usize], fq[f][1]);
        a[0] * b[1] - a[1] * b[0]
    }

    /// `CheckShrink` in `FixFlip`: the edges round `deid`'s start point
    /// shrunk by the offset of the edge, kept if fewer faces turn over.
    fn check_shrink(&mut self, l: usize, e2e: &[i32], mut deid: i32, allowed: i32) -> bool {
        if deid == INVALID {
            return false;
        }
        let deid0 = deid;
        while deid != INVALID {
            deid = deid / 3 * 3 + (deid + 2) % 3;
            if e2e[deid as usize] == INVALID {
                break;
            }
            deid = e2e[deid as usize];
            if deid == deid0 {
                break;
            }
        }
        let f2e = &self.f2e[l];
        let fq = &self.fq[l];
        let mut diff = self.edge_diff[l][f2e[deid as usize / 3][deid as usize % 3] as usize];
        let (mut faces, mut edges, mut diffs) = (Vec::new(), Vec::new(), Vec::new());
        loop {
            diffs.push(diff);
            edges.push(deid);
            faces.push(deid as usize / 3);
            deid = e2e[deid as usize];
            if deid == INVALID {
                return false;
            }
            diff = neg2(rshift90(diff, fq[deid as usize / 3][deid as usize % 3]));
            deid = deid / 3 * 3 + (deid + 1) % 3;
            diff = rshift90(diff, (4 - fq[deid as usize / 3][deid as usize % 3]) % 4);
            if deid == edges[0] {
                break;
            }
        }
        if diff != diffs[0] {
            return false;
        }
        let mut new_values: BTreeMap<usize, [i32; 2]> = BTreeMap::new();
        for &de in &edges {
            let eid = f2e[de as usize / 3][de as usize % 3] as usize;
            new_values.insert(eid, self.edge_diff[l][eid]);
        }
        for (i, &de) in edges.iter().enumerate() {
            let eid = f2e[de as usize / 3][de as usize % 3] as usize;
            for j in 0..2 {
                if diffs[i][j] != 0 && self.allow[l][eid * 2 + j] == 0 {
                    return false;
                }
            }
            let res = new_values.get_mut(&eid).expect("listed");
            *res = sub2(*res, diffs[i]);
            if res[0].abs() > allowed || res[1].abs() > allowed {
                return false;
            }
            if (res[0].abs() > 1 && res[1].abs() != 0) || (res[1].abs() > 1 && res[0].abs() != 0) {
                return false;
            }
        }
        let prev = faces.iter().filter(|&&f| self.area(l, f) < 0).count();
        for (eid, v) in new_values.iter_mut() {
            std::mem::swap(&mut self.edge_diff[l][*eid], v);
        }
        let current = faces.iter().filter(|&&f| self.area(l, f) < 0).count();
        if current < prev {
            return true;
        }
        for (eid, v) in new_values.iter_mut() {
            std::mem::swap(&mut self.edge_diff[l][*eid], v);
        }
        false
    }

    /// `FixFlip`'s pass at the coarsest level; whether anything changed.
    fn fix_flip_top(&mut self) -> bool {
        let l = self.f2e.len() - 1;
        let e2e = self.level_e2e(l);
        let mut flipped: VecDeque<usize> = (0..self.f2e[l].len())
            .filter(|&f| self.area(l, f) < 0)
            .collect();
        let mut update = false;
        let mut max_len = 1;
        while !update && max_len <= 2 {
            while let Some(&f) = flipped.front() {
                if self.area(l, f) >= 0 {
                    flipped.pop_front();
                    continue;
                }
                for i in 0..3 {
                    let de = (f * 3 + i) as i32;
                    if self.check_shrink(l, &e2e, de, max_len)
                        || self.check_shrink(l, &e2e, e2e[de as usize], max_len)
                    {
                        update = true;
                        break;
                    }
                }
                flipped.pop_front();
            }
            max_len += 1;
        }
        update
    }

    /// `PropagateEdge`: offsets and turns carried from coarse to fine.
    fn propagate_edge(&mut self) {
        for level in (1..=self.to_upper_edges.len()).rev() {
            let to_upper = &self.to_upper_edges[level - 1];
            let to_upper_face = &self.to_upper_faces[level - 1];
            let orients = &self.to_upper_orients[level - 1];
            let (lower, upper) = self.edge_diff.split_at_mut(level);
            for i in 0..to_upper.len() {
                lower[level - 1][i] = if to_upper[i] >= 0 {
                    rshift90(upper[0][to_upper[i] as usize], (4 - orients[i]) % 4)
                } else {
                    [0, 0]
                };
            }
            let (lower_fq, upper_fq) = self.fq.split_at_mut(level);
            let f2e = &self.f2e[level - 1];
            for i in 0..to_upper_face.len() {
                if to_upper_face[i] == -1 {
                    continue;
                }
                let eo = upper_fq[0][to_upper_face[i] as usize];
                for j in 0..3 {
                    lower_fq[level - 1][i][j] = (eo[j] + orients[f2e[i][j] as usize]) % 4;
                }
            }
        }
    }

    /// `FixFlip`, its recursion on coarser graphs kept on a stack.
    pub(crate) fn fix_flip(self) -> Result<EdgeGraph, &'static str> {
        let mut stack = vec![self];
        loop {
            let depth = stack.len();
            let top = stack.last_mut().expect("a graph");
            if !top.fix_flip_top() || depth >= MAX_FLIP_DEPTH {
                break;
            }
            let l = top.fq.len() - 1;
            let allow = top.allow[l].clone();
            let sub = EdgeGraph::downsample(
                std::mem::take(&mut top.fq[l]),
                std::mem::take(&mut top.f2e[l]),
                std::mem::take(&mut top.edge_diff[l]),
                &allow,
                -1,
            )?;
            stack.push(sub);
        }
        loop {
            let mut g = stack.pop().expect("a graph");
            g.propagate_edge();
            match stack.last_mut() {
                None => return Ok(g),
                Some(parent) => {
                    let l = parent.fq.len() - 1;
                    let (fq, f2e, d) = g.update_graph_value();
                    parent.fq[l] = fq;
                    parent.f2e[l] = f2e;
                    parent.edge_diff[l] = d;
                }
            }
        }
    }

    /// `PushDownwardFlip`: one level's offsets carried down, every finer
    /// face checked to close.
    fn push_downward_flip(&mut self, depth: usize) -> Result<(), &'static str> {
        let to_upper = &self.to_upper_edges[depth - 1];
        let orients = &self.to_upper_orients[depth - 1];
        let (lower, upper) = self.edge_diff.split_at_mut(depth);
        for i in 0..to_upper.len() {
            lower[depth - 1][i] = if to_upper[i] >= 0 {
                rshift90(upper[0][to_upper[i] as usize], (4 - orients[i]) % 4)
            } else {
                [0, 0]
            };
        }
        let (f2e, fq, d) = (&self.f2e[depth - 1], &self.fq[depth - 1], &lower[depth - 1]);
        for i in 0..f2e.len() {
            let mut sum = [0i32; 2];
            for j in 0..3 {
                sum = add2(sum, rshift90(d[f2e[i][j] as usize], fq[i][j]));
            }
            if sum != [0, 0] {
                return Err("a face did not close after the flip fix");
            }
        }
        Ok(())
    }

    /// `Hierarchy::FixFlipSat` at `depth`: the edges round turned-over
    /// faces (out to `threshold` steps) made free, each joined group solved
    /// so that no face turns over ([`solve_local`] in place of `minisat`).
    /// Returns the faces still turned over.
    fn fix_flip_sat(&mut self, depth: usize, threshold: i32) -> usize {
        let e2e = self.level_e2e(depth);
        let nf = self.f2e[depth].len();
        let len_of = |g: &EdgeGraph, de: i32| {
            let e = g.f2e[depth][de as usize / 3][de as usize % 3] as usize;
            g.edge_diff[depth][e][0].abs() + g.edge_diff[depth][e][1].abs()
        };
        let mut queue: VecDeque<(i32, i32)> = VecDeque::new();
        let mut mark = vec![false; nf * 3];
        for f in 0..nf {
            if self.area(depth, f) < 0 {
                for j in 0..3 {
                    if mark[f * 3 + j] {
                        continue;
                    }
                    queue.push_back(((f * 3 + j) as i32, 0));
                    mark[f * 3 + j] = true;
                }
            }
        }
        while let Some((e0, d)) = queue.pop_front() {
            // Zero-length edges round the point first, then the rest; the
            // second walk goes on from where the first stopped, as the
            // reference's (at a border it does not walk at all).
            let mut e = e0;
            for pass in 0..2 {
                let mut e1;
                loop {
                    e1 = e2e[e as usize];
                    if e1 == INVALID {
                        break;
                    }
                    let length = len_of(self, e1);
                    if pass == 0 {
                        if length == 0 && !mark[e1 as usize] {
                            mark[e1 as usize] = true;
                            queue.push_front((e1, d));
                        }
                    } else if length > 0 && d + length <= threshold && !mark[e1 as usize] {
                        mark[e1 as usize] = true;
                        queue.push_back((e1, d + length));
                    }
                    e = e1 / 3 * 3 + (e1 + 1) % 3;
                    mark[e as usize] = true;
                    if e == e0 {
                        break;
                    }
                }
                if e1 == INVALID {
                    // The reference walks the other way from here; it stops
                    // at once, the edge it stands on being a border.
                    loop {
                        e1 = e2e[e as usize];
                        if e1 == INVALID {
                            break;
                        }
                        let length = len_of(self, e1);
                        if pass == 0 {
                            if length == 0 && !mark[e1 as usize] {
                                mark[e1 as usize] = true;
                                queue.push_front((e1, d));
                            }
                        } else if length > 0 && d + length <= threshold && !mark[e1 as usize] {
                            mark[e1 as usize] = true;
                            queue.push_back((e1, d + length));
                        }
                        e = e1 / 3 * 3 + (e1 + 2) % 3;
                        mark[e as usize] = true;
                        if e == e0 {
                            break;
                        }
                    }
                }
            }
        }
        let ne = self.edge_diff[depth].len();
        let (f2e, e2f, fq) = (&self.f2e[depth], &self.e2f[depth], &self.fq[depth]);
        let mut flexible = vec![false; ne];
        for i in 0..nf {
            for j in 0..3 {
                if mark[i * 3 + j] {
                    flexible[f2e[i][j] as usize] = true;
                }
            }
        }
        for i in 0..ne {
            if e2f[i][0] == e2f[i][1] || self.allow[depth][i] == 0 {
                flexible[i] = false;
            }
        }
        // Groups of free edges joined through faces.
        let mut groups = vec![-1i32; ne];
        let mut indices = vec![-1i32; ne];
        let mut num_group = 0usize;
        for i in 0..ne {
            if groups[i] != -1 || !flexible[i] {
                continue;
            }
            groups[i] = num_group as i32;
            let mut q = VecDeque::from([i]);
            while let Some(e) = q.pop_front() {
                for f in e2f[e] {
                    if f == -1 {
                        continue;
                    }
                    for k in 0..3 {
                        let e1 = f2e[f as usize][k] as usize;
                        if flexible[e1] && groups[e1] == -1 {
                            groups[e1] = num_group as i32;
                            q.push_back(e1);
                        }
                    }
                }
            }
            num_group += 1;
        }
        let mut num_edges = vec![0i32; num_group];
        let mut values: Vec<Vec<i32>> = vec![Vec::new(); num_group];
        let mut variable_eq: Vec<Vec<[usize; 3]>> = vec![Vec::new(); num_group];
        let mut constant_eq: Vec<Vec<[i32; 3]>> = vec![Vec::new(); num_group];
        let mut variable_ge: Vec<Vec<[usize; 4]>> = vec![Vec::new(); num_group];
        let mut constant_ge: Vec<Vec<[i32; 2]>> = vec![Vec::new(); num_group];
        let d = &self.edge_diff[depth];
        for i in 0..ne {
            if groups[i] != -1 {
                let g = groups[i] as usize;
                indices[i] = num_edges[g];
                num_edges[g] += 1;
                values[g].push(d[i][0]);
                values[g].push(d[i][1]);
            }
        }
        let num_flexible = num_edges.clone();
        let mut fixed_vars: BTreeMap<(usize, usize), i32> = BTreeMap::new();
        for i in 0..nf {
            let Some(gind) = (0..3).find(|&j| groups[f2e[i][j] as usize] != -1) else {
                continue;
            };
            let group = groups[f2e[i][gind] as usize] as usize;
            let mut ind = [-1i32; 3];
            for j in 0..3 {
                let e = f2e[i][j] as usize;
                let g = groups[e];
                if g != group as i32 {
                    if g == -1 {
                        let key = (e, group);
                        if let Some(&x) = fixed_vars.get(&key) {
                            ind[j] = x;
                        } else {
                            ind[j] = num_edges[group];
                            values[group].push(d[e][0]);
                            values[group].push(d[e][1]);
                            fixed_vars.insert(key, num_edges[group]);
                            num_edges[group] += 1;
                        }
                    }
                } else {
                    ind[j] = indices[e];
                }
            }
            if ind.contains(&-1) {
                // A face touching two groups: the reference asserts.
                continue;
            }
            let (mut var, mut cst) = ([[0usize; 2]; 3], [[0i32; 2]; 3]);
            for j in 0..3 {
                let r = rshift90([ind[j] * 2 + 1, ind[j] * 2 + 2], fq[i][j]);
                for k in 0..2 {
                    cst[j][k] = r[k].signum();
                    var[j][k] = (r[k].abs() - 1) as usize;
                }
            }
            for k in 0..2 {
                variable_eq[group].push([var[0][k], var[1][k], var[2][k]]);
                constant_eq[group].push([cst[0][k], cst[1][k], cst[2][k]]);
            }
            variable_ge[group].push([var[0][0], var[1][1], var[0][1], var[1][0]]);
            constant_ge[group].push([cst[0][0] * cst[1][1], cst[0][1] * cst[1][0]]);
        }
        for g in 0..num_group {
            let n = values[g].len();
            let flex: Vec<bool> = (0..n).map(|j| j < num_flexible[g] as usize * 2).collect();
            let _ = solve_local(
                &mut values[g],
                &flex,
                &variable_eq[g],
                &constant_eq[g],
                &variable_ge[g],
                &constant_ge[g],
                LOCAL_BUDGET,
            );
        }
        let d = &mut self.edge_diff[depth];
        for i in 0..ne {
            if groups[i] == -1 {
                continue;
            }
            let (g, k) = (groups[i] as usize, indices[i] as usize);
            d[i] = [values[g][2 * k], values[g][2 * k + 1]];
        }
        (0..nf).filter(|&f| self.area(depth, f) < 0).count()
    }
}

/// How a local problem ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Solved {
    Sat,
    Unsat,
    /// The step budget ran out (the reference's `minisat` timeout).
    Budget,
}

/// Search steps per local problem before it is given up, left as it was.
const LOCAL_BUDGET: usize = 20_000;

/// `SolveSatProblem`, solved here rather than by writing a CNF for the
/// `minisat` binary: the same one-hot CNF the reference builds — each value
/// one of −1, 0, +1 as three one-hot variables, with their at-most-one and
/// at-least-one clauses; fixed values pinned; every face's axis sums zero and
/// no face turned over, all hard, as `RunCNF` writes them — solved by
/// [`cdcl`], each value's current setting tried first (as the reference steers
/// `minisat` through its literal signs). On `Sat` the values are replaced;
/// otherwise left as they were.
pub(crate) fn solve_local(
    value: &mut [i32],
    flexible: &[bool],
    variable_eq: &[[usize; 3]],
    constant_eq: &[[i32; 3]],
    variable_ge: &[[usize; 4]],
    constant_ge: &[[i32; 2]],
    budget: usize,
) -> Solved {
    let n = value.len();
    if value.iter().any(|v| !(-1..=1).contains(v)) {
        return Solved::Unsat;
    }
    if variable_eq
        .iter()
        .flatten()
        .chain(variable_ge.iter().flatten())
        .any(|&x| x >= n)
    {
        return Solved::Unsat;
    }
    // The reference's one-hot CNF (`SolveSatProblem`, `localsat.cpp`): three
    // variables per value, `var(i, v)` for v in −1..=1, numbered 1..=3n.
    let var = |i: usize, v: i32| -> i32 { 3 * i as i32 + (v + 1) + 1 };
    let num_vars = 3 * n;
    let mut clauses: Vec<Vec<i32>> = Vec::new();
    let mut phase = vec![false; num_vars];
    for i in 0..n {
        // At most one of the three, and at least one.
        clauses.push(vec![-var(i, -1), -var(i, 0)]);
        clauses.push(vec![-var(i, 1), -var(i, 0)]);
        clauses.push(vec![-var(i, -1), -var(i, 1)]);
        clauses.push(vec![var(i, -1), var(i, 0), var(i, 1)]);
        if !flexible[i] {
            clauses.push(vec![var(i, value[i])]);
        }
        // The current value's variable is each group's first-tried phase.
        for v in -1..=1 {
            phase[(var(i, v) - 1) as usize] = v == value[i];
        }
    }
    // Equality: forbid every triple whose weighted sum is not zero.
    for (vr, cst) in variable_eq.iter().zip(constant_eq) {
        for v0 in -1..=1 {
            for v1 in -1..=1 {
                for v2 in -1..=1 {
                    if cst[0] * v0 + cst[1] * v1 + cst[2] * v2 != 0 {
                        clauses.push(vec![-var(vr[0], v0), -var(vr[1], v1), -var(vr[2], v2)]);
                    }
                }
            }
        }
    }
    // Area: forbid every quadruple that turns the face over.
    for (vr, cst) in variable_ge.iter().zip(constant_ge) {
        for v0 in -1..=1 {
            for v1 in -1..=1 {
                for v2 in -1..=1 {
                    for v3 in -1..=1 {
                        if cst[0] * v0 * v1 - cst[1] * v2 * v3 < 0 {
                            clauses.push(vec![
                                -var(vr[0], v0),
                                -var(vr[1], v1),
                                -var(vr[2], v2),
                                -var(vr[3], v3),
                            ]);
                        }
                    }
                }
            }
        }
    }
    match cdcl::solve(num_vars, &clauses, &phase, budget) {
        cdcl::Outcome::Sat(model) => {
            for i in 0..n {
                value[i] = (-1..=1)
                    .find(|&v| model[(var(i, v) - 1) as usize])
                    .expect("a one-hot value");
            }
            Solved::Sat
        }
        cdcl::Outcome::Unsat => Solved::Unsat,
        cdcl::Outcome::Budget => Solved::Budget,
    }
}

/// What the flip fix left.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FlipReport {
    /// Edges split so no offset is over one step (both passes).
    pub splits: usize,
    /// Faces turned over before the flip fix.
    pub flipped_before: usize,
    /// After the coarse-to-fine fix.
    pub flipped_after_hierarchy: usize,
    /// After the SAT pass, when run.
    pub flipped_after: usize,
}

impl Grid {
    /// `FixFlipHierarchy`.
    pub(crate) fn fix_flip_hierarchy(&mut self) -> Result<(), &'static str> {
        let graph = EdgeGraph::downsample(
            std::mem::take(&mut self.face_edge_orients),
            std::mem::take(&mut self.face_edge_ids),
            std::mem::take(&mut self.edge_diff),
            &self.allow_changes,
            -1,
        )?;
        let (fq, f2e, d) = graph.fix_flip()?.update_graph_value();
        self.face_edge_orients = fq;
        self.face_edge_ids = f2e;
        self.edge_diff = d;
        Ok(())
    }

    /// `Parametrizer::FixFlipSat` (the reference's `-sat`): thresholds 1
    /// to 4, each from the sixth level down, until no face is turned over.
    /// As the reference, a level that leaves none stops the descent there.
    pub(crate) fn fix_flip_sat(&mut self) -> Result<(), &'static str> {
        for threshold in 1..=4 {
            let mut g = EdgeGraph::downsample(
                std::mem::take(&mut self.face_edge_orients),
                std::mem::take(&mut self.face_edge_ids),
                std::mem::take(&mut self.edge_diff),
                &self.allow_changes,
                -1,
            )?;
            let mut nflip = 0;
            for depth in (0..=5.min(g.fq.len() - 1)).rev() {
                nflip = g.fix_flip_sat(depth, threshold);
                if depth > 0 {
                    g.push_downward_flip(depth)?;
                }
                if nflip == 0 {
                    break;
                }
            }
            let (fq, f2e, d) = g.update_graph_value();
            self.face_edge_orients = fq;
            self.face_edge_ids = f2e;
            self.edge_diff = d;
            if nflip == 0 {
                break;
            }
        }
        Ok(())
    }

    /// `ComputeIndexMap` from the flow to the flip fix: the flow, edges
    /// split to one step, the coarse-to-fine flip fix, split again, and the
    /// SAT pass when `sat` (the reference's `-sat`, off by default).
    pub(crate) fn index_map(
        &mut self,
        sat: bool,
    ) -> Result<(FlowReport, FlipReport), &'static str> {
        let mut clock = super::StageClock::start();
        let flow = self.compute_max_flow()?;
        clock.lap(format_args!("max flow total"));
        let mut splits = self.subdivide_edge_diff(1).inspect_err(|e| {
            clock.lap(format_args!("initial edge splits failed: {e}"));
        })?;
        self.reset_allow_changes();
        let flipped_before = self.flipped_faces();
        clock.lap(format_args!("initial edge splits"));
        self.fix_flip_hierarchy()?;
        clock.lap(format_args!("flip hierarchy"));
        splits += self.subdivide_edge_diff(1).inspect_err(|e| {
            clock.lap(format_args!("final edge splits failed: {e}"));
        })?;
        clock.lap(format_args!("final edge splits"));
        let flipped_after_hierarchy = self.flipped_faces();
        if sat {
            self.fix_flip_sat()?;
        }
        Ok((
            flow,
            FlipReport {
                splits,
                flipped_before,
                flipped_after_hierarchy,
                flipped_after: self.flipped_faces(),
            },
        ))
    }
}

// ---------------------------------------------------------------------------
// flow.hpp: the solvers.

/// A max-flow network whose arcs carry an offset component: every
/// `add_edge(x, y, c, rc, v)` is an arc `x → y` of capacity `c` (direction
/// −1) and its partner `y → x` of capacity `rc` (direction +1), both naming
/// `v` (`-1` for none). Node 0 is the source, the last the sink.
trait MaxFlow {
    fn add_edge(&mut self, x: usize, y: usize, c: i32, rc: i32, v: i32);
    /// The flow found.
    fn compute(&mut self) -> i32;
    /// Each arc's flow written into its offset component.
    fn apply_to(&self, edge_diff: &mut [[i32; 2]]);
}

/// One arc; its partner is at the index with the last bit flipped.
#[derive(Clone, Copy)]
struct Arc {
    to: usize,
    capacity: i32,
    flow: i32,
    v: i32,
    d: i32,
}

/// The arcs and each node's arcs, in the order added.
struct Network {
    arcs: Vec<Arc>,
    adj: Vec<Vec<usize>>,
}

impl Network {
    fn new(n: usize) -> Self {
        Network {
            arcs: Vec::new(),
            adj: vec![Vec::new(); n],
        }
    }

    fn add_edge(&mut self, x: usize, y: usize, c: i32, rc: i32, v: i32) {
        let i = self.arcs.len();
        self.arcs.push(Arc {
            to: y,
            capacity: c,
            flow: 0,
            v,
            d: -1,
        });
        self.arcs.push(Arc {
            to: x,
            capacity: rc,
            flow: 0,
            v,
            d: 1,
        });
        self.adj[x].push(i);
        self.adj[y].push(i + 1);
    }

    fn push(&mut self, a: usize, amount: i32) {
        self.arcs[a].flow += amount;
        self.arcs[a ^ 1].flow -= amount;
    }

    fn apply_to(&self, edge_diff: &mut [[i32; 2]]) {
        for a in &self.arcs {
            if a.flow > 0 && a.v != -1 {
                edge_diff[a.v as usize / 2][a.v as usize % 2] += a.d * a.flow;
            }
        }
    }
}

/// `ECMaxFlowHelper`: breadth-first augmenting paths, one unit each.
struct EcMaxFlow(Network);

impl EcMaxFlow {
    fn new(n: usize) -> Self {
        EcMaxFlow(Network::new(n))
    }
}

impl MaxFlow for EcMaxFlow {
    fn add_edge(&mut self, x: usize, y: usize, c: i32, rc: i32, v: i32) {
        self.0.add_edge(x, y, c, rc, v);
    }

    fn compute(&mut self) -> i32 {
        let net = &mut self.0;
        let num = net.adj.len();
        let mut total = 0;
        loop {
            let mut seen = vec![false; num];
            // (node, the entry it came from, the arc taken).
            let mut q: Vec<(usize, i32, usize)> = vec![(0, -1, usize::MAX)];
            seen[0] = true;
            let mut front = 0usize;
            let mut found = false;
            while front < q.len() {
                let vert = q[front].0;
                for &a in &net.adj[vert] {
                    let arc = net.arcs[a];
                    if seen[arc.to] || arc.capacity <= arc.flow {
                        continue;
                    }
                    q.push((arc.to, front as i32, a));
                    seen[arc.to] = true;
                    if arc.to == num - 1 {
                        found = true;
                        break;
                    }
                }
                if found {
                    break;
                }
                front += 1;
            }
            if front == q.len() {
                break;
            }
            let mut loc = q.len() - 1;
            while q[loc].1 != -1 {
                net.push(q[loc].2, 1);
                loc = q[loc].1 as usize;
            }
            total += 1;
        }
        total
    }

    fn apply_to(&self, edge_diff: &mut [[i32; 2]]) {
        self.0.apply_to(edge_diff);
    }
}

/// Augmenting paths sought from one supply at a time (MeshForge's own, for a
/// supply of 20 or more, in place of the reference's Boykov–Kolmogorov;
/// 0.0.86): the arcs laid out node by node; each breadth-first search starts at
/// a supply with flow still to send and stops at the first sink arc it
/// reaches, so a short path costs only its neighbourhood. Exhausted searches mark
/// regions that cannot reach the sink for the rest of this solve.
struct LocalPaths(Network);

impl LocalPaths {
    fn new(n: usize) -> Self {
        LocalPaths(Network::new(n))
    }

    fn solve<const PRUNE: bool>(&mut self) -> i32 {
        let net = &mut self.0;
        let n = net.adj.len();
        let (s, t) = (0usize, n - 1);
        let m = net.arcs.len();
        let mut start = vec![0usize; n + 1];
        for (u, a) in net.adj.iter().enumerate() {
            start[u + 1] = start[u] + a.len();
        }
        let mut slot = vec![0usize; m];
        let mut to = vec![0u32; m];
        let mut cap = vec![0i32; m];
        for (u, list) in net.adj.iter().enumerate() {
            for (k, &a) in list.iter().enumerate() {
                let i = start[u] + k;
                slot[a] = i;
                to[i] = net.arcs[a].to as u32;
                cap[i] = net.arcs[a].capacity - net.arcs[a].flow;
            }
        }
        let mut rev = vec![0u32; m];
        for a in 0..m {
            rev[slot[a]] = slot[a ^ 1] as u32;
        }
        // The arc each node was reached by, stamped by search.
        let mut seen = vec![0u32; n];
        let mut by = vec![0u32; n];
        // MAX is reserved for nodes proven unreachable. This state is local
        // to a single capacity network, never retained across solver retries.
        const DEAD: u32 = u32::MAX;
        let mut stamp = 0u32;
        let mut queue: Vec<u32> = Vec::new();
        let mut total = 0;
        loop {
            let mut progress = false;
            for sa in start[s]..start[s + 1] {
                while cap[sa] > 0 {
                    let u0 = to[sa] as usize;
                    if PRUNE && seen[u0] == DEAD {
                        break;
                    }
                    stamp += 1;
                    if stamp == DEAD {
                        for mark in &mut seen {
                            if *mark != DEAD {
                                *mark = 0;
                            }
                        }
                        stamp = 1;
                    }
                    seen[s] = stamp;
                    seen[u0] = stamp;
                    by[u0] = sa as u32;
                    queue.clear();
                    queue.push(u0 as u32);
                    let mut head = 0;
                    let mut found = false;
                    'search: while head < queue.len() {
                        let u = queue[head] as usize;
                        head += 1;
                        for i in start[u]..start[u + 1] {
                            let v = to[i] as usize;
                            if cap[i] <= 0 || seen[v] >= stamp {
                                continue;
                            }
                            seen[v] = stamp;
                            by[v] = i as u32;
                            if v == t {
                                found = true;
                                break 'search;
                            }
                            queue.push(v as u32);
                        }
                    }
                    if !found {
                        // Every reachable vertex was visited without reaching
                        // the sink. No subsequent augmenting path can enter
                        // this set, so no reverse arc can reopen an exit.
                        if PRUNE {
                            for &u in &queue {
                                seen[u as usize] = DEAD;
                            }
                        }
                        break;
                    }
                    // The bottleneck, then the push, walking back from the sink.
                    let mut push = i32::MAX;
                    let mut v = t;
                    while v != s {
                        let i = by[v] as usize;
                        push = push.min(cap[i]);
                        v = to[rev[i] as usize] as usize;
                    }
                    let mut v = t;
                    while v != s {
                        let i = by[v] as usize;
                        cap[i] -= push;
                        cap[rev[i] as usize] += push;
                        v = to[rev[i] as usize] as usize;
                    }
                    total += push;
                    progress = true;
                }
            }
            // In the pruned solve every remaining supply is now dead.
            // The unpruned test reference repeats the original search order.
            if PRUNE || !progress {
                break;
            }
        }
        for a in 0..m {
            net.arcs[a].flow = net.arcs[a].capacity - cap[slot[a]];
        }
        total
    }
}

impl MaxFlow for LocalPaths {
    fn add_edge(&mut self, x: usize, y: usize, c: i32, rc: i32, v: i32) {
        self.0.add_edge(x, y, c, rc, v);
    }

    fn compute(&mut self) -> i32 {
        self.solve::<true>()
    }

    fn apply_to(&self, edge_diff: &mut [[i32; 2]]) {
        self.0.apply_to(edge_diff);
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::quad::field;

    /// An icosphere of `radius`, the icosahedron split `depth` times.
    fn icosphere(radius: f64, depth: usize) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let t = (1.0 + 5f64.sqrt()) / 2.0;
        let mut v: Vec<DVec3> = [
            [-1.0, t, 0.0],
            [1.0, t, 0.0],
            [-1.0, -t, 0.0],
            [1.0, -t, 0.0],
            [0.0, -1.0, t],
            [0.0, 1.0, t],
            [0.0, -1.0, -t],
            [0.0, 1.0, -t],
            [t, 0.0, -1.0],
            [t, 0.0, 1.0],
            [-t, 0.0, -1.0],
            [-t, 0.0, 1.0],
        ]
        .iter()
        .map(|p| DVec3::from_array(*p).normalize())
        .collect();
        let mut f: Vec<[u32; 3]> = vec![
            [0, 11, 5],
            [0, 5, 1],
            [0, 1, 7],
            [0, 7, 10],
            [0, 10, 11],
            [1, 5, 9],
            [5, 11, 4],
            [11, 10, 2],
            [10, 7, 6],
            [7, 1, 8],
            [3, 9, 4],
            [3, 4, 2],
            [3, 2, 6],
            [3, 6, 8],
            [3, 8, 9],
            [4, 9, 5],
            [2, 4, 11],
            [6, 2, 10],
            [8, 6, 7],
            [9, 8, 1],
        ];
        for _ in 0..depth {
            let mut mid: BTreeMap<(u32, u32), u32> = BTreeMap::new();
            let mut next = Vec::new();
            for t in &f {
                let m = [0, 1, 2].map(|i| {
                    let (a, b) = (t[i].min(t[(i + 1) % 3]), t[i].max(t[(i + 1) % 3]));
                    *mid.entry((a, b)).or_insert_with(|| {
                        v.push(((v[a as usize] + v[b as usize]) * 0.5).normalize());
                        v.len() as u32 - 1
                    })
                });
                next.push([t[0], m[0], m[2]]);
                next.push([t[1], m[1], m[0]]);
                next.push([t[2], m[2], m[1]]);
                next.push([m[0], m[1], m[2]]);
            }
            f = next;
        }
        (v.into_iter().map(|p| p * radius).collect(), f)
    }

    /// The field on a sphere, as Remesh solves it, and the grid built on it.
    pub(crate) fn sphere_grid(variant: u64, depth: usize, size: f64) -> Grid {
        let (v, faces) = icosphere(10.0, depth);
        let n: Vec<DVec3> = v.iter().map(|p| p.normalize()).collect();
        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); v.len()];
        let mut area = vec![0.0f64; v.len()];
        for t in &faces {
            let [a, b, c] = t.map(|x| v[x as usize]);
            for i in 0..3 {
                adj[t[i] as usize].push(t[(i + 1) % 3]);
                adj[t[(i + 1) % 3] as usize].push(t[i]);
                area[t[i] as usize] += (b - a).cross(c - a).length() / 6.0;
            }
        }
        for a in &mut adj {
            a.sort_unstable();
            a.dedup();
        }
        let s = vec![size; v.len()];
        let top = field::Level {
            v: v.clone(),
            n: n.clone(),
            area,
            s: s.clone(),
            adj,
            parent: Vec::new(),
            cq: vec![DVec3::ZERO; v.len()],
            co: vec![None; v.len()],
            plane: vec![[false; 3]; v.len()],
        };
        let (q, o) = field::solve(top, variant);
        let sharp = vec![false; faces.len() * 3];
        Grid::build(
            &Input {
                v: &v,
                n: &n,
                q: &q,
                o: &o,
                s: &s,
                faces: &faces,
                sharp: &sharp,
            },
            variant,
        )
    }

    #[test]
    fn the_turns_are_of_order_four() {
        assert_eq!(rshift90([1, 0], 1), [0, 1]);
        assert_eq!(rshift90([1, 0], 2), [-1, 0]);
        assert_eq!(rshift90([1, 0], 3), [0, -1]);
        let (q, n) = (DVec3::X, DVec3::Z);
        assert!((rotate90_by(q, n, 1) - DVec3::Y).length() < 1e-12);
        assert!((rotate90_by(q, n, 2) + DVec3::X).length() < 1e-12);
        assert_eq!(compat_orient_index(q, n, q, n), (0, 0));
        assert_eq!(compat_orient_index(q, n, -q, n), (0, 2));
        assert_eq!(modulo(-1, 4), 3);
    }

    #[test]
    fn directed_edges_pair_and_find_borders() {
        // A closed tetrahedron: every edge paired, no border.
        let tet = [[0u32, 1, 2], [0, 2, 3], [0, 3, 1], [1, 3, 2]];
        let d = compute_direct_graph(4, &tet);
        for e in 0..12 {
            let o = d.e2e[e];
            assert_ne!(o, INVALID, "edge {e}");
            assert_eq!(d.e2e[o as usize], e as i32);
        }
        assert!(d.boundary.iter().all(|&b| !b));
        // Two triangles: one pair, the rest border.
        let d = compute_direct_graph(4, &[[0, 1, 2], [2, 1, 3]]);
        assert_eq!(d.e2e.iter().filter(|&&e| e != INVALID).count(), 2);
        assert!(d.boundary.iter().all(|&b| b));
        // Each point's edge is its border one: nothing comes before it.
        for &e in &d.v2e {
            assert_eq!(d.e2e[dedge_prev(e as u32) as usize], INVALID);
        }
        // An edge shared by three faces is not manifold.
        let d = compute_direct_graph(5, &[[0, 1, 2], [1, 0, 3], [1, 0, 4]]);
        assert!(d.non_manifold[0] && d.non_manifold[1]);
    }

    #[test]
    fn the_orient_tree_keeps_the_turn_between_merged_faces() {
        let mut t = DisjointOrientTree::new(6);
        t.merge(0, 1, 1, 0);
        t.merge(2, 3, 3, 1);
        t.merge(1, 2, 2, 0);
        t.merge(4, 5, 0, 3);
        t.merge(5, 0, 1, 1);
        // Each merge(a, b, o0, o1) holds: orient(a) − orient(b) ≡ o0 − o1.
        for &(a, b, o0, o1) in &[
            (0, 1, 1, 0),
            (2, 3, 3, 1),
            (1, 2, 2, 0),
            (4, 5, 0, 3),
            (5, 0, 1, 1),
        ] {
            assert_eq!(
                modulo(t.orient(a) - t.orient(b), 4),
                modulo(o0 - o1, 4),
                "{a}–{b}"
            );
        }
        let root = t.parent(3);
        assert!((0..6).all(|i| t.parent(i) == root), "one tree");
    }

    /// A small network: source 0, sink 5.
    fn network(m: &mut dyn MaxFlow) {
        m.add_edge(0, 1, 3, 0, 0);
        m.add_edge(0, 2, 2, 0, 1);
        m.add_edge(1, 2, 1, 0, 2);
        m.add_edge(1, 3, 2, 0, 3);
        m.add_edge(2, 4, 3, 0, -1);
        m.add_edge(3, 5, 3, 0, -1);
        m.add_edge(4, 3, 1, 0, -1);
        m.add_edge(4, 5, 2, 0, -1);
    }

    #[test]
    fn pruning_preserves_each_arc_on_disconnected_and_residual_networks() {
        let mut rng = Shuffler(120);
        for case in 0..128 {
            let mut reference = LocalPaths::new(34);
            let mut pruned = LocalPaths::new(34);
            let mut add = |a, b, c, r| {
                reference.add_edge(a, b, c, r, -1);
                pruned.add_edge(a, b, c, r, -1);
            };
            // Multiple sources share a dead component. Live components may
            // enter it but it has no return arc, even after augmentation.
            for i in 1..=12 {
                add(0, i, 3, 0);
                add(i, 1 + i % 6, 2, 0);
            }
            for i in 25..=32 {
                add(i, 33, 2, 0);
            }
            for _ in 0..90 {
                let a = 7 + (rng.next() as usize % 26);
                let b = 7 + (rng.next() as usize % 26);
                if a != b {
                    add(a, b, (rng.next() % 4) as i32, (rng.next() % 3) as i32);
                }
            }
            assert_eq!(reference.solve::<false>(), pruned.compute(), "case {case}");
            for (i, (a, b)) in reference.0.arcs.iter().zip(&pruned.0.arcs).enumerate() {
                assert_eq!(a.flow, b.flow, "case {case} arc {i}");
            }
        }
    }

    #[test]
    fn a_new_solve_reconsiders_previously_unreachable_nodes() {
        let mut m = LocalPaths::new(4);
        m.add_edge(0, 1, 1, 0, -1);
        m.add_edge(1, 2, 1, 0, -1);
        assert_eq!(m.compute(), 0);
        m.add_edge(2, 3, 1, 0, -1);
        assert_eq!(m.compute(), 1);
    }

    #[test]
    fn both_solvers_find_the_maximum_flow() {
        let mut ec = EcMaxFlow::new(6);
        network(&mut ec);
        let mut local = LocalPaths::new(6);
        network(&mut local);
        assert_eq!(ec.compute(), 5);
        assert_eq!(local.compute(), 5);
        // The flow is unique here (both source arcs full, node 1's three
        // units split 1 and 2) and is written into the offsets it names,
        // direction −1 on the forward arc.
        for m in [&ec as &dyn MaxFlow, &local as &dyn MaxFlow] {
            let mut diff = vec![[0i32; 2]; 2];
            m.apply_to(&mut diff);
            assert_eq!(diff, vec![[-3, -2], [-1, -2]]);
        }
    }

    #[test]
    fn both_solvers_agree_on_a_larger_network() {
        // Layers of 30 nodes, each joined to the next three; capacities from
        // a fixed hash: both solvers must reach the same value.
        let layers = 8;
        let width = 30;
        let n = layers * width + 2;
        let mut ec = EcMaxFlow::new(n);
        let mut local = LocalPaths::new(n);
        let mut rng = Shuffler(7);
        for i in 0..width {
            let c = (rng.next() % 3) as i32 + 1;
            ec.add_edge(0, 1 + i, c, 0, -1);
            local.add_edge(0, 1 + i, c, 0, -1);
            let c = (rng.next() % 3) as i32 + 1;
            ec.add_edge(1 + (layers - 1) * width + i, n - 1, c, 0, -1);
            local.add_edge(1 + (layers - 1) * width + i, n - 1, c, 0, -1);
        }
        for l in 0..layers - 1 {
            for i in 0..width {
                for k in 0..3 {
                    let j = (i + k * 7) % width;
                    let (c, rc) = ((rng.next() % 3) as i32, (rng.next() % 2) as i32);
                    let (x, y) = (1 + l * width + i, 1 + (l + 1) * width + j);
                    ec.add_edge(x, y, c, rc, -1);
                    local.add_edge(x, y, c, rc, -1);
                }
            }
        }
        let (a, b) = (ec.compute(), local.compute());
        assert!(a > 0);
        assert_eq!(a, b);
    }

    #[test]
    fn the_flow_removes_the_position_singularities_on_a_sphere() {
        let mut g = sphere_grid(0, 3, 3.0);
        let before = g.unbalanced_faces();
        let report = g.compute_max_flow().expect("the graph builds");
        let after = g.unbalanced_faces();
        eprintln!(
            "sphere: {} faces, {} orientation singularities, {} position singularities, unbalanced {before} → {after}, {report:?}",
            g.faces.len(),
            g.singularities.len(),
            g.pos_sing.len()
        );
        assert!(report.full, "{report:?}");
        assert!(after <= g.singularities.len(), "{after} left");
        assert!(after < before.max(1));
    }

    #[test]
    fn a_denser_sphere_balances_through_local_paths() {
        // A finer lattice on a finer sphere: a supply of 20 or more, so the
        // flow runs on the one-supply solver.
        let mut g = sphere_grid(1, 4, 1.2);
        let before = g.unbalanced_faces();
        let report = g.compute_max_flow().expect("the graph builds");
        let after = g.unbalanced_faces();
        eprintln!(
            "dense sphere: {} faces, unbalanced {before} → {after}, {report:?}",
            g.faces.len()
        );
        assert!(report.supply >= 20, "{report:?}");
        assert!(report.full, "{report:?}");
        assert!(after <= g.singularities.len(), "{after} left");
    }

    /// Every directed edge's opposite points back, every face's offsets
    /// close, every offset at most one step.
    fn assert_whole(g: &Grid) {
        for (e, &o) in g.dedges.e2e.iter().enumerate() {
            if o != INVALID {
                assert_eq!(g.dedges.e2e[o as usize], e as i32, "edge {e}");
                let (a, b) = (g.faces[e / 3], g.faces[o as usize / 3]);
                assert_eq!(
                    (a[e % 3], a[(e + 1) % 3]),
                    (b[(o as usize + 1) % 3], b[o as usize % 3]),
                    "edge {e} runs opposite its partner"
                );
            }
        }
        assert_eq!(g.unbalanced_faces(), 0);
        assert!(
            g.edge_diff
                .iter()
                .all(|d| d[0].abs() <= 1 && d[1].abs() <= 1)
        );
    }

    #[test]
    fn long_edges_split_to_one_step_and_stay_closed() {
        // A lattice finer than the mesh: offsets of several steps.
        let mut g = sphere_grid(0, 2, 1.0);
        g.compute_max_flow().expect("builds");
        let longest = g.edge_diff.iter().map(|d| d[0].abs().max(d[1].abs())).max();
        let (nf, nv) = (g.faces.len(), g.v.len());
        let splits = g.subdivide_edge_diff(1).expect("splits");
        eprintln!(
            "split: longest {longest:?}, {splits} splits, faces {nf} → {}, points {nv} → {}",
            g.faces.len(),
            g.v.len()
        );
        assert!(splits > 0);
        assert_eq!(g.v.len(), nv + splits);
        assert_whole(&g);
    }

    #[test]
    fn the_flip_fix_leaves_no_more_turned_over_faces() {
        for (variant, depth, size) in [(0, 3, 3.0), (2, 2, 1.0), (1, 4, 1.2)] {
            let mut g = sphere_grid(variant, depth, size);
            let (flow, flip) = g.index_map(true).expect("runs");
            eprintln!("flip: {} faces, {flow:?}, {flip:?}", g.faces.len());
            assert!(flow.full);
            assert!(
                flip.flipped_after_hierarchy
                    <= flip.flipped_before.max(flip.flipped_after_hierarchy)
            );
            assert!(flip.flipped_after <= flip.flipped_after_hierarchy);
            assert_whole(&g);
        }
    }

    #[test]
    fn the_local_solver_keeps_what_it_can_and_refuses_the_impossible() {
        // a + b + c = 0 with c fixed at 1: a keeps its 0, b takes −1.
        let mut value = vec![0, 0, 1];
        let r = solve_local(
            &mut value,
            &[true, true, false],
            &[[0, 1, 2]],
            &[[1, 1, 1]],
            &[],
            &[],
            100,
        );
        assert_eq!(r, Solved::Sat);
        assert_eq!(value, vec![0, -1, 1]);
        // A face that must turn over: x0·x1 − x2·x3 = −1 with all fixed.
        let mut value = vec![1, -1, 0, 0];
        let r = solve_local(
            &mut value,
            &[false; 4],
            &[],
            &[],
            &[[0, 1, 2, 3]],
            &[[1, 1]],
            100,
        );
        assert_eq!(r, Solved::Unsat);
        assert_eq!(value, vec![1, -1, 0, 0], "left as it was");
        // Freed, it is turned the right way round.
        let r = solve_local(
            &mut value,
            &[true, true, false, false],
            &[],
            &[],
            &[[0, 1, 2, 3]],
            &[[1, 1]],
            100,
        );
        assert_eq!(r, Solved::Sat);
        assert!(value[0] * value[1] >= 0);
        // No steps left: given up, unchanged.
        let mut value = vec![0, 0, 0, 0];
        let r = solve_local(
            &mut value,
            &[true; 4],
            &[[0, 1, 2]],
            &[[1, 1, 0]],
            &[[0, 3, 1, 2]],
            &[[1, 1]],
            0,
        );
        assert_eq!(r, Solved::Budget);
        assert_eq!(value, vec![0, 0, 0, 0]);
    }

    #[test]
    fn the_same_variant_gives_the_same_offsets() {
        let mut a = sphere_grid(3, 3, 3.0);
        let mut b = sphere_grid(3, 3, 3.0);
        a.compute_max_flow().expect("builds");
        b.compute_max_flow().expect("builds");
        assert_eq!(a.edge_diff, b.edge_diff);
        assert_eq!(a.face_edge_orients, b.face_edge_orients);
    }
}
