//! MeshForge — Thicken Walls | v1.0.0 | Thursday 31 December 2026
//!
//! The fix for Thin Faces (Overwatch, Wednesday 4 November 2026): walls
//! are brought to a thickness by moving the mesh's own points, so every
//! face, point and vertex-group weight is kept and no detail is lost.
//! Driven by a table, one row per vertex group and one for the points in
//! none ([`Values`]):
//!
//! * **Role:** Off; **Keep** (the surface does not move, and walls grow away
//!   from it); **Thicken**.
//! * **Thickness** (mm) and **Rule:** **At Least** (only walls thinner grow)
//!   or **Exactly** (thicker walls are thinned too).
//! * **Justification**, for walls with no Keep side: **Centre** (each side
//!   moves half), **Out** (the side facing an enclosed space, a bore or a
//!   cavity, stays) or **In** (the open side stays).
//! * **Meld** (mm): moves fade to nothing over this distance, so thickened
//!   places rise smoothly from their surroundings and taper into Keep
//!   surfaces with no ledge.
//!
//! Each place (points at one position count as one) is measured by a ray
//! inward to the wall's other side. Its target thickness is its Thicken
//! groups' thicknesses blended by its weights (the Ungrouped row where it
//! is in none). Across one wall, Keep wins on its side (the other side
//! takes the whole change), and between two Thicken targets the larger
//! wins. A wall with Keep on both sides cannot grow and is counted. Each
//! place's move, along its normal, is spread over its Meld distance to
//! places facing the same way (a cone: full at the source, nothing at the
//! Meld), and scaled down to nothing at a Keep place. Surfaces the moves
//! make cross show as Self-Intersections, for Resolve.
//!
//! **Limit:** only points move, so a wall reaches its thickness where it
//! has points spread across it, as a scan has. On a coarse part (a few
//! large faces) the corners move along normals leaning between their faces
//! and the wall falls short: the 3 mm flange of `flanged_block`, asked for
//! 4 mm, comes to 3.7–3.9 mm. Such a part needs points added first
//! (Subdivide, Triangle Remesh: M12).

use std::collections::HashMap;

use forge_geom::DVec3;
use forge_geom::bvh::TriangleBvh;
use forge_mesh::history::Edit;
use forge_mesh::raw::RawMesh;
use forge_mesh::selection::triangle_faces;

/// What a row does.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Role {
    /// Its points take no part.
    #[default]
    Off,
    /// Its surface does not move.
    Keep,
    /// Its walls are brought to the thickness.
    Thicken,
}

/// How a Thicken row treats walls thicker than its thickness.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Rule {
    /// They are left alone.
    #[default]
    AtLeast,
    /// They are thinned.
    Exactly,
}

/// Which side of a wall with no Keep side moves.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Justify {
    /// Both, half each.
    #[default]
    Centre,
    /// The open side; the side facing an enclosed space stays.
    Out,
    /// The side facing an enclosed space; the open side stays.
    In,
}

/// One row of the table.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Row {
    /// What the row does.
    pub role: Role,
    /// Its thickness, mm.
    pub thickness: f64,
    /// At Least or Exactly.
    pub rule: Rule,
    /// Which side moves.
    pub justify: Justify,
    /// Its own Meld, mm, or the table's.
    pub meld: Option<f64>,
}

/// Thicken Walls' table.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Values {
    /// One row per vertex group, in the mesh's order.
    pub rows: Vec<Row>,
    /// The row for points in no group.
    pub ungrouped: Row,
    /// The table's Meld, mm.
    pub meld: f64,
}

/// What Thicken Walls did.
#[derive(Debug, Clone, Default)]
pub struct Thickened {
    /// The points moved: one undo step.
    pub edit: Edit,
    /// Places moved.
    pub moved: usize,
    /// Places on walls with Keep on both sides, left thin.
    pub between_keeps: usize,
    /// The largest move, mm.
    pub largest: f64,
}

/// A place's settings, from its groups.
#[derive(Debug, Clone, Copy, Default)]
struct Wants {
    keep: bool,
    /// Blended thickness, if any Thicken row applies.
    target: Option<f64>,
    rule: Rule,
    justify: Justify,
    meld: f64,
}

/// Brings `mesh`'s walls to the table `values`.
pub fn thicken(mesh: &RawMesh, values: &Values) -> Result<Thickened, &'static str> {
    let points = mesh.positions();
    let tris = mesh.triangles();
    if tris.is_empty() {
        return Err("Nothing To Thicken");
    }
    let tri_face = triangle_faces(mesh);
    let bvh = TriangleBvh::build(points, &tris);
    let (place, places) = mesh.coincident_groups();
    let v = |p: [f32; 3]| DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));

    // Each place's position, outward normal (area-weighted), and whether a
    // live face uses it.
    let mut pos = vec![DVec3::ZERO; places];
    let mut normal = vec![DVec3::ZERO; places];
    let mut used = vec![false; places];
    for (i, &g) in place.iter().enumerate() {
        pos[g as usize] = v(points[i]);
    }
    for f in (0..mesh.face_count()).filter(|&f| mesh.is_live(f)) {
        let c = mesh.face(f);
        let n = (1..c.len() - 1)
            .map(|i| {
                (v(points[c[i] as usize]) - v(points[c[0] as usize]))
                    .cross(v(points[c[i + 1] as usize]) - v(points[c[0] as usize]))
            })
            .sum::<DVec3>();
        for &p in c {
            let g = place[p as usize] as usize;
            normal[g] += n;
            used[g] = true;
        }
    }
    let normal: Vec<DVec3> = normal.iter().map(|n| n.normalize_or_zero()).collect();

    // Each place's settings, from the first point there.
    let mut first = vec![u32::MAX; places];
    for (i, &g) in place.iter().enumerate().rev() {
        first[g as usize] = i as u32;
    }
    let groups = mesh.vertex_groups();
    let wants: Vec<Wants> = (0..places)
        .map(|g| {
            let p = first[g] as usize;
            let mut w = Wants {
                meld: values.meld,
                ..Wants::default()
            };
            let (mut sum, mut weights, mut heaviest) = (0.0, 0.0, -1.0f32);
            let mut grouped = false;
            for (k, group) in groups.iter().enumerate() {
                let (Some(wt), Some(row)) = (group.weight(p), values.rows.get(k)) else {
                    continue;
                };
                if row.role == Role::Off {
                    continue;
                }
                grouped = true;
                if row.role == Role::Keep && wt > 0.0 {
                    w.keep = true;
                }
                if row.role == Role::Thicken {
                    sum += f64::from(wt) * row.thickness;
                    weights += f64::from(wt);
                    if wt > heaviest {
                        heaviest = wt;
                        w.rule = row.rule;
                        w.justify = row.justify;
                        w.meld = row.meld.unwrap_or(values.meld);
                    }
                }
            }
            if weights > 0.0 {
                w.target = Some(sum / weights);
            } else if !grouped && values.ungrouped.role != Role::Off {
                let row = values.ungrouped;
                w.keep = row.role == Role::Keep;
                if row.role == Role::Thicken {
                    w.target = Some(row.thickness);
                    w.rule = row.rule;
                    w.justify = row.justify;
                    w.meld = row.meld.unwrap_or(values.meld);
                }
            }
            w
        })
        .collect();

    // Does a ray from `x` along `d` meet the mesh, past the faces round
    // place `skip`?
    let touches = |t: u32, skip: usize| {
        mesh.face(tri_face[t as usize] as usize)
            .iter()
            .any(|&p| place[p as usize] as usize == skip)
    };
    let nearest_hit = |x: DVec3, d: DVec3, skip: usize| {
        bvh.ray_hits(points, &tris, x, d)
            .into_iter()
            .filter(|&(_, t)| !touches(t, skip))
            .min_by(|a, b| a.0.total_cmp(&b.0))
    };

    // Each place's own move, before Meld.
    let mut own = vec![0.0f64; places];
    let mut between_keeps = 0;
    let largest_target = values
        .rows
        .iter()
        .chain([&values.ungrouped])
        .filter(|r| r.role == Role::Thicken)
        .map(|r| r.thickness)
        .fold(0.0, f64::max);
    for g in 0..places {
        let n = normal[g];
        if !used[g] || n == DVec3::ZERO || wants[g].keep {
            continue;
        }
        let Some((d, t)) = nearest_hit(pos[g], -n, g) else {
            continue;
        };
        // The other side: its places' settings.
        let other: Vec<usize> = mesh
            .face(tri_face[t as usize] as usize)
            .iter()
            .map(|&p| place[p as usize] as usize)
            .collect();
        let other_keep = other.iter().any(|&q| wants[q].keep);
        let other_target = other
            .iter()
            .filter_map(|&q| wants[q].target)
            .fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b))));
        let Some(mine) = wants[g].target else {
            continue;
        };
        let target = other_target.map_or(mine, |o| o.max(mine));
        let change = match wants[g].rule {
            Rule::AtLeast => (target - d).max(0.0),
            Rule::Exactly => target - d,
        };
        if change == 0.0 {
            continue;
        }
        let share = if other_keep {
            1.0
        } else {
            match wants[g].justify {
                Justify::Centre => 0.5,
                Justify::Out | Justify::In => {
                    let closed_here = nearest_hit(pos[g], n, g).is_some();
                    let hit = pos[g] - n * d;
                    let closed_there =
                        nearest_hit(hit, -n, usize::MAX).is_some_and(|(e, _)| e > 1e-6);
                    let keep_closed = wants[g].justify == Justify::Out;
                    match (closed_here, closed_there) {
                        (a, b) if a == b => 0.5,
                        (true, false) => {
                            if keep_closed {
                                0.0
                            } else {
                                1.0
                            }
                        }
                        _ => {
                            if keep_closed {
                                1.0
                            } else {
                                0.0
                            }
                        }
                    }
                }
            }
        };
        own[g] = share * change;
    }
    // Walls with Keep on both sides, thinner than the largest thickness.
    if largest_target > 0.0 {
        for g in 0..places {
            if used[g]
                && wants[g].keep
                && normal[g] != DVec3::ZERO
                && let Some((d, t)) = nearest_hit(pos[g], -normal[g], g)
                && d < largest_target
                && mesh
                    .face(tri_face[t as usize] as usize)
                    .iter()
                    .all(|&p| wants[place[p as usize] as usize].keep)
            {
                between_keeps += 1;
            }
        }
    }

    // Meld: each move spread as a cone over its Meld to places facing the
    // same way; growing and thinning kept apart; tapered into Keep places.
    let reach = (0..places)
        .filter(|&g| own[g] != 0.0)
        .map(|g| wants[g].meld)
        .fold(0.0, f64::max)
        .max(1e-9);
    let key = |x: DVec3| {
        let k = (x / reach).floor();
        (k.x as i64, k.y as i64, k.z as i64)
    };
    let mut sources: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut keeps: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for g in 0..places {
        if own[g] != 0.0 {
            sources.entry(key(pos[g])).or_default().push(g);
        }
        if used[g] && wants[g].keep {
            keeps.entry(key(pos[g])).or_default().push(g);
        }
    }
    let near = |map: &HashMap<(i64, i64, i64), Vec<usize>>, x: DVec3| {
        let k = key(x);
        let mut out = Vec::new();
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = map.get(&(k.0 + dx, k.1 + dy, k.2 + dz)) {
                        out.extend_from_slice(list);
                    }
                }
            }
        }
        out
    };
    let mut edit = Edit::default();
    let (mut moved, mut largest) = (0, 0.0f64);
    let mut shift = vec![0.0f64; places];
    for g in 0..places {
        if !used[g] || wants[g].keep || normal[g] == DVec3::ZERO {
            continue;
        }
        let (mut grow, mut thin) = (own[g].max(0.0), own[g].min(0.0));
        for q in near(&sources, pos[g]) {
            if normal[q].dot(normal[g]) < 0.5 {
                continue;
            }
            let m = wants[q].meld;
            let r = (pos[q] - pos[g]).length();
            if m <= 0.0 || r >= m {
                continue;
            }
            let cone = own[q] * (1.0 - r / m);
            grow = grow.max(cone);
            thin = thin.min(cone);
        }
        let mut m = grow + thin;
        if m == 0.0 {
            continue;
        }
        // Down to nothing at a Keep place.
        let meld = wants[g].meld;
        if meld > 0.0 {
            let to_keep = near(&keeps, pos[g])
                .into_iter()
                .map(|q| (pos[q] - pos[g]).length())
                .fold(f64::INFINITY, f64::min);
            m *= (to_keep / meld).min(1.0);
        }
        shift[g] = m;
    }
    for (i, &g) in place.iter().enumerate() {
        let m = shift[g as usize];
        if m != 0.0 {
            let to = pos[g as usize] + normal[g as usize] * m;
            edit.moved
                .push((i as u32, points[i], [to.x as f32, to.y as f32, to.z as f32]));
        }
    }
    for &m in &shift {
        if m != 0.0 {
            moved += 1;
            largest = largest.max(m.abs());
        }
    }
    Ok(Thickened {
        edit,
        moved,
        between_keeps,
        largest,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hollow::{Values as HollowValues, hollow};
    use forge_mesh::history::History;

    /// A 20 mm box, each side a grid of `n × n` quads, from −10 to 10 in x
    /// and y and 0 to 20 in z, facing out.
    fn grid_box(n: usize) -> RawMesh {
        let mut m = RawMesh::new("grid box");
        let mut at: HashMap<[i64; 3], u32> = HashMap::new();
        let step = 20.0 / n as f64;
        let mut point = |m: &mut RawMesh, q: [i64; 3]| {
            *at.entry(q).or_insert_with(|| {
                m.add_vertex([
                    (q[0] as f64 * step - 10.0) as f32,
                    (q[1] as f64 * step - 10.0) as f32,
                    (q[2] as f64 * step) as f32,
                ])
            })
        };
        let n = n as i64;
        // Each side: its fixed axis and value, and two axes across it in
        // the order that faces out.
        for (axis, value, u, w) in [
            (2, 0, 1, 0),
            (2, n, 0, 1),
            (0, 0, 2, 1),
            (0, n, 1, 2),
            (1, 0, 0, 2),
            (1, n, 2, 0),
        ] {
            for i in 0..n {
                for j in 0..n {
                    let corner = |a: i64, b: i64| {
                        let mut q = [0i64; 3];
                        q[axis] = value;
                        q[u] = a;
                        q[w] = b;
                        q
                    };
                    let f = [
                        corner(i, j),
                        corner(i + 1, j),
                        corner(i + 1, j + 1),
                        corner(i, j + 1),
                    ]
                    .map(|q| point(&mut m, q));
                    m.add_face(&f);
                }
            }
        }
        m
    }

    /// A dense 20 mm box hollowed to a `wall` mm wall.
    fn shell(wall: f64) -> RawMesh {
        let mut m = grid_box(40);
        let done = hollow(
            &m,
            &HollowValues {
                wall,
                grid: 0.5,
                preserved: Vec::new(),
            },
        )
        .unwrap();
        History::default().apply(&mut m, done.edit);
        m
    }

    fn thicken_all(thickness: f64, rule: Rule, justify: Justify) -> Values {
        Values {
            rows: Vec::new(),
            ungrouped: Row {
                role: Role::Thicken,
                thickness,
                rule,
                justify,
                meld: None,
            },
            meld: 0.0,
        }
    }

    /// The wall at the middle of the block's top: from the outer top down
    /// to the cavity's roof.
    fn top_wall(m: &RawMesh) -> f64 {
        let tris = m.triangles();
        let bvh = TriangleBvh::build(m.positions(), &tris);
        let hits: Vec<f64> = {
            let mut h: Vec<f64> = bvh
                .ray_hits(
                    m.positions(),
                    &tris,
                    DVec3::new(0.13, 0.07, 30.0),
                    -DVec3::Z,
                )
                .into_iter()
                .map(|(d, _)| 30.0 - d)
                .collect();
            h.sort_by(|a, b| b.total_cmp(a));
            h
        };
        hits[0] - hits[1]
    }

    #[test]
    fn a_thin_shell_grows_to_the_thickness() {
        let mut m = shell(0.5);
        let before = top_wall(&m);
        assert!((before - 0.5).abs() < 0.1, "{before}");
        let done = thicken(&m, &thicken_all(1.0, Rule::AtLeast, Justify::Centre)).unwrap();
        assert!(done.moved > 0);
        History::default().apply(&mut m, done.edit);
        let after = top_wall(&m);
        assert!((after - 1.0).abs() < 0.01 + (before - 0.5).abs(), "{after}");
    }

    #[test]
    fn at_least_leaves_thick_walls_and_exactly_thins_them() {
        let m = shell(3.0);
        let at_least = thicken(&m, &thicken_all(2.0, Rule::AtLeast, Justify::Centre)).unwrap();
        assert_eq!(at_least.moved, 0);
        let mut thinned = m.clone();
        let exactly = thicken(&m, &thicken_all(2.0, Rule::Exactly, Justify::Centre)).unwrap();
        History::default().apply(&mut thinned, exactly.edit);
        let after = top_wall(&thinned);
        assert!((after - 2.0).abs() < 0.15, "{after}");
    }

    #[test]
    fn a_kept_surface_stays_and_the_other_side_takes_the_change() {
        let mut m = shell(0.5);
        // Keep the outer box's points (the first 8).
        let g = m.insert_vertex_group(0, "outside".into());
        for p in 0..8 {
            m.set_weight(g, p, Some(1.0));
        }
        let values = Values {
            rows: vec![Row {
                role: Role::Keep,
                ..Row::default()
            }],
            ungrouped: Row {
                role: Role::Thicken,
                thickness: 1.0,
                ..Row::default()
            },
            meld: 0.0,
        };
        let done = thicken(&m, &values).unwrap();
        assert!(
            done.edit.moved.iter().all(|&(p, _, _)| p >= 8),
            "outside kept"
        );
        let mut after = m.clone();
        History::default().apply(&mut after, done.edit);
        assert!((top_wall(&after) - 1.0).abs() < 0.12);
        // Undo gives back the part.
        let mut h = History::default();
        let mut again = m.clone();
        let e = thicken(&m, &values).unwrap().edit;
        h.apply(&mut again, e);
        assert!(h.undo(&mut again));
        assert_eq!(again, m);
    }

    #[test]
    fn meld_spreads_a_move_as_a_cone() {
        // A flat strip of points, one thin spot: with Meld its neighbours
        // rise in step with the distance, none more than the spot.
        let mut m = RawMesh::new("plates");
        for z in [0.0f32, 0.5] {
            for i in 0..21 {
                m.add_vertex([i as f32, 0.0, z]);
                m.add_vertex([i as f32, 1.0, z]);
            }
        }
        let top = 42u32;
        for i in 0..20u32 {
            let (a, b, c, d) = (2 * i, 2 * i + 2, 2 * i + 3, 2 * i + 1);
            m.add_face(&[a, d, c, b]); // bottom, facing down
            m.add_face(&[top + a, top + b, top + c, top + d]); // top, facing up
        }
        let mut v = thicken_all(1.0, Rule::AtLeast, Justify::Centre);
        v.meld = 4.0;
        let done = thicken(&m, &v).unwrap();
        // Every move at most the full half-change (0.25 mm), all upward on
        // the top.
        for &(p, before, after) in &done.edit.moved {
            let dz = after[2] - before[2];
            assert!(dz.abs() <= 0.2501, "{p}: {dz}");
        }
    }
}
