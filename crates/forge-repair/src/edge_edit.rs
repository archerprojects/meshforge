//! MeshForge — shared interior edge edit checks | v1.0.0 | Thursday 31 December 2026
use forge_mesh::{history::Edit, promotion, raw::RawMesh, topology::Topology};

pub(crate) struct Pair {
    pub faces: [u32; 2],
    // The first face follows this direction, the second runs opposite.
    pub edge: [u32; 2],
}

pub(crate) fn selected_pairs(mesh: &RawMesh) -> Result<Vec<Pair>, &'static str> {
    interior_pairs(mesh, mesh.selected_edges())
}

pub(crate) fn interior_pairs(
    mesh: &RawMesh,
    selected: &std::collections::HashSet<[u32; 2]>,
) -> Result<Vec<Pair>, &'static str> {
    let selected_edge = |a, b| selected.contains(&forge_mesh::raw::edge_key(a, b));
    if selected.is_empty() {
        return Err("Select Interior Edges");
    }
    let object = mesh.active_object();
    if mesh.object_locked(object) || !mesh.object_visible(object) {
        return Err("Unlock And Show The Active Object First");
    }
    let topo = Topology::promote(mesh).map_err(|_| "Inspect And Repair Mesh Topology First")?;
    let mut pairs = Vec::with_capacity(selected.len());
    for edge in topo.edges() {
        let [a, b] = topo.pair(edge).unwrap().map(|h| topo.links(h).unwrap());
        let end = |side: forge_mesh::topology::Links| topo.links(side.next).unwrap().point;
        if !selected_edge(a.point, end(a)) && !selected_edge(b.point, end(b)) {
            continue;
        }
        let (Some(f), Some(g)) = (a.face, b.face) else {
            return Err("Select Interior Edges Only");
        };
        if a.point != end(b) || b.point != end(a) {
            return Err("Cannot Edit Across Split Point Seams");
        }
        if mesh.is_feature(a.point, b.point) {
            return Err("Untag Feature Edges Before Editing");
        }
        let [i, j] = [f, g].map(|face| topo.raw_face(face).unwrap());
        if [i, j]
            .iter()
            .any(|&id| mesh.object_of(id as usize) != object)
        {
            return Err("Select Edges Within The Active Object");
        }
        pairs.push(Pair {
            faces: [i, j],
            edge: [a.point, b.point],
        });
    }
    if pairs.len() != selected.len() {
        return Err("Selection Contains Missing Edges");
    }
    Ok(pairs)
}

pub(crate) fn validated_mesh(mesh: &RawMesh, edit: &Edit) -> Result<RawMesh, &'static str> {
    let mut trial = mesh.clone();
    for &(v, _, after) in &edit.moved {
        trial.set_position(v as usize, after);
    }
    for &f in &edit.removed {
        trial.set_removed(f as usize, true);
    }
    for face in &edit.added_faces {
        if !trial.add_face(face) {
            return Err("Invalid Polygon");
        }
    }
    if !promotion::validate(&trial).can_promote() {
        return Err("Edit Would Create Invalid Topology");
    }
    Ok(trial)
}
