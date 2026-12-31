//! # forge-repair
//!
//! MeshForge — inspection and repair | v1.0.0 | Thursday 31 December 2026
//!
//! Find, then fix. The Inspector checks only find and select; each fix is a
//! separate tool.
//!
//! * **Inspector checks:** non-manifold edges and points, holes, duplicate
//!   faces and points, zero-area faces, flipped normals, folded faces, needle
//!   triangles, small components, self-intersections.
//! * **Fuse:** the repair command, its steps run one at a time over the
//!   faults present: Weld, Zip, Fill, Split, Orient, and Resolve
//!   Self-Intersections (from `forge-intersect`).
//! * **Repair tools:** Erase and Fill, Bridge, Plane Cut, Mirror, Remove
//!   Small Components.
//!
//! Dependency rule: depends on `forge-geom`, `forge-mesh` and `forge-intersect`.
//!
//! Built so far:
//!
//! * [`bridge`] — Bridge: two boundary rings joined with a strip of faces,
//!   as an undoable edit;
//! * [`components`] — Remove Small Components: small pieces deleted, as an
//!   undoable edit;
//! * [`degenerate`] — Fuse's Degenerate step: slivers under the Degenerate
//!   Distance cleared without moving the surface further, as an undoable
//!   edit;
//! * [`erase`] — Erase and Fill: a region of faces deleted and the opening
//!   filled, blended to the surround (Faired) or flat, as an undoable edit;
//! * [`fair`] — Faired fill's refining and fairing of a hole's patch;
//! * [`fill`] — Fuse's Fill step, Flat or Faired: holes closed over their
//!   own rings, as an undoable edit;
//! * [`improve`] — Improve Triangles for Folded Faces: folded edges turned
//!   and folded points moved, within the Fold Distance, as an undoable
//!   edit;
//! * [`inspect`] — the Inspector's checks, faults grouped for the fault
//!   dots and the fault key;
//! * [`merge_flat`] — Merge Flat: faces meeting within an angle joined into
//!   one n-gon each, as an undoable edit;
//! * [`mirror`] — Mirror: the piece made symmetric about a plane, the kept
//!   side reflected across it and the two halves joined on the plane, as an
//!   undoable edit;
//! * [`orient`] — Fuse's Orient step: faces turned to agree, pieces found
//!   inside out by ray casting turned as a whole, as an undoable edit;
//! * [`planar`] — Make Planar Faces: bent faces split into triangles, or
//!   flattened within the Planar Distance, as an undoable edit;
//! * [`resolve`] — Fuse's Resolve Self-Intersections step: crossings cut
//!   exactly, all but the outer skin removed, the result checked, rounded,
//!   re-cut and tidied, as an undoable edit;
//! * [`split`] — Fuse's Split step: faces deleted where the surface is not
//!   manifold (over-shared edges, non-manifold points), as an undoable edit;
//! * [`weld`] — Fuse's Weld step: points within the Weld Distance joined,
//!   as an undoable edit;
//! * [`zip`] — Fuse's Zip step: cracks narrower than the Zip Distance
//!   closed (T-vertices split, the sides joined), as an undoable edit.

pub mod bridge;
pub mod components;
pub mod degenerate;
pub mod divide_edges;
mod edge_edit;
pub mod erase;
pub mod fair;
pub mod fill;
pub mod improve;
pub mod inspect;
pub mod make_face;
pub mod merge;
pub mod merge_flat;
pub mod mirror;
pub mod orient;
pub mod planar;
pub mod plane_cut;
pub mod pole_move;
pub mod resolve;
pub mod rotate_edge;
pub mod slide_loop;
pub mod split;
pub mod surface;
pub mod weld;
pub mod zip;
