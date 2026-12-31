//! # forge-mesh
//!
//! MeshForge — mesh model | v1.0.0 | Thursday 31 December 2026
//!
//! The two layers a mesh lives in, and everything that edits them:
//!
//! * the **raw layer**: an indexed face set with tolerant adjacency that takes
//!   any input as it arrives (non-manifold edges and points, duplicates,
//!   mixed winding, triangles, quads and n-gons);
//! * **promotion**: validation from the raw layer to the topology layer;
//!   anything that fails is reported with its location, never dropped
//!   silently;
//! * the **topology layer**: a strictly manifold half-edge structure in flat
//!   arrays with generational handles, so a stale handle fails safely instead
//!   of corrupting the mesh; quads and n-gons kept; per-element attributes
//!   (feature flags, density, sizing, symmetry tags, groups);
//! * the **reference mesh** (the original, never changed) and the **target
//!   mesh** (the new topology built over it);
//! * selection in Vertices, Edges and Faces modes, and undo.
//!
//! Dependency rule: depends only on `forge-geom`.
//!
//! Built so far:
//!
//! * [`topology`] — validated half-edge connectivity and boundary loops;
//! * [`promotion`] — read-only manifold validation with raw element locations;
//! * [`align`] — the whole mesh turned (a face to a plane, the principal
//!   axes) and placed (0.0.76);
//! * [`raw`] — the raw layer at its smallest: an indexed face set in flat
//!   arrays, edited without reshuffling;
//! * [`groups`] — vertex groups as Blender's: points with weights;
//! * [`history`] — undo and redo, each step the size of its edit;
//! * [`objects`] — objects as a face-partition of the one mesh; Combine,
//!   Separate Shells and Separate Selection (0.0.79);
//! * [`selection`] — faces selected as Blender selects them (Set, Extend,
//!   Subtract, Difference, Intersect);
//! * [`select_ops`] — Grow, Shrink, Select Connected, Loop Select and Ring
//!   Select, as Blender's (UI_STANDARD §3.5) (0.0.77);
//! * [`test_meshes`] — meshes generated in code until imports arrive;
//! * [`transform`] — Move, Rotate, Scale, Mirror about a pivot (0.0.73).

pub mod align;
pub mod groups;
pub mod history;
pub mod objects;
pub mod promotion;
pub mod raw;
pub mod scope;
pub mod select_ops;
pub mod selection;
pub mod test_meshes;
pub mod topology;
pub mod transform;
