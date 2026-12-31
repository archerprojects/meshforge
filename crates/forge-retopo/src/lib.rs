//! # forge-retopo
//!
//! MeshForge — retopology | v1.0.0 | Thursday 31 December 2026
//!
//! Both kinds of retopology over a reference mesh.
//!
//! * **Automatic:** the pipeline preprocess → field → layout → quantize →
//!   extract → relax and reproject, each stage replaceable; target quad count
//!   reached by adjusting the global scale; symmetry by remeshing one half,
//!   mirroring and welding the seam.
//! * **Manual:** quads drawn snapped to the reference, strips from strokes,
//!   patch fill of closed loops, loop tools, relax that keeps every vertex on
//!   the reference.
//! * **Project:** the target's points pulled onto the reference surface on
//!   demand, so a subdivided target recovers the original detail.
//!
//! Final quads are always reprojected onto the reference mesh, never onto an
//! intermediate.
//!
//! Dependency rule: depends on `forge-geom`, `forge-mesh`, `forge-remesh`, `forge-field` and
//! `forge-quantize`.

pub mod contours;
/// Manual retopology: Draw Quads (M16) — corners clicked on the reference
/// surface, every four a quad, welded and surface-oriented on build.
pub mod draw;
pub mod grid;
pub mod insert_loop;
pub mod patch;
pub mod relax;
pub mod strip;
