//! # forge-field
//!
//! MeshForge — fields | v1.0.0 | Thursday 31 December 2026
//!
//! The fields that steer automatic retopology:
//!
//! * features: edges found by dihedral angle, edges the user tags, and group
//!   boundaries;
//! * the sizing field: curvature-adaptive size blended with painted density;
//! * guides: strokes drawn on the surface, constraining direction;
//! * the cross field: smooth four-way directions aligned to features and
//!   guides, with its singularities.
//!
//! Solves run in `f64`.
//!
//! Dependency rule: depends on `forge-geom` and `forge-mesh`.

pub mod density;
pub mod features;
pub mod guides;
