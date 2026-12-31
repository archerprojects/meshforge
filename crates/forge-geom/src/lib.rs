//! # forge-geom
//!
//! MeshForge — geometric foundations | v1.0.0 | Thursday 31 December 2026
//!
//! The maths layer every other MeshForge crate builds on. It will own:
//!
//! * the named tolerances, so that no other crate invents its own epsilon;
//! * exact orientation predicates (Shewchuk's adaptive-precision predicates),
//!   which decide every topology question: side, collinear, coplanar;
//! * planes, Newell fitting, and mapping between 3D points and plane
//!   coordinates;
//! * closest points between points, segments and triangles;
//! * constrained triangulation of flat loops (flat hole fill);
//! * generalised winding numbers, for a robust inside/outside answer on
//!   broken meshes;
//! * ray picking and a bounding volume hierarchy over triangles, built for
//!   meshes of ten million triangles and more.
//!
//! Positions are stored as `f32` millimetres; every computation runs in `f64`.
//! Every `f32` converts to `f64` exactly, so the predicates stay exact.
//!
//! Dependency rule: this crate depends on no other MeshForge crate.
//!
//! Built so far:
//!
//! * [`winding`] — signed generalised winding for voxel classification (SD-MF-022);
//! * [`pick`] — ray against triangles (Möller–Trumbore), nearest hit;
//! * [`bvh`] — the bounding volume hierarchy over display triangles, for
//!   ray casts, every hit along a ray, box-overlap searches and the nearest
//!   point;
//! * [`closest`] — the point of a triangle closest to a point;
//! * [`predicates`] — exact orientation tests (Shewchuk), through the
//!   `robust` crate;
//! * [`project`] — points pulled onto a target surface, nearest or along
//!   the normal (Project, SD-MF-008).

pub mod bvh;
pub mod closest;
pub mod pick;
pub mod predicates;
pub mod project;
pub mod winding;

/// Re-exported so downstream crates use the same `glam` types and version.
pub use glam::{DMat3, DMat4, DVec2, DVec3};
