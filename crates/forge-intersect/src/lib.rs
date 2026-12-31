//! # forge-intersect
//!
//! MeshForge — self-intersections | v1.0.0 | Thursday 31 December 2026
//!
//! **Resolve Self-Intersections**, the last step of Fuse:
//!
//! * exact arrangement: every crossing between triangles is found with exact
//!   predicates and cut in;
//! * the pieces are classified inside or outside by generalised winding
//!   numbers, and the inside pieces removed.
//!
//! The result is manifold or the step is refused with the reason. There are
//! no booleans in MeshForge.
//!
//! Dependency rule: depends on `forge-geom` and `forge-mesh`.
//!
//! Built so far: [`exact`], exact points in fractions; [`cut`], the
//! crossings found and every crossed triangle cut along them (0.0.29);
//! [`classify`], the pieces judged inside or outside by winding numbers
//! (0.0.30).

pub mod classify;
pub mod cut;
pub mod exact;
