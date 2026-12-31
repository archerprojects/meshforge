//! # forge-remesh
//!
//! MeshForge — triangle tools | v1.0.0 | Thursday 31 December 2026
//!
//! Triangle tools that prepare a clean surface for the field solver, and
//! stand as tools of their own:
//!
//! * **Triangle Remesh:** isotropic to a target edge length, or adaptive,
//!   finer where curvature or features demand it;
//! * **Decimate:** to a target count, keeping features;
//! * **Improve Triangles:** edge flips for shape or curvature;
//! * **Smooth** (Laplacian, Taubin, HC) and **Denoise** (Two-Step);
//! * **Subdivide:** Butterfly, Loop, Catmull-Clark, Midpoint;
//! * **Triangles to Quads** (smart pairing);
//! * **Merge Flat:** coplanar faces joined into one n-gon within an angle
//!   tolerance.
//!
//! Built so far: **Remesh**'s Edge Length rows ([`isotropic`], 0.0.46);
//! its Tolerance and Count rows, sized by curvature ([`sizing`], 0.0.50);
//! its Quads and Mixed output ([`quad`], 0.0.51); **Smooth** and
//! **Denoise** ([`smooth`], 0.0.72, MeshLab's methods, for the suite);
//! **Decimate** ([`decimate`], 0.0.75, quadric edge collapse); **Subdivide**
//! ([`subdivide`], 0.0.111, Loop and modified Butterfly); **Triangles to
//! Quads** ([`tri_quads`], 0.0.112, greedy pairing within a fold tolerance).
//!
//! Dependency rule: depends on `forge-geom` and `forge-mesh`.

pub mod decimate;
pub mod isotropic;
pub mod quad;
pub mod sizing;
pub mod smooth;
pub mod subdivide;
pub mod tri_quads;
