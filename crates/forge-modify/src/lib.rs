//! MeshForge — forge-modify | v1.0.0 | Thursday 31 December 2026
//!
//! The modify engine (production notes §2 item 44): a headless engine crate,
//! owned by MeshForge, that reshapes a surface while keeping its detail. The
//! tools it will hold — Laplacian editing with detail transfer (Sorkine et
//! al., SGP 2004), ARAP (Sorkine and Alexa, SGP 2007), Poisson merging (Yu et
//! al., TOG 2004) and Unsharp Masking Geometry (Herholz et al., 2017) — all
//! rest on one differential operator and one sparse solve.
//!
//! Built so far:
//!
//! * [`laplacian`] — the cotangent Laplace–Beltrami operator and the lumped
//!   vertex-area mass, assembled over a triangle mesh;
//! * [`solve`] — a cached sparse Cholesky factorisation (faer) that solves the
//!   symmetric positive-definite systems the tools form;
//! * [`rotation`] — the best-fit rotation of a correlation matrix, shared by
//!   the tools that rotate detail;
//! * [`editing`] — Laplacian surface editing with rotation-corrected
//!   differential coordinates, and detail transfer;
//! * [`arap`] — as-rigid-as-possible deformation (local rotations, global
//!   solve);
//! * [`poisson`] — gradient-domain Poisson merge of a part into a surface;
//! * [`unsharp`] — unsharp masking geometry (smooth, difference, scale, add).
//!
//! No UI; the shell wires the tools in later. Dependency rule: depends only on
//! `forge-geom` and `forge-mesh` (and faer).

pub mod arap;
pub mod editing;
pub mod laplacian;
pub mod poisson;
pub mod rotation;
pub mod solve;
pub mod unsharp;

pub use arap::arap;
pub use editing::{EditConstraint, differential_coordinates, laplacian_edit, transfer_detail};
pub use laplacian::{
    cotangent_laplacian, cotangent_laplacian_of, mesh_positions, mesh_triangles, vertex_areas,
};
pub use poisson::{coordinate_gradients, face_area_normal, poisson_merge};
pub use solve::{SolveError, SpdCholesky};
pub use unsharp::{smooth, unsharp_mask};
