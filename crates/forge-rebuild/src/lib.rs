//! # forge-rebuild
//!
//! MeshForge — rebuilding | v1.0.0 | Thursday 31 December 2026
//!
//! Makes a closed manifold from input too broken for Fuse, or from points.
//! Its output is never final topology.
//!
//! * **Voxel Remesh**, three modes:
//!   * **Voxel:** true to size, inside cavities kept; a sparse grid sized in
//!     millimetres; inside and outside decided by generalised winding
//!     numbers; dual contouring, so creases stay crisp; a warning wherever a
//!     wall is thinner than the voxel size, with local refinement there;
//!   * **Alpha Wrap:** always a valid closed surface from any input, wrapped
//!     from outside with a small offset; inside cavities are not kept;
//!   * **Screened Poisson:** for point clouds.
//! * **Point clouds:** Estimate Normals (consistently oriented), Remove
//!   Outliers, Simplify Points.
//! * **Hollow:** an inner wall at a set thickness, with drain holes; regions
//!   thinner than twice the wall stay solid and are marked.
//! * **Thicken Shell:** an open single-sided surface given a thickness
//!   (unsigned distance), closing it into a part.
//!
//! Dependency rule: depends on `forge-geom` and `forge-mesh`.
//!
//! Built so far:
//!
//! * [`convert`] — surface triangles to signed voxel distances;
//! * [`extract`] — dual contouring of signed voxel grids;
//! * [`extract::refine`] — thin-wall warnings and local half-step sampling;
//! * [`grid`] — sparse narrow-band voxel distances in millimetres;
//! * [`drain`] — drain holes for Hollow: each hole's cylinder, the
//!   rules, and two holes proposed on each cavity (SD-MF-005);
//! * [`hollow`] — Hollow: an inner wall from a distance field, preserved
//!   vertex groups kept solid, regions too thin to hollow reported;
//! * [`shell`] — Thicken Shell: an open sheet kept as the constant surface,
//!   a copy made from it by group thickness, joined by rims;
//! * [`thicken`] — Thicken Walls: walls brought to a thickness by group,
//!   the mesh's own points moved;
//! * [`tetra`] — marching tetrahedra: a sampled field's zero surface,
//!   closed and manifold.

pub mod alpha_wrap;
pub mod convert;
pub mod drain;
pub mod extract;
pub mod grid;
pub mod hollow;
pub mod points;
pub mod poisson;
pub mod shell;
pub mod tetra;
pub mod thicken;
