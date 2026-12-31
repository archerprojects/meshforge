//! # forge-analyse
//!
//! MeshForge — analysis | v1.0.0 | Thursday 31 December 2026
//!
//! Measures a mesh and never changes it.
//!
//! * **Thickness:** a colour map of wall thickness against a minimum in mm.
//! * **Measure:** point to point, wall thickness at a point, area and
//!   perimeter of the selection.
//! * **Section:** the cross-section outline at a plane, with its area and
//!   perimeter.
//! * **Compare:** a signed distance colour map between two objects, with
//!   min, max, mean and RMS in mm.
//! * **Maps:** curvature (mean, Gaussian) and triangle quality.
//! * **Statistics:** volume, area, size, shells, boundaries, genus; for quad
//!   meshes, pole counts by valence.
//!
//! Dependency rule: depends on `forge-geom` and `forge-mesh`.
//!
//! Built so far:
//!
//! * [`statistics`] — faces, points, shells, size and the closed volume,
//!   for the statistics overlay;
//! * [`thickness`] — wall thickness by the inscribed sphere, per face and
//!   point, and at a point ([`thickness::thickness_at`]), free of UI for the
//!   suite (SD-MF-008);
//! * [`measure`] — the area and perimeter of a face selection (M08), free of
//!   UI;
//! * [`section`] — the cross-section outline at a plane, with its area and
//!   perimeter (M08), free of UI;
//! * [`curvature`] — discrete mean and Gaussian curvature at every point
//!   (M08's Curvature map), free of UI;
//! * [`quality`] — triangle shape quality at every face and point (M08's
//!   triangle-quality map), free of UI;
//! * [`compare`] — the signed nearest-surface deviation of one object from
//!   another (M08's Compare map), free of UI.

pub mod compare;
pub mod curvature;
pub mod measure;
pub mod quality;
pub mod section;
pub mod statistics;
pub mod thickness;
