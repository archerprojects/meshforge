//! # forge-render
//!
//! MeshForge — canvas renderer | v1.0.0 | Thursday 31 December 2026
//!
//! The wgpu renderer for the canvas. It reads meshes and never changes them.
//!
//! * an orbit camera in `f64`, Z-up, zoom to the cursor, reversed-Z depth;
//! * meshes resident on the GPU with partial updates, so editing a region
//!   of a ten-million-triangle mesh does not rebuild the whole display;
//! * wireframe drawn in the shader, not as line geometry;
//! * flat, smooth and matcap shading;
//! * reference and target shown together for retopology;
//! * rendering into an offscreen texture, which also serves Export Canvas
//!   Image at any size.
//!
//! Built so far:
//!
//! * [`camera`] — orbit camera, standard views, zoom to cursor, projections;
//! * [`export`] — Export Canvas Image: sizes, backgrounds, PNG and JPG
//!   (SD-MF-007);
//! * [`lines`] — line vertices and the axes;
//! * [`mesh`] — meshes resident on the GPU;
//! * [`renderer`] — GPU pipelines, rendering into an offscreen texture that
//!   the application shows inside the UI.
//!
//! Dependency rule: depends on `forge-geom` and `forge-mesh`.

pub mod camera;
pub mod export;
pub mod lines;
pub mod mesh;
pub mod renderer;
