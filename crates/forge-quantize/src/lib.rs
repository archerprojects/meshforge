//! # forge-quantize
//!
//! MeshForge — layout and quantization | v1.0.0 | Thursday 31 December 2026
//!
//! Turns the cross field into quads:
//!
//! * patch layout traced from the field, with every feature line on a patch
//!   boundary;
//! * quantization of the layout to whole quad counts, solved as a minimum-cost
//!   flow problem by this crate's own solver;
//! * extraction of a pure-quad mesh from the quantized patches.
//!
//! Dependency rule: depends on `forge-geom`, `forge-mesh` and `forge-field`.
