//! MeshForge — tool icons | v1.0.0 | Thursday 31 December 2026
//!
//! Line icons for the Operations Bar and its panels, drawn as vectors with
//! the egui painter. Drawing them in code (rather than shipping image files)
//! keeps them sharp at any display scale, lets them follow the theme colour
//! and the disabled state, and adds no dependencies.
//!
//! A tool shared with the sibling application keeps the same drawing, so
//! the two look alike; MeshForge's own tools get new drawings in the same
//! style. A tool without an icon yet shows a short text label.
//!
//! Each icon is described in a unit square (0..1, y down) and scaled into the
//! button. [`paint`] returns `false` for an unknown name so the caller can fall
//! back to its label.

use std::f32::consts::{FRAC_PI_2, PI, TAU};

use egui::{Color32, Painter, Pos2, Rect, Stroke, pos2};

/// Draws the icon `name` into `rect`. Returns `false` if there is no icon.
pub fn paint(painter: &Painter, rect: Rect, name: &str, color: Color32) -> bool {
    let p = Pen {
        painter,
        rect: rect.shrink(rect.width() * 0.16),
        stroke: Stroke::new(1.5, color),
        color,
    };
    match name {
        // ----- shared tools -----
        "Orbit" => {
            p.ellipse((0.5, 0.5), 0.42, 0.22);
            p.dot((0.5, 0.5));
            p.poly(&[(0.78, 0.18), (0.92, 0.5), (0.68, 0.36)], false);
        }
        "Pan" => {
            p.line((0.5, 0.15), (0.5, 0.85));
            p.line((0.15, 0.5), (0.85, 0.5));
            p.circle((0.5, 0.5), 0.12);
        }
        "Zoom" => {
            p.circle((0.42, 0.42), 0.28);
            p.line((0.62, 0.62), (0.9, 0.9));
        }
        "Zoom Extents" => {
            p.circle((0.45, 0.45), 0.22);
            p.line((0.61, 0.61), (0.8, 0.8));
            for (a, b, c) in [
                ((0.05, 0.25), (0.05, 0.05), (0.25, 0.05)),
                ((0.75, 0.05), (0.95, 0.05), (0.95, 0.25)),
                ((0.05, 0.75), (0.05, 0.95), (0.25, 0.95)),
            ] {
                p.poly(&[a, b, c], false);
            }
        }
        "Undo" => {
            p.poly(
                &[(0.85, 0.8), (0.85, 0.5), (0.65, 0.35), (0.15, 0.35)],
                false,
            );
            p.line((0.15, 0.35), (0.35, 0.15));
            p.line((0.15, 0.35), (0.35, 0.55));
        }
        "Redo" => {
            p.poly(
                &[(0.15, 0.8), (0.15, 0.5), (0.35, 0.35), (0.85, 0.35)],
                false,
            );
            p.line((0.85, 0.35), (0.65, 0.15));
            p.line((0.85, 0.35), (0.65, 0.55));
        }
        // The Pivot Point choices, as SketchSmith 1.6.0's (83ca34a;
        // SD-MF-012).
        "Bounding Box Center" => {
            // A dashed box round its centre point.
            p.dashed_rect((0.1, 0.1), (0.9, 0.9));
            p.dot((0.5, 0.5));
        }
        "3D Cursor" => {
            // Blender's cursor: a ring with cross hairs.
            p.circle((0.5, 0.5), 0.26);
            p.line((0.5, 0.05), (0.5, 0.3));
            p.line((0.5, 0.7), (0.5, 0.95));
            p.line((0.05, 0.5), (0.3, 0.5));
            p.line((0.7, 0.5), (0.95, 0.5));
        }
        "Individual Origins" => {
            // Two pieces, each with its own point.
            p.poly(
                &[(0.08, 0.15), (0.45, 0.15), (0.45, 0.52), (0.08, 0.52)],
                true,
            );
            p.poly(
                &[(0.55, 0.48), (0.92, 0.48), (0.92, 0.85), (0.55, 0.85)],
                true,
            );
            p.dot((0.265, 0.335));
            p.dot((0.735, 0.665));
        }
        "Median Point" => {
            // Three points and their middle.
            p.dot((0.15, 0.8));
            p.dot((0.85, 0.75));
            p.dot((0.45, 0.15));
            p.circle((0.48, 0.57), 0.09);
        }
        "Active Element" => {
            // A face with one corner filled bright.
            p.poly(
                &[(0.12, 0.12), (0.88, 0.12), (0.88, 0.88), (0.12, 0.88)],
                true,
            );
            p.blob((0.88, 0.12), 0.12);
        }
        // The select modes as SketchSmith's (SD-MF-002; its icons.rs at
        // 8257f07 and 0094417).
        "Select Vertices" => {
            // Four points, nothing joining them.
            for c in [(0.2, 0.2), (0.8, 0.2), (0.8, 0.8), (0.2, 0.8)] {
                p.blob(c, 0.09);
            }
        }
        "Select Edges" => {
            // The same four points, joined.
            p.poly(&[(0.2, 0.2), (0.8, 0.2), (0.8, 0.8), (0.2, 0.8)], true);
            for c in [(0.2, 0.2), (0.8, 0.2), (0.8, 0.8), (0.2, 0.8)] {
                p.blob(c, 0.09);
            }
        }
        "Select Faces" => {
            // A face alone, no points.
            p.face(&[(0.2, 0.2), (0.8, 0.2), (0.8, 0.8), (0.2, 0.8)]);
        }
        "Select Connected" => {
            p.poly(&[(0.08, 0.3), (0.5, 0.3), (0.5, 0.7), (0.08, 0.7)], true);
            p.poly(&[(0.5, 0.3), (0.92, 0.3), (0.92, 0.7), (0.5, 0.7)], true);
            p.dot((0.29, 0.5));
            p.dot((0.71, 0.5));
        }
        "Mirror" => {
            p.dashed((0.5, 0.05), (0.5, 0.95));
            p.poly(&[(0.4, 0.25), (0.08, 0.75), (0.4, 0.75)], true);
            p.poly(&[(0.6, 0.25), (0.92, 0.75), (0.6, 0.75)], true);
        }
        "Bridge" => {
            // Two rings joined by a band.
            p.ellipse((0.2, 0.5), 0.1, 0.25);
            p.ellipse((0.8, 0.5), 0.1, 0.25);
            p.line((0.2, 0.25), (0.8, 0.25));
            p.line((0.2, 0.75), (0.8, 0.75));
        }
        "Smooth" => {
            // A jagged line and the smooth one it becomes.
            p.line((0.08, 0.4), (0.3, 0.2));
            p.line((0.3, 0.2), (0.5, 0.45));
            p.line((0.5, 0.45), (0.7, 0.18));
            p.line((0.7, 0.18), (0.92, 0.4));
            p.curve(|t| (0.08 + 0.84 * t, 0.75 - 0.08 * (t * PI).sin()));
        }
        "Dissolve" => {
            // Two straight edges; the point between them fades to a ring.
            p.line((0.08, 0.7), (0.42, 0.5));
            p.line((0.58, 0.41), (0.92, 0.2));
            p.circle((0.5, 0.455), 0.07);
        }
        "Delete" => {
            p.poly(&[(0.2, 0.7), (0.6, 0.15), (0.9, 0.38), (0.5, 0.92)], true);
            p.line((0.35, 0.5), (0.65, 0.73));
        }
        "Make Face" => {
            // An open outline, closed by a dashed edge, the face hatched in.
            p.line((0.15, 0.85), (0.15, 0.15));
            p.line((0.15, 0.15), (0.85, 0.15));
            p.dashed((0.85, 0.15), (0.15, 0.85));
            for t in [0.3f32, 0.45, 0.6] {
                p.line((0.15, t), (t, 0.15));
            }
            p.dot((0.15, 0.85));
            p.dot((0.85, 0.15));
        }
        "Divide Edges" => {
            // An edge cut into equal parts.
            p.line((0.08, 0.5), (0.92, 0.5));
            for x in [0.08f32, 0.36, 0.64, 0.92] {
                p.line((x, 0.38), (x, 0.62));
            }
        }
        "Hide" => {
            // An eye, struck through.
            p.ellipse((0.5, 0.5), 0.4, 0.22);
            p.circle((0.5, 0.5), 0.1);
            p.line((0.15, 0.85), (0.85, 0.15));
        }
        "Show" => {
            // An open eye.
            p.ellipse((0.5, 0.5), 0.4, 0.22);
            p.circle((0.5, 0.5), 0.1);
            p.dot((0.5, 0.5));
        }
        "Make Planar Faces" => {
            // A wavy line pressed flat onto a plane.
            p.curve(|t| (0.1 + 0.8 * t, 0.35 + 0.1 * (t * 12.0).sin()));
            p.line((0.1, 0.72), (0.9, 0.72));
            p.line((0.5, 0.48), (0.5, 0.64));
        }
        "Select by Condition" => {
            p.circle((0.28, 0.28), 0.17);
            p.poly(
                &[(0.56, 0.12), (0.88, 0.12), (0.88, 0.44), (0.56, 0.44)],
                true,
            );
            p.poly(&[(0.1, 0.88), (0.28, 0.56), (0.46, 0.88)], true);
            p.line((0.56, 0.88), (0.88, 0.56));
        }
        "Inspect" => {
            // A magnifying glass over a face's corner.
            p.poly(&[(0.08, 0.92), (0.08, 0.45), (0.55, 0.45)], false);
            p.circle((0.58, 0.42), 0.22);
            p.line((0.74, 0.58), (0.92, 0.76));
        }
        "Fuse" => {
            // A brush sweeping loose bits off an edge.
            p.line((0.08, 0.88), (0.92, 0.88));
            p.line((0.62, 0.12), (0.42, 0.62));
            p.poly(
                &[(0.3, 0.58), (0.56, 0.68), (0.5, 0.84), (0.22, 0.74)],
                true,
            );
            p.dot((0.78, 0.7));
            p.dot((0.86, 0.56));
        }
        "Merge" => {
            // Two pieces meeting, with a weld bead's ripples over the joint.
            p.line((0.08, 0.75), (0.42, 0.75));
            p.line((0.58, 0.75), (0.92, 0.75));
            for x in [0.38f32, 0.5, 0.62] {
                p.arc((x, 0.62), 0.09, PI, PI * 2.0);
            }
            p.line((0.42, 0.75), (0.58, 0.75));
        }
        "Plane Cut" => {
            p.poly(
                &[(0.08, 0.92), (0.55, 0.45), (0.92, 0.08), (0.7, 0.55)],
                true,
            );
            p.line((0.08, 0.92), (0.3, 0.7));
        }
        "Separate Shells" => {
            // A dashed box with its contents bursting out.
            p.dashed_rect((0.3, 0.3), (0.7, 0.7));
            for (a, b) in [
                ((0.3, 0.3), (0.08, 0.08)),
                ((0.7, 0.3), (0.92, 0.08)),
                ((0.3, 0.7), (0.08, 0.92)),
                ((0.7, 0.7), (0.92, 0.92)),
            ] {
                p.line(a, b);
            }
        }
        "Features" => {
            p.curve(|t| (0.08 + 0.42 * t, 0.8 - 0.5 * (FRAC_PI_2 * t).sin()));
            p.line((0.5, 0.3), (0.92, 0.8));
        }
        "Brush" => {
            p.poly(&[(0.2, 0.4), (0.55, 0.1), (0.85, 0.45), (0.5, 0.8)], true);
            p.curve(|t| (0.2 - 0.08 * (PI * t).sin(), 0.4 + 0.45 * t));
        }
        "Rotate Edge" => {
            p.arc((0.5, 0.5), 0.38, -FRAC_PI_2, PI);
            p.poly(&[(0.02, 0.42), (0.12, 0.55), (0.24, 0.43)], false);
        }
        "Project" => {
            // A line carried up to a sloping face.
            p.line((0.25, 0.92), (0.25, 0.45));
            p.line((0.25, 0.45), (0.25, 0.3));
            p.line((0.05, 0.4), (0.95, 0.1));
            p.ellipse((0.25, 0.33), 0.05, 0.05);
        }
        "Hollow" => {
            p.poly(
                &[(0.08, 0.08), (0.92, 0.08), (0.92, 0.92), (0.08, 0.92)],
                true,
            );
            p.poly(&[(0.3, 0.3), (0.7, 0.3), (0.7, 0.7), (0.3, 0.7)], true);
        }
        "Thicken Shell" => {
            p.poly(&[(0.1, 0.65), (0.6, 0.65), (0.9, 0.85), (0.4, 0.85)], true);
            p.line((0.5, 0.6), (0.5, 0.1));
            p.poly(&[(0.38, 0.24), (0.5, 0.1), (0.62, 0.24)], false);
        }
        "Thicken Walls" => {
            // A wall, its two faces pushed apart.
            p.line((0.42, 0.15), (0.42, 0.85));
            p.line((0.58, 0.15), (0.58, 0.85));
            for (x, d) in [(0.3f32, -1.0f32), (0.7, 1.0)] {
                p.line((x, 0.5), (x + 0.18 * d, 0.5));
                p.poly(
                    &[
                        (x + 0.1 * d, 0.42),
                        (x + 0.18 * d, 0.5),
                        (x + 0.1 * d, 0.58),
                    ],
                    false,
                );
            }
        }
        "Strip from Stroke" => {
            p.curve(|t| (0.2 + 0.7 * t, 0.85 - 0.7 * t * t));
            p.ellipse((0.2, 0.85), 0.1, 0.06);
            p.ellipse((0.9, 0.15), 0.06, 0.1);
        }
        "Contours" => {
            // A square of points pulled round onto a circle.
            p.ellipse((0.5, 0.5), 0.36, 0.36);
            for (x, y) in [(0.24f32, 0.24f32), (0.76, 0.24), (0.76, 0.76), (0.24, 0.76)] {
                p.ellipse((x, y), 0.05, 0.05);
            }
        }
        "Draw Quads" => p.poly(
            &[(0.15, 0.15), (0.85, 0.15), (0.85, 0.85), (0.15, 0.85)],
            true,
        ),
        "Grid Strokes" => {
            p.line((0.15, 0.85), (0.85, 0.15));
            p.dot((0.15, 0.85));
            p.dot((0.85, 0.15));
        }
        "Erase and Fill" => {
            // Two lines meeting short of a corner, an arrow closing the gap.
            p.line((0.15, 0.85), (0.15, 0.3));
            p.line((0.3, 0.15), (0.85, 0.15));
            p.dot((0.15, 0.3));
            p.dot((0.3, 0.15));
            p.line((0.15, 0.15), (0.24, 0.24));
            p.dashed((0.15, 0.3), (0.15, 0.15));
            p.dashed((0.3, 0.15), (0.15, 0.15));
        }
        "Align" => {
            p.line((0.2, 0.8), (0.9, 0.8));
            p.line((0.2, 0.8), (0.2, 0.1));
            p.line((0.2, 0.8), (0.65, 0.4));
            p.dot((0.2, 0.8));
        }
        // ----- MeshForge's own tools -----
        "Grow" => {
            // A square inside a square, arrows pointing out.
            p.poly(
                &[(0.35, 0.35), (0.65, 0.35), (0.65, 0.65), (0.35, 0.65)],
                true,
            );
            p.dashed_rect((0.1, 0.1), (0.9, 0.9));
            for (a, b) in [((0.3, 0.3), (0.15, 0.15)), ((0.7, 0.7), (0.85, 0.85))] {
                p.line(a, b);
            }
            p.poly(&[(0.15, 0.27), (0.15, 0.15), (0.27, 0.15)], false);
            p.poly(&[(0.85, 0.73), (0.85, 0.85), (0.73, 0.85)], false);
        }
        "Shrink" => {
            // A square inside a square, arrows pointing in.
            p.poly(
                &[(0.35, 0.35), (0.65, 0.35), (0.65, 0.65), (0.35, 0.65)],
                true,
            );
            p.dashed_rect((0.1, 0.1), (0.9, 0.9));
            for (a, b) in [((0.15, 0.15), (0.3, 0.3)), ((0.85, 0.85), (0.7, 0.7))] {
                p.line(a, b);
            }
            p.poly(&[(0.3, 0.18), (0.3, 0.3), (0.18, 0.3)], false);
            p.poly(&[(0.7, 0.82), (0.7, 0.7), (0.82, 0.7)], false);
        }
        "Loop Select" => {
            // A grid, one row of edges picked out.
            grid(&p);
            for d in [-0.03f32, 0.0, 0.03] {
                p.line((0.1, 0.5 + d), (0.9, 0.5 + d));
            }
        }
        "Ring Select" => {
            // A grid, the rungs across one row picked out.
            grid(&p);
            for x in [0.1f32, 0.37, 0.63, 0.9] {
                for d in [-0.025f32, 0.025] {
                    p.line((x + d, 0.37), (x + d, 0.63));
                }
            }
        }
        "Tweak" => {
            // A pointer.
            pointer(&p, (0.3, 0.12), 0.75);
        }
        "Select Box" => {
            // A dashed box, a pointer at its far corner.
            p.dashed_rect((0.08, 0.08), (0.62, 0.62));
            pointer(&p, (0.55, 0.55), 0.42);
        }
        "Select Lasso" => {
            // A dashed loop with its tail.
            let ring: Vec<(f32, f32)> = (0..=24)
                .map(|i| {
                    let a = i as f32 / 24.0 * TAU;
                    (0.5 + 0.38 * a.cos(), 0.38 + 0.25 * a.sin())
                })
                .collect();
            for pair in ring.chunks(2) {
                if let [a, b] = pair {
                    p.line(*a, *b);
                }
            }
            p.poly(&[(0.5, 0.63), (0.42, 0.78), (0.52, 0.92)], false);
        }
        "Vertex Groups" | "Groups" => {
            // Faces in two sets, one outlined round.
            p.dashed_rect((0.08, 0.08), (0.56, 0.56));
            for (x, y) in [(0.14f32, 0.14f32), (0.32, 0.14), (0.14, 0.32), (0.32, 0.32)] {
                p.square((x + 0.09, y + 0.09), 0.07);
            }
            for (x, y) in [(0.62f32, 0.62f32), (0.8, 0.62), (0.62, 0.8)] {
                p.square((x + 0.05, y + 0.05), 0.06);
            }
        }
        "Select Circle" => {
            // A brush circle round a dot.
            p.circle((0.5, 0.5), 0.38);
            p.dot((0.5, 0.5));
        }
        "Surface Check" => {
            // A wavy surface, a tick over it.
            let wave: Vec<(f32, f32)> = (0..=16)
                .map(|i| {
                    let x = 0.08 + 0.84 * i as f32 / 16.0;
                    (x, 0.72 + 0.08 * (x * 12.0).sin())
                })
                .collect();
            p.poly(&wave, false);
            p.poly(&[(0.3, 0.38), (0.45, 0.52), (0.72, 0.18)], false);
        }
        "Outline" => {
            // A line round a patch, its points marked, a click inside.
            let points = [
                (0.15f32, 0.3f32),
                (0.5, 0.1),
                (0.88, 0.35),
                (0.75, 0.85),
                (0.25, 0.8),
            ];
            p.poly(&points, true);
            for q in points {
                p.dot(q);
            }
            p.circle((0.5, 0.5), 0.06);
        }
        "Select All" => {
            p.dashed_rect((0.1, 0.1), (0.9, 0.9));
            for y in [0.3f32, 0.43, 0.57, 0.7] {
                p.line((0.25, y), (0.75, y));
            }
        }
        "Select None" => {
            p.dashed_rect((0.1, 0.1), (0.9, 0.9));
        }
        "Invert" => {
            p.dashed_rect((0.1, 0.1), (0.9, 0.9));
            p.line((0.5, 0.1), (0.5, 0.9));
            for y in [0.3f32, 0.43, 0.57, 0.7] {
                p.line((0.55, y), (0.8, y));
            }
        }
        // ----- the top bar's display switch -----
        "Display Wireframe" => {
            // A cube, every edge, the hidden ones too.
            cube(&p);
            hidden_edges(&p);
        }
        "Display Solid" => {
            // A cube, its faces shaded by lines.
            cube(&p);
            for y in [0.5f32, 0.62, 0.74] {
                p.line((0.22, y), (0.58, y));
            }
        }
        "Display Solid + Edges" => {
            // A cube, shaded, its faces divided.
            cube(&p);
            for y in [0.56f32, 0.7] {
                p.line((0.22, y), (0.58, y));
            }
            p.line((0.4, 0.4), (0.4, 0.92));
        }
        "Shade Flat" => {
            // A sphere of flat facets.
            p.poly(
                &[
                    (0.5, 0.1),
                    (0.85, 0.3),
                    (0.85, 0.7),
                    (0.5, 0.9),
                    (0.15, 0.7),
                    (0.15, 0.3),
                ],
                true,
            );
            p.line((0.15, 0.3), (0.85, 0.7));
            p.line((0.5, 0.1), (0.5, 0.9));
        }
        "Shade Smooth" => {
            // A sphere, a soft highlight.
            p.circle((0.5, 0.5), 0.4);
            p.arc((0.5, 0.5), 0.26, PI * 1.05, PI * 1.45);
        }
        "Shade Matcap" => {
            // A sphere, a bright spot and a rim.
            p.circle((0.5, 0.5), 0.4);
            p.dot((0.38, 0.36));
            p.arc((0.5, 0.5), 0.32, FRAC_PI_2 * 0.1, FRAC_PI_2 * 1.4);
        }
        "X-Ray" => {
            // A cube seen through: its hidden edges dashed, an eye.
            cube(&p);
            hidden_edges(&p);
            p.ellipse((0.66, 0.66), 0.22, 0.12);
            p.dot((0.66, 0.66));
        }
        "Statistics" => {
            // A bar chart.
            p.line((0.1, 0.9), (0.9, 0.9));
            for (x, top) in [(0.25f32, 0.55f32), (0.45, 0.25), (0.65, 0.4), (0.85, 0.15)] {
                p.poly(
                    &[
                        (x - 0.07, 0.9),
                        (x - 0.07, top),
                        (x + 0.05, top),
                        (x + 0.05, 0.9),
                    ],
                    false,
                );
            }
        }
        "Thickness" => {
            // Two walls with a dimension arrow between them.
            p.line((0.15, 0.1), (0.15, 0.9));
            p.line((0.85, 0.1), (0.85, 0.9));
            p.line((0.2, 0.5), (0.8, 0.5));
            p.poly(&[(0.3, 0.42), (0.2, 0.5), (0.3, 0.58)], false);
            p.poly(&[(0.7, 0.42), (0.8, 0.5), (0.7, 0.58)], false);
        }
        "Compare" => {
            // Two outlines, one over the other.
            p.ellipse((0.42, 0.5), 0.32, 0.3);
            p.curve(|t| {
                let a = TAU * t;
                (
                    0.58 + 0.3 * a.cos(),
                    0.5 + 0.34 * a.sin() * (1.0 + 0.15 * (3.0 * a).cos()),
                )
            });
        }
        "Curvature Map" => {
            // A curve, ticks crowding where it bends most.
            p.curve(|t| (0.08 + 0.84 * t, 0.8 - 0.6 * (t * PI).sin().powi(3)));
            for t in [0.2f32, 0.4, 0.47, 0.5, 0.53, 0.6, 0.8] {
                let x = 0.08 + 0.84 * t;
                let y = 0.8 - 0.6 * (t * PI).sin().powi(3);
                p.line((x, y + 0.04), (x, y + 0.12));
            }
        }
        "Triangle Quality" => {
            // A well-shaped triangle beside a needle.
            p.poly(&[(0.08, 0.85), (0.48, 0.85), (0.28, 0.2)], true);
            p.poly(&[(0.55, 0.85), (0.92, 0.85), (0.6, 0.75)], true);
        }
        "Duplicate" => {
            p.poly(&[(0.1, 0.35), (0.6, 0.35), (0.6, 0.9), (0.1, 0.9)], true);
            p.poly(
                &[
                    (0.35, 0.35),
                    (0.35, 0.1),
                    (0.9, 0.1),
                    (0.9, 0.65),
                    (0.6, 0.65),
                ],
                false,
            );
        }
        "Separate Selection" => {
            // A square with one corner pulled away.
            p.poly(&[(0.1, 0.4), (0.4, 0.4), (0.4, 0.1), (0.75, 0.1)], false);
            p.poly(&[(0.75, 0.1), (0.75, 0.9), (0.1, 0.9), (0.1, 0.4)], false);
            p.poly(
                &[(0.12, 0.08), (0.32, 0.08), (0.32, 0.3), (0.12, 0.3)],
                true,
            );
            p.line((0.5, 0.25), (0.5, 0.65));
        }
        "Remove Small Components" => {
            // A large shape; small specks crossed out.
            p.ellipse((0.38, 0.55), 0.3, 0.3);
            for (x, y) in [(0.82f32, 0.2f32), (0.86, 0.75)] {
                p.dot((x, y));
                p.line((x - 0.07, y - 0.07), (x + 0.07, y + 0.07));
                p.line((x - 0.07, y + 0.07), (x + 0.07, y - 0.07));
            }
        }
        "Merge Flat" => {
            // A fan of triangles, their inner edges dashed away.
            p.poly(&[(0.1, 0.8), (0.3, 0.2), (0.7, 0.2), (0.9, 0.8)], true);
            p.dashed((0.1, 0.8), (0.7, 0.2));
            p.dashed((0.3, 0.2), (0.9, 0.8));
        }
        "Split Non-Planar Faces" => {
            // A bent quad, cut along its diagonal.
            p.poly(&[(0.1, 0.7), (0.45, 0.88), (0.9, 0.55), (0.55, 0.12)], true);
            p.line((0.1, 0.7), (0.9, 0.55));
        }
        "Denoise" => {
            // A rough line with specks; a clean line below.
            p.curve(|t| (0.08 + 0.84 * t, 0.3 + 0.06 * (t * 40.0).sin()));
            for x in [0.25f32, 0.55, 0.8] {
                p.dot((x, 0.12));
            }
            p.line((0.08, 0.78), (0.92, 0.78));
            p.line((0.5, 0.45), (0.5, 0.65));
        }
        "Estimate Normals" => {
            // Points on a curve, each with its normal.
            p.curve(|t| (0.08 + 0.84 * t, 0.85 - 0.25 * (t * PI).sin()));
            for t in [0.15f32, 0.5, 0.85] {
                let (x, y) = (0.08 + 0.84 * t, 0.85 - 0.25 * (t * PI).sin());
                let slope = -0.25 * PI * (t * PI).cos() / 0.84;
                let n = (1.0 + slope * slope).sqrt();
                p.dot((x, y));
                p.line((x, y), (x + 0.35 * slope / n, y - 0.35 / n));
            }
        }
        "Remove Outliers" => {
            for (x, y) in [
                (0.15f32, 0.7f32),
                (0.3, 0.62),
                (0.45, 0.7),
                (0.6, 0.6),
                (0.75, 0.68),
            ] {
                p.dot((x, y));
            }
            p.circle((0.8, 0.2), 0.08);
            p.line((0.68, 0.08), (0.92, 0.32));
        }
        "Simplify Points" => {
            for (x, y) in [
                (0.1f32, 0.3f32),
                (0.18, 0.15),
                (0.25, 0.35),
                (0.32, 0.2),
                (0.12, 0.5),
                (0.3, 0.5),
            ] {
                p.dot((x, y));
            }
            p.line((0.42, 0.35), (0.58, 0.35));
            p.poly(&[(0.52, 0.28), (0.58, 0.35), (0.52, 0.42)], false);
            for (x, y) in [(0.72f32, 0.2f32), (0.85, 0.45)] {
                p.dot((x, y));
            }
        }
        "Voxel" => {
            // A curved outline built from steps.
            p.poly(
                &[
                    (0.1, 0.9),
                    (0.1, 0.6),
                    (0.25, 0.6),
                    (0.25, 0.4),
                    (0.4, 0.4),
                    (0.4, 0.25),
                    (0.6, 0.25),
                    (0.6, 0.1),
                    (0.9, 0.1),
                    (0.9, 0.9),
                ],
                true,
            );
        }
        "Alpha Wrap" => {
            // A jagged shape inside a smooth dashed shell.
            p.poly(
                &[
                    (0.3, 0.7),
                    (0.35, 0.35),
                    (0.5, 0.5),
                    (0.62, 0.28),
                    (0.7, 0.7),
                ],
                true,
            );
            for i in 0..12 {
                let a0 = TAU * i as f32 / 12.0;
                let a1 = a0 + TAU / 24.0;
                p.arc((0.5, 0.5), 0.4, a0, a1);
            }
        }
        "Screened Poisson" => {
            // Points, and the closed curve through them.
            for i in 0..6 {
                let a = TAU * i as f32 / 6.0 + 0.3;
                p.dot((0.5 + 0.36 * a.cos(), 0.5 + 0.3 * a.sin()));
            }
            p.ellipse((0.5, 0.5), 0.36, 0.3);
        }
        "Subdivide" => {
            // One triangle split into four.
            p.poly(&[(0.08, 0.88), (0.92, 0.88), (0.5, 0.12)], true);
            p.poly(&[(0.29, 0.5), (0.71, 0.5), (0.5, 0.88)], true);
        }
        "Triangles to Quads" => {
            // Two triangles, their shared edge dashed away.
            p.poly(
                &[(0.12, 0.85), (0.88, 0.85), (0.88, 0.15), (0.12, 0.15)],
                true,
            );
            p.dashed((0.12, 0.85), (0.88, 0.15));
        }
        "Improve Triangles" => {
            // A quad whose diagonal is flipped.
            p.poly(&[(0.5, 0.08), (0.92, 0.5), (0.5, 0.92), (0.08, 0.5)], true);
            p.dashed((0.5, 0.08), (0.5, 0.92));
            p.line((0.08, 0.5), (0.92, 0.5));
        }
        "Decimate" => {
            // Many small triangles on the left, few large on the right.
            p.poly(&[(0.08, 0.85), (0.92, 0.85), (0.5, 0.12)], true);
            p.line((0.29, 0.48), (0.5, 0.85));
            p.line((0.29, 0.48), (0.08, 0.85));
            p.line((0.19, 0.66), (0.4, 0.66));
            p.line((0.19, 0.66), (0.29, 0.85));
            p.line((0.4, 0.66), (0.29, 0.85));
            p.line((0.5, 0.12), (0.5, 0.85));
        }
        "Remesh" => {
            // A quad grid laid over a curved patch.
            for i in 0..4 {
                let t = i as f32 / 3.0;
                p.curve(|s| (0.1 + 0.8 * s, 0.15 + 0.7 * t + 0.08 * (s * PI).sin()));
                p.curve(|s| (0.1 + 0.8 * t, 0.15 + 0.7 * s + 0.08 * (t * PI).sin()));
            }
        }
        "Paths" => {
            // A stroke with arrows along it.
            p.curve(|t| (0.08 + 0.84 * t, 0.6 - 0.25 * (t * PI).sin()));
            for t in [0.3f32, 0.7] {
                let (x, y) = (0.08 + 0.84 * t, 0.6 - 0.25 * (t * PI).sin());
                p.poly(
                    &[(x - 0.07, y - 0.08), (x + 0.03, y), (x - 0.07, y + 0.08)],
                    false,
                );
            }
        }
        "Pole Move" => {
            for tip in [(0.1, 0.18), (0.1, 0.82), (0.91, 0.5)] {
                p.line((0.36, 0.5), tip);
            }
            p.dot((0.36, 0.5));
            p.poly(&[(0.57, 0.33), (0.74, 0.5), (0.57, 0.67)], false);
        }
        "Move Poles" => {
            // A pole (five edges meeting), dragged to a new place.
            for i in 0..5 {
                let a = TAU * i as f32 / 5.0 - PI / 2.0;
                p.line((0.3, 0.55), (0.3 + 0.24 * a.cos(), 0.55 + 0.24 * a.sin()));
            }
            p.dot((0.3, 0.55));
            p.dashed((0.42, 0.45), (0.85, 0.2));
            p.poly(&[(0.73, 0.18), (0.85, 0.2), (0.8, 0.31)], false);
        }
        "Patch Fill" => {
            // A closed loop filled with quads.
            p.ellipse((0.5, 0.5), 0.4, 0.4);
            p.poly(&[(0.3, 0.3), (0.7, 0.3), (0.7, 0.7), (0.3, 0.7)], true);
            for (a, b) in [
                ((0.3, 0.3), (0.22, 0.22)),
                ((0.7, 0.3), (0.78, 0.22)),
                ((0.7, 0.7), (0.78, 0.78)),
                ((0.3, 0.7), (0.22, 0.78)),
            ] {
                p.line(a, b);
            }
        }
        "Measure" => {
            p.line((0.08, 0.6), (0.92, 0.6));
            for i in 0..5 {
                let x = 0.12 + 0.19 * i as f32;
                let h = if i % 2 == 0 { 0.3 } else { 0.42 };
                p.line((x, 0.6), (x, h));
            }
        }
        "Section" => {
            p.poly(
                &[(0.15, 0.25), (0.65, 0.1), (0.65, 0.75), (0.15, 0.9)],
                true,
            );
            p.line((0.4, 0.5), (0.92, 0.5));
            p.poly(&[(0.8, 0.4), (0.92, 0.5), (0.8, 0.6)], false);
        }
        "Insert Loop" => {
            p.ellipse((0.5, 0.15), 0.35, 0.09);
            p.line((0.15, 0.15), (0.15, 0.85));
            p.line((0.85, 0.15), (0.85, 0.85));
            p.ellipse((0.5, 0.85), 0.35, 0.09);
            p.ellipse_thick((0.5, 0.5), 0.35, 0.09);
        }
        "Slide Loop" => {
            // A point moving along its edge: the edge, the point, an arrow.
            p.line((0.1, 0.75), (0.9, 0.25));
            p.dot((0.38, 0.575));
            p.dashed((0.38, 0.575), (0.66, 0.4));
            p.line((0.66, 0.4), (0.54, 0.42));
            p.line((0.66, 0.4), (0.6, 0.5));
        }
        "Relax on Surface" => {
            // A smooth line with its points evened out.
            p.curve(|t| (0.08 + 0.84 * t, 0.6 - 0.25 * (t * PI).sin()));
            for t in [0.0f32, 0.33, 0.66, 1.0] {
                p.ellipse((0.08 + 0.84 * t, 0.6 - 0.25 * (t * PI).sin()), 0.05, 0.05);
            }
        }
        "Transform" => {
            p.line((0.5, 0.08), (0.5, 0.92));
            p.line((0.08, 0.5), (0.92, 0.5));
            for (a, b, c) in [
                ((0.4, 0.18), (0.5, 0.08), (0.6, 0.18)),
                ((0.4, 0.82), (0.5, 0.92), (0.6, 0.82)),
                ((0.18, 0.4), (0.08, 0.5), (0.18, 0.6)),
                ((0.82, 0.4), (0.92, 0.5), (0.82, 0.6)),
            ] {
                p.poly(&[a, b, c], false);
            }
        }
        "Set Origin" => {
            // A box with its origin dot moved to the middle.
            p.dashed_rect((0.1, 0.1), (0.9, 0.9));
            p.dot((0.5, 0.5));
            p.line((0.2, 0.8), (0.42, 0.58));
            p.poly(&[(0.3, 0.58), (0.42, 0.58), (0.42, 0.7)], false);
        }
        "Combine" => {
            p.dashed_rect((0.05, 0.05), (0.95, 0.95));
            p.circle((0.35, 0.38), 0.15);
            p.poly(
                &[(0.5, 0.55), (0.82, 0.55), (0.82, 0.82), (0.5, 0.82)],
                true,
            );
        }
        // ----- MeshForge's own -----
        "View Pie" => {
            // A ring cut into eight choices round a small centre.
            p.circle((0.5, 0.5), 0.44);
            p.circle((0.5, 0.5), 0.12);
            for i in 0..8 {
                let a = TAU * (i as f32 + 0.5) / 8.0;
                let (s, c) = a.sin_cos();
                p.line(
                    (0.5 + 0.12 * c, 0.5 + 0.12 * s),
                    (0.5 + 0.44 * c, 0.5 + 0.44 * s),
                );
            }
        }
        "Perspective" => {
            // A box whose far face is smaller: its sides converge.
            p.poly(
                &[(0.08, 0.38), (0.62, 0.38), (0.62, 0.92), (0.08, 0.92)],
                true,
            );
            p.poly(
                &[(0.5, 0.12), (0.84, 0.12), (0.84, 0.46), (0.5, 0.46)],
                true,
            );
            p.line((0.08, 0.38), (0.5, 0.12));
            p.line((0.62, 0.38), (0.84, 0.12));
            p.line((0.62, 0.92), (0.84, 0.46));
        }
        "Parallel" => {
            // A box whose far face is the same size: its sides stay parallel.
            p.poly(&[(0.08, 0.4), (0.6, 0.4), (0.6, 0.92), (0.08, 0.92)], true);
            p.poly(&[(0.4, 0.08), (0.92, 0.08), (0.92, 0.6), (0.4, 0.6)], true);
            p.line((0.08, 0.4), (0.4, 0.08));
            p.line((0.6, 0.4), (0.92, 0.08));
            p.line((0.6, 0.92), (0.92, 0.6));
        }
        _ => return false,
    }
    true
}

/// Unit-square drawing helper.
struct Pen<'a> {
    painter: &'a Painter,
    rect: Rect,
    stroke: Stroke,
    color: Color32,
}

impl Pen<'_> {
    fn at(&self, (x, y): (f32, f32)) -> Pos2 {
        pos2(
            self.rect.min.x + x * self.rect.width(),
            self.rect.min.y + y * self.rect.height(),
        )
    }

    fn scale(&self, r: f32) -> f32 {
        r * self.rect.width()
    }

    fn line(&self, a: (f32, f32), b: (f32, f32)) {
        self.painter
            .line_segment([self.at(a), self.at(b)], self.stroke);
    }

    fn poly(&self, pts: &[(f32, f32)], closed: bool) {
        let mut v: Vec<Pos2> = pts.iter().map(|p| self.at(*p)).collect();
        if closed && let Some(first) = v.first().copied() {
            v.push(first);
        }
        self.painter.add(egui::Shape::line(v, self.stroke));
    }

    /// A filled point of radius `r` (unit square), as SketchSmith's.
    fn blob(&self, c: (f32, f32), r: f32) {
        self.painter
            .circle_filled(self.at(c), self.scale(r), self.color);
    }

    /// A shaded face with its outline (convex points, unit square), as
    /// SketchSmith's.
    fn face(&self, pts: &[(f32, f32)]) {
        let v: Vec<Pos2> = pts.iter().map(|p| self.at(*p)).collect();
        self.painter.add(egui::Shape::convex_polygon(
            v,
            self.color.gamma_multiply(0.45),
            self.stroke,
        ));
    }

    fn dot(&self, c: (f32, f32)) {
        self.painter
            .circle_filled(self.at(c), self.stroke.width * 1.4, self.color);
    }

    fn square(&self, c: (f32, f32), h: f32) {
        self.poly(
            &[
                (c.0 - h, c.1 - h),
                (c.0 + h, c.1 - h),
                (c.0 + h, c.1 + h),
                (c.0 - h, c.1 + h),
            ],
            true,
        );
    }

    fn circle(&self, c: (f32, f32), r: f32) {
        self.painter
            .circle_stroke(self.at(c), self.scale(r), self.stroke);
    }

    fn arc(&self, c: (f32, f32), r: f32, a0: f32, a1: f32) {
        self.curve(|t| {
            let a = a0 + (a1 - a0) * t;
            (c.0 + r * a.cos(), c.1 + r * a.sin())
        });
    }

    fn ellipse(&self, c: (f32, f32), rx: f32, ry: f32) {
        self.curve(|t| {
            let a = TAU * t;
            (c.0 + rx * a.cos(), c.1 + ry * a.sin())
        });
    }

    fn ellipse_thick(&self, c: (f32, f32), rx: f32, ry: f32) {
        let v: Vec<Pos2> = (0..=32)
            .map(|i| {
                let a = TAU * i as f32 / 32.0;
                self.at((c.0 + rx * a.cos(), c.1 + ry * a.sin()))
            })
            .collect();
        self.painter.add(egui::Shape::line(
            v,
            Stroke::new(self.stroke.width * 1.8, self.color),
        ));
    }

    fn curve(&self, f: impl Fn(f32) -> (f32, f32)) {
        let v: Vec<Pos2> = (0..=24).map(|i| self.at(f(i as f32 / 24.0))).collect();
        self.painter.add(egui::Shape::line(v, self.stroke));
    }

    fn dashed(&self, a: (f32, f32), b: (f32, f32)) {
        self.painter.extend(egui::Shape::dashed_line(
            &[self.at(a), self.at(b)],
            self.stroke,
            self.scale(0.1),
            self.scale(0.07),
        ));
    }

    fn dashed_rect(&self, a: (f32, f32), b: (f32, f32)) {
        let pts = [
            self.at(a),
            self.at((b.0, a.1)),
            self.at(b),
            self.at((a.0, b.1)),
            self.at(a),
        ];
        self.painter.extend(egui::Shape::dashed_line(
            &pts,
            self.stroke,
            self.scale(0.1),
            self.scale(0.07),
        ));
    }
}

/// A 3 × 3 quad grid, the base of the loop icons.
fn grid(p: &Pen<'_>) {
    for v in [0.1f32, 0.37, 0.63, 0.9] {
        p.line((0.1, v), (0.9, v));
        p.line((v, 0.1), (v, 0.9));
    }
}

/// Every icon name (used to choose icon or text label, and by the tests).
pub const NAMES: &[&str] = &[
    "Bounding Box Center",
    "3D Cursor",
    "Individual Origins",
    "Median Point",
    "Active Element",
    "Orbit",
    "Pan",
    "Zoom",
    "Zoom Extents",
    "Undo",
    "Redo",
    "Select Vertices",
    "Select Edges",
    "Select Faces",
    "Select Connected",
    "Mirror",
    "Bridge",
    "Smooth",
    "Dissolve",
    "Measure",
    "Section",
    "Insert Loop",
    "Slide Loop",
    "Pole Move",
    "Relax on Surface",
    "Transform",
    "Combine",
    "Set Origin",
    "Decimate",
    "Delete",
    "Make Face",
    "Divide Edges",
    "Hide",
    "Show",
    "Make Planar Faces",
    "Select by Condition",
    "Inspect",
    "Surface Check",
    "Fuse",
    "Merge",
    "Plane Cut",
    "Separate Shells",
    "Features",
    "Brush",
    "Rotate Edge",
    "Project",
    "Hollow",
    "Thicken Shell",
    "Thicken Walls",
    "Strip from Stroke",
    "Contours",
    "Draw Quads",
    "Grid Strokes",
    "Erase and Fill",
    "Align",
    "Grow",
    "Shrink",
    "Loop Select",
    "Ring Select",
    "Select All",
    "Select None",
    "Invert",
    "Tweak",
    "Select Box",
    "Select Lasso",
    "Select Circle",
    "Outline",
    "Vertex Groups",
    "Display Wireframe",
    "Display Solid",
    "Display Solid + Edges",
    "Shade Flat",
    "Shade Smooth",
    "Shade Matcap",
    "X-Ray",
    "Statistics",
    "Thickness",
    "Compare",
    "Curvature Map",
    "Triangle Quality",
    "Duplicate",
    "Separate Selection",
    "Remove Small Components",
    "Merge Flat",
    "Split Non-Planar Faces",
    "Denoise",
    "Estimate Normals",
    "Remove Outliers",
    "Simplify Points",
    "Voxel",
    "Alpha Wrap",
    "Screened Poisson",
    "Subdivide",
    "Triangles to Quads",
    "Improve Triangles",
    "Remesh",
    "Paths",
    "Move Poles",
    "Patch Fill",
    "View Pie",
    "Perspective",
    "Parallel",
];

/// A cube in a three-quarter view: front square, back square up and right,
/// their visible corners joined.
fn cube(p: &Pen<'_>) {
    p.poly(&[(0.2, 0.35), (0.6, 0.35), (0.6, 0.92), (0.2, 0.92)], true);
    p.poly(
        &[(0.4, 0.12), (0.85, 0.12), (0.85, 0.69), (0.6, 0.92)],
        false,
    );
    p.line((0.2, 0.35), (0.4, 0.12));
    p.line((0.6, 0.35), (0.85, 0.12));
}

/// The cube's three hidden edges, dashed, from its hidden back corner.
fn hidden_edges(p: &Pen<'_>) {
    let corner = (0.4, 0.69);
    p.dashed(corner, (0.4, 0.12));
    p.dashed(corner, (0.85, 0.69));
    p.dashed(corner, (0.2, 0.92));
}

/// A pointer with its tip at `tip`, `size` tall.
fn pointer(p: &Pen<'_>, tip: (f32, f32), size: f32) {
    let at = |x: f32, y: f32| (tip.0 + x * size, tip.1 + y * size);
    p.poly(
        &[
            at(0.0, 0.0),
            at(0.0, 0.75),
            at(0.18, 0.58),
            at(0.3, 0.85),
            at(0.4, 0.8),
            at(0.28, 0.54),
            at(0.52, 0.54),
        ],
        true,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_listed_name_draws_and_others_do_not() {
        let ctx = egui::Context::default();
        let painter = Painter::new(
            ctx,
            egui::LayerId::background(),
            Rect::from_min_size(Pos2::ZERO, egui::vec2(34.0, 34.0)),
        );
        let rect = Rect::from_min_size(Pos2::ZERO, egui::vec2(34.0, 34.0));
        for name in NAMES {
            assert!(paint(&painter, rect, name, Color32::BLACK), "{name}");
        }
        assert!(!paint(&painter, rect, "No Such Tool", Color32::BLACK));
    }
}
