# MeshForge — Third-Party Notices
**Version:** 0.0.37
**Date:** Monday 9 November 2026

MeshForge is licensed under GPL-3.0-or-later (see `LICENSE`).

At this version MeshForge incorporates no third-party works. Its geometry methods are implemented from published research; no code from other mesh applications is copied, linked or called. A complete, generated notice for every Rust crate dependency is added for the release.

Since 0.0.37 one data file written by another program is carried: the Blender template below.

## Crates named so far

Rust crates MeshForge depends on for file reading, writing, the file dialog and exact geometry, at the versions locked in `Cargo.lock`. Each is used under its licence, every one compatible with GPL-3.0-or-later.

| Crate | Version | Licence | Used for |
|---|---|---|---|
| `zbus` | 5.19.0 | MIT | The desktop portal's file dialog over D-Bus |
| `serde_json` | 1.0.151 | MIT OR Apache-2.0 | glTF reading and writing |
| `flate2` | 1.1.10 | MIT OR Apache-2.0 | Deflate in 3MF packages |
| `crc32fast` | 1.5.2 | MIT OR Apache-2.0 | Zip checksums in 3MF packages |
| `robust` | 1.2.0 | MIT OR Apache-2.0 | Exact orientation predicates (Shewchuk) for the Inspector's crossing test |
| `num-rational` | 0.4.2 | MIT OR Apache-2.0 | Exact fractions for Resolve Self-Intersections' crossing points |
| `num-bigint` | 0.4.8 | MIT OR Apache-2.0 | Big integers under those fractions |
| `num-integer` | 0.1.47 | MIT OR Apache-2.0 | Integer helpers used by `num-rational` and `num-bigint` |
| `num-traits` | 0.2.19 | MIT OR Apache-2.0 | Number traits used by the above |
| `png` | 0.18.1 | MIT OR Apache-2.0 | Decoding the application icon for the window (0.0.36) |

## Blender template

`crates/forge-io/assets/template.blend` is a file written by Blender 4.0.2 (GPL-2.0-or-later; https://www.blender.org) from its empty start: one scene, one collection, one mesh object. MeshForge writes `.blend` files by swapping the mesh in a copy of it (0.0.37). It holds no artwork, only Blender's file structure and default screens. `crates/forge-io/tests/fixtures/two_objects.blend` is a test file written the same way.

---

*End THIRD_PARTY_NOTICES.md v0.0.37 — Monday 9 November 2026*
