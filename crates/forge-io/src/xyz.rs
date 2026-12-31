//! MeshForge — XYZ point-cloud import | v1.0.0 | Thursday 31 December 2026
//!
//! One Z-up point per line. Whitespace separates coordinates. Blank lines
//! and comments beginning with # are ignored. Extra numeric fields may
//! hold scanner attributes and are reported as dropped.

use std::io::{BufRead, BufReader};
use std::path::Path;

use crate::{FileError, Opened, RawMesh};

/// Read positions in file order, preserving duplicate samples.
pub fn read_xyz(path: &Path, mm_per_unit: f64) -> Result<Opened, FileError> {
    let name = path.file_stem().unwrap_or_default().to_string_lossy();
    parse(
        BufReader::new(std::fs::File::open(path)?),
        &name,
        mm_per_unit,
    )
}

fn parse(mut input: impl BufRead, name: &str, scale: f64) -> Result<Opened, FileError> {
    if !scale.is_finite() || scale <= 0.0 {
        return Err(FileError::Damaged("invalid XYZ unit scale".into()));
    }
    let mut mesh = RawMesh::new(name);
    let mut line = String::new();
    let mut number = 0usize;
    let mut attributes = false;
    loop {
        line.clear();
        if input.read_line(&mut line)? == 0 {
            break;
        }
        number += 1;
        let row = if number == 1 {
            line.trim_start_matches('\u{feff}')
        } else {
            &line
        };
        let data = row.split_once('#').map_or(row, |(data, _)| data).trim();
        if data.is_empty() {
            continue;
        }
        let bad = || {
            FileError::Damaged(format!(
                "XYZ line {number}: expected finite numeric X Y Z coordinates"
            ))
        };
        let mut fields = data.split_whitespace();
        let mut point = [0.0_f32; 3];
        for axis in &mut point {
            let value = fields
                .next()
                .ok_or_else(bad)?
                .parse::<f64>()
                .map_err(|_| bad())?;
            *axis = (value * scale) as f32;
            if !axis.is_finite() {
                return Err(bad());
            }
        }
        for extra in fields {
            if !extra.parse::<f64>().is_ok_and(f64::is_finite) {
                return Err(FileError::Damaged(format!(
                    "XYZ line {number}: invalid extra field"
                )));
            }
            attributes = true;
        }
        if mesh.vertex_count() >= u32::MAX as usize {
            return Err(FileError::TooLarge);
        }
        mesh.add_vertex(point);
    }
    if mesh.vertex_count() == 0 {
        return Err(FileError::Damaged("XYZ file contains no points".into()));
    }
    Ok(Opened {
        mesh,
        dropped: if attributes {
            vec!["extra XYZ columns"]
        } else {
            Vec::new()
        },
        blend: None,
        made_by: None,
        suite: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scaled_points_keep_order_duplicates_and_no_faces() {
        let src = "\u{feff}# scan\n\n1e-3\t2 -3 255 0 1 # rgb\r\n1e-3 2 -3\n0 1 2";
        let opened = parse(src.as_bytes(), "scan", 1000.).unwrap();
        assert_eq!(
            opened.mesh.positions(),
            &[[1., 2000., -3000.], [1., 2000., -3000.], [0., 1000., 2000.]]
        );
        assert_eq!(opened.mesh.face_count(), 0);
        assert_eq!(opened.dropped, ["extra XYZ columns"]);
    }

    #[test]
    fn rejects_empty_incomplete_and_nonfinite_input() {
        assert!(parse(&b"# empty"[..], "scan", 1.).is_err());
        for row in ["1 2", "a 2 3", "1 NaN 2", "0 0 1e38", "1 2 3 x"] {
            let src = format!("0 0 0\n{row}");
            let Err(err) = parse(src.as_bytes(), "scan", 1000.) else {
                panic!("accepted {row}")
            };
            assert!(err.to_string().contains("line 2"));
        }
    }
}
