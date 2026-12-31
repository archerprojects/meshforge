//! MeshForge — E57 point-cloud import | v1.0.0 | Thursday 31 December 2026
//!
//! Flatten valid samples in file order, applying each scan's stored pose.
//! E57 distances are metres. Keep the file frame and Z axis, converting to
//! millimetres after registration and before narrowing to the raw layer.

use crate::{FileError, Opened, RawMesh};
use e57::{CartesianCoordinate, E57Reader, RecordName};
use std::path::Path;

fn damaged(error: e57::Error) -> FileError {
    FileError::Damaged(format!("E57: {error}"))
}

/// Read all position scans into one unmeshed cloud. No reprojection or
/// automatic alignment is inferred for scans without a pose.
pub fn read_e57(path: &Path) -> Result<Opened, FileError> {
    let mut reader = E57Reader::from_file(path).map_err(damaged)?;
    let scans = reader.pointclouds();
    let mut mesh = RawMesh::new(path.file_stem().unwrap_or_default().to_string_lossy());
    let mut dropped = Vec::new();
    if !reader.images().is_empty() {
        dropped.push("images");
    }
    if reader
        .coordinate_metadata()
        .is_some_and(|s| !s.trim().is_empty())
    {
        dropped.push("coordinate reference metadata");
    }
    if scans.len() > 1 {
        dropped.push("separate scan boundaries");
        if scans.iter().any(|s| s.transform.is_none()) {
            dropped.push("missing scan poses");
        }
    }
    let mut skipped = false;
    let mut attributes = false;
    for scan in &scans {
        if scan.records == 0 {
            continue;
        }
        if !scan.has_cartesian() && !scan.has_spherical() {
            skipped = true;
            continue;
        }
        attributes |= scan.prototype.iter().any(|r| {
            !matches!(
                r.name,
                RecordName::CartesianX
                    | RecordName::CartesianY
                    | RecordName::CartesianZ
                    | RecordName::CartesianInvalidState
                    | RecordName::SphericalAzimuth
                    | RecordName::SphericalElevation
                    | RecordName::SphericalRange
                    | RecordName::SphericalInvalidState
            )
        });
        let mut points = reader.pointcloud_simple(scan).map_err(damaged)?;
        points.apply_pose(true);
        points.spherical_to_cartesian(true);
        points.intensity_to_color(false);
        points.normalize_color(false);
        points.normalize_intensity(false);
        for sample in points {
            let CartesianCoordinate::Valid { x, y, z } = sample.map_err(damaged)?.cartesian else {
                skipped = true;
                continue;
            };
            let p = [x, y, z].map(|a| (a * 1000.) as f32);
            if !p.iter().all(|a| a.is_finite()) {
                return Err(FileError::Damaged(
                    "E57 coordinate outside the millimetre range".into(),
                ));
            }
            if mesh.vertex_count() >= u32::MAX as usize {
                return Err(FileError::TooLarge);
            }
            mesh.add_vertex(p);
        }
    }
    if mesh.vertex_count() == 0 {
        return Err(FileError::Damaged(
            "E57 contains no valid point positions".into(),
        ));
    }
    if attributes {
        dropped.push("extra scanner attributes");
    }
    if skipped {
        dropped.push("samples without valid positions");
    }
    Ok(Opened {
        mesh,
        dropped,
        blend: None,
        made_by: None,
        suite: None,
    })
}

#[cfg(test)]
mod tests {
    use crate::{Format, open, write};
    use e57::{
        E57Writer, Quaternion, Record,
        RecordValue::{Double, Integer},
        Transform, Translation,
    };
    use std::fs;

    #[test]
    fn e57_registered_scans_keep_order_duplicates_units_and_ply_positions() {
        let dir = std::env::temp_dir().join(format!(
            "meshforge-e57-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        fs::create_dir(&dir).unwrap();
        let path = dir.join("scans.E57");
        let mut writer = E57Writer::from_file(&path, "file").unwrap();
        {
            let mut scan = writer
                .add_pointcloud(
                    "cartesian",
                    vec![
                        Record::CARTESIAN_X_F64,
                        Record::CARTESIAN_Y_F64,
                        Record::CARTESIAN_Z_F64,
                        Record::CARTESIAN_INVALID_STATE,
                        Record::INTENSITY_U16,
                    ],
                )
                .unwrap();
            scan.set_transform(Some(Transform {
                rotation: Quaternion {
                    w: 0.,
                    x: 0.,
                    y: 0.,
                    z: 1.,
                },
                translation: Translation {
                    x: 1.,
                    y: 2.,
                    z: 3.,
                },
            }));
            for flag in [0, 1, 2, 0] {
                scan.add_point(vec![
                    Double(0.25),
                    Double(0.50),
                    Double(-1.),
                    Integer(flag),
                    Integer(42),
                ])
                .unwrap();
            }
            scan.finalize().unwrap();
        }
        {
            let mut scan = writer
                .add_pointcloud(
                    "spherical",
                    vec![
                        Record::SPHERICAL_RANGE_F64,
                        Record::SPHERICAL_AZIMUTH_F64,
                        Record::SPHERICAL_ELEVATION_F64,
                    ],
                )
                .unwrap();
            scan.set_transform(Some(Transform {
                rotation: Quaternion::default(),
                translation: Translation {
                    x: 0.,
                    y: -1.,
                    z: 2.,
                },
            }));
            scan.add_point(vec![Double(1.5), Double(0.), Double(0.)])
                .unwrap();
            scan.finalize().unwrap();
        }
        writer.finalize().unwrap();
        drop(writer);
        assert_eq!(Format::of(&path), Some(Format::E57));
        assert!(Format::E57.has_unit());
        assert!(!Format::ALL.contains(&Format::E57));
        let opened = open(&path, 25.4).unwrap();
        assert_eq!(
            opened.mesh.positions(),
            &[
                [750., 1500., 2000.],
                [750., 1500., 2000.],
                [1500., -1000., 2000.]
            ]
        );
        assert_eq!(opened.mesh.face_count(), 0);
        assert_eq!(opened.mesh.object_count(), 1);
        assert!(opened.dropped.contains(&"extra scanner attributes"));
        assert!(opened.dropped.contains(&"samples without valid positions"));
        let ply = dir.join("scan.ply");
        write(&ply, Format::Ply, &opened.mesh, 1., None, None).unwrap();
        assert_eq!(
            open(&ply, 1.).unwrap().mesh.positions(),
            opened.mesh.positions()
        );
        let original = fs::read(&path).unwrap();
        assert!(write(&path, Format::E57, &opened.mesh, 1., None, None).is_err());
        assert_eq!(fs::read(&path).unwrap(), original);
        fs::write(&path, &original[..64]).unwrap();
        assert!(open(&path, 1.).is_err());
        fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn e57_empty_file_is_refused() {
        let path = std::env::temp_dir().join(format!(
            "meshforge-empty-{}-{}.e57",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        let mut writer = E57Writer::from_file(&path, "empty").unwrap();
        writer.finalize().unwrap();
        drop(writer);
        assert!(open(&path, 1.).is_err());
        fs::remove_file(path).unwrap();
    }
}
