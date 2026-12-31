//! MeshForge — benchmark CSV and comparison | v1.0.0 | Thursday 31 December 2026
use super::{SAMPLES, distance::Stats};
use anyhow::{Context, Result, ensure};
use std::{fs::File, io::Write, path::Path};
pub(super) struct Metrics {
    pub quads: usize,
    pub other: usize,
    pub triangles: usize,
    pub input_edges: usize,
    pub output_edges: usize,
    pub forward: Stats,
    pub reverse: Stats,
    pub seconds: f64,
    pub topology: [[usize; 3]; 3],
    pub remesh_seconds: f64,
    pub refined_peaks: Option<[super::distance::Peak; 2]>,
}
const HEADER: &str = "model,input_triangles,target_quads,actual_quads,error_pct,reduction_pct,input_non_two_edges,output_non_two_edges,input_to_output_max_mm,input_to_output_mean_mm,output_to_input_max_mm,output_to_input_mean_mm,sampled_hausdorff_mm,area_samples_each,extra_max_samples,seed,feature_angle_deg,seconds,non_quad_faces,output_triangles,status,remesh_seconds,input_open,input_over_shared,input_collapsed,edit_open,edit_over_shared,edit_collapsed,merged_open,merged_over_shared,merged_collapsed,forward_lower_mm,forward_upper_mm,forward_input_face,forward_x,forward_y,forward_z,reverse_lower_mm,reverse_upper_mm,reverse_output_face,reverse_x,reverse_y,reverse_z";

fn diagnostics(m: &Metrics) -> Result<String> {
    let mut fields = vec![m.remesh_seconds.to_string()];
    fields.extend(m.topology.iter().flatten().map(usize::to_string));
    for peak in m.refined_peaks.context("missing refined peaks")? {
        let d = peak.hit.distance;
        fields.extend([
            d.to_string(),
            (d + super::TOL).to_string(),
            peak.face.to_string(),
        ]);
        fields.extend(peak.sample.to_array().map(|x| x.to_string()));
    }
    Ok(fields.join(","))
}

pub(super) fn check_columns(m: &Metrics) -> Result<()> {
    ensure!(
        HEADER.split(',').count() == 21 + diagnostics(m)?.split(',').count(),
        "inconsistent diagnostic columns"
    );
    Ok(())
}

pub(super) struct Report {
    file: File,
    baseline: Option<String>,
}
impl Report {
    pub fn new(version: &str) -> Result<Self> {
        let path = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/quad_benchmark/baseline_v0.0.118.csv");
        let baseline = if path.try_exists()? {
            Some(std::fs::read_to_string(path)?)
        } else {
            None
        };
        let output = std::env::var_os("MF_REPORT").context("set MF_REPORT to a new CSV path")?;
        let mut file = File::create_new(output)?;
        writeln!(file, "# {version}\n{HEADER}")?;
        println!(
            "model | target | actual | reduction % | in→out max/mean mm | out→in max/mean mm | status"
        );
        Ok(Self { file, baseline })
    }
    pub fn record(
        &mut self,
        name: &str,
        n: usize,
        t: u64,
        result: Result<Metrics>,
    ) -> Result<bool> {
        let m = match result {
            Ok(m) => m,
            Err(e) => {
                eprintln!("{name} {t}: {e:#}");
                writeln!(
                    self.file,
                    "{name},{n},{t},{}FAIL{}",
                    ",".repeat(17),
                    ",".repeat(HEADER.split(',').count() - 21)
                )?;
                return Ok(false);
            }
        };
        let q = m.quads;
        let err = 100. * q.abs_diff(t as usize) as f64 / t as f64;
        let reduction = 100. * (1. - m.triangles as f64 / n as f64);
        let (a, b, c, d) = (m.forward.max, m.forward.mean, m.reverse.max, m.reverse.mean);
        let status = if err > 5. {
            "FAIL"
        } else if let Some(base) = &self.baseline {
            if worse(base, name, n, t, &m)? {
                "REGRESSION"
            } else {
                "PASS"
            }
        } else {
            "BASELINE"
        };
        println!("{name} | {t} | {q} | {reduction:.2} | {a:.6}/{b:.6} | {c:.6}/{d:.6} | {status}");
        let details = diagnostics(&m)?;
        writeln!(
            self.file,
            "{name},{n},{t},{q},{err},{reduction},{},{},{a},{b},{c},{d},{},{SAMPLES},vertices,0,30,{},{},{},{status},{details}",
            m.input_edges,
            m.output_edges,
            a.max(c),
            m.seconds,
            m.other,
            m.triangles
        )?;
        Ok(matches!(status, "PASS" | "BASELINE"))
    }
}
// Conservative comparison until repeatability tolerances are approved.
fn worse(base: &str, name: &str, n: usize, t: u64, m: &Metrics) -> Result<bool> {
    let key = format!("{name},{n},{t},");
    let mut rows = base.lines().filter(|s| s.starts_with(&key));
    let row = rows.next().context("missing baseline case")?;
    let f: Vec<_> = row.split(',').collect();
    ensure!(
        rows.next().is_none()
            && (f.len() == 21 || f.len() == HEADER.split(',').count())
            && f[20] == "BASELINE"
            && f[13] == SAMPLES.to_string()
            && f[14..17] == ["vertices", "0", "30"],
        "incompatible baseline"
    );
    let mut worse =
        m.output_edges > f[7].parse::<usize>()? || m.triangles > f[19].parse::<usize>()?;
    for (s, x) in
        f[8..12]
            .iter()
            .zip([m.forward.max, m.forward.mean, m.reverse.max, m.reverse.mean])
    {
        let previous = s.parse::<f64>()?;
        ensure!(
            previous.is_finite() && previous >= 0.,
            "bad reference distance"
        );
        worse |= x > previous;
    }
    Ok(worse)
}

#[test]
fn regression_checks_both_directions_and_full_geometry_cost() -> Result<()> {
    let base =
        format!("sample,100,20,20,0,58,0,0,2,1,2,1,2,{SAMPLES},vertices,0,30,1,2,42,BASELINE");
    let mut m = Metrics {
        quads: 20,
        other: 2,
        triangles: 42,
        input_edges: 0,
        output_edges: 0,
        forward: Stats { max: 2., mean: 1. },
        reverse: Stats { max: 2., mean: 1. },
        seconds: 2.,
        topology: [[0; 3]; 3],
        remesh_seconds: 1.,
        refined_peaks: None,
    };
    let check = |x: &Metrics| worse(&base, "sample", 100, 20, x);
    assert!(!check(&m)?);
    m.reverse.mean = 1.1;
    assert!(check(&m)?);
    m.reverse.mean = 1.;
    m.forward.max = 2.1;
    assert!(check(&m)?);
    m.forward.max = 2.;
    m.triangles = 43;
    assert!(check(&m)?);
    m.triangles = 42;
    m.output_edges = 1;
    assert!(check(&m)?);
    assert!(worse(&base, "sample", 100, 21, &m).is_err());
    Ok(())
}
