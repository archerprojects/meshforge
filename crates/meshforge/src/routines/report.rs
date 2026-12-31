//! MeshForge — batch repair reports (M17) | v1.0.0 | Thursday 31 December 2026
use anyhow::{Context, Result};
use forge_io::Opened;
use forge_repair::inspect::{self, Kind, Values};
use std::{
    fs::File,
    io::{self, Write},
    path::Path,
};

#[derive(Default)]
pub(super) struct Log {
    pub changes: Vec<String>,
    before: Vec<(Kind, usize)>,
    omitted: Vec<&'static str>,
}

impl Log {
    pub fn start(&mut self, input: &Opened) {
        self.omitted.clone_from(&input.dropped);
        let report = inspect::inspect(&input.mesh, &Values::default());
        self.before = Kind::ALL
            .into_iter()
            .filter(|k| {
                !matches!(
                    k,
                    Kind::DoubledSurface | Kind::ThickWalls | Kind::NotHollowed
                )
            })
            .map(|k| (k, report.count(k).0))
            .collect();
    }
}

// Reserve a fresh name before starting work. A retry must keep the first
// report even when the output mesh already exists.
fn reserve(output: &Path) -> Result<File> {
    for index in 0u64.. {
        let mut name = output.as_os_str().to_owned();
        if index == 0 {
            name.push(".report.txt");
        } else {
            name.push(format!(".report-{index}.txt"));
        }
        match File::create_new(&name) {
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            file => {
                return file.with_context(|| format!("Creating {}", Path::new(&name).display()));
            }
        }
    }
    unreachable!()
}

pub(super) fn record(
    name: &str,
    source: &Path,
    output: &Path,
    run: impl FnOnce(&mut Log) -> Result<()>,
) -> Result<()> {
    let mut file = reserve(output)?;
    let mut log = Log::default();
    let mut text = format!(
        "MeshForge batch repair\nRoutine  {name}\nInput    {}\nTarget   {}\n",
        source.display(),
        output.display()
    );
    let result=run(&mut log).and_then(|()|{
        // Inspect the actual export, including any triangulation or rounding.
        let saved=forge_io::open(output,1.).context("Output saved but could not be reopened for inspection")?;
        let v=Values::default();
        let after=inspect::inspect(&saved.mesh,&v);
        text.push_str("Status   Saved and reopened\n\nRepairs that changed geometry\n");
        if log.changes.is_empty(){ text.push_str("No changes needed by this routine\n"); }
        for change in &log.changes {text.push_str(&format!("{change}\n"));}
        text.push_str(&format!("\nWhole-file Inspector fault groups\nSmall components {}%, needle ratio {}, non-flat {}°, thin faces {} mm\n",v.small_percent,v.needle_ratio,v.non_flat_degrees,v.min_thickness));
        text.push_str("Fault                     Before  Remaining\n");
        for &(kind,before) in &log.before {
            let remaining=after.count(kind).0;
            text.push_str(&format!("{:<25} {before:>6} {remaining:>10}\n",kind.name()));
        }
        Ok(())
    });
    if let Err(error) = &result {
        text.push_str(&format!(
            "Status   Failed\nError    {error:#}\nRemaining faults unavailable\n"
        ));
    }
    if !log.omitted.is_empty() {
        text.push_str(&format!("Import omitted {}\n", log.omitted.join(", ")));
    }
    file.write_all(text.as_bytes())
        .and_then(|_| file.sync_all())
        .context("Writing batch report")?;
    result
}
