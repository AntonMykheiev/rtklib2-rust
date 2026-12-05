//! The full pipeline through the facade crate: read the stored RINEX files, solve every
//! epoch, write a `.pos` file. Only `rtklib2::` paths are used.
//!
//! Sources: the stored C output `testdata/reference/spp_gps_0759.pos` (115 solution
//! lines, line 8 is the legend line). The C call chain is `outsolheads` (`outsolhead`
//! calls it) for the legend and `outsols` with `outpos` for the solution lines
//! (`src/solution.c`), see `crates/rtklib2-formats/tests/pos_reference.rs`.

use rtklib2::pos::{PosHeader, PosWriter};
use rtklib2::rinex::{read_nav_file, read_obs_file};
use rtklib2::spp::{Spp, SppOptions};
use std::path::PathBuf;

/// The path of a file in the folder `testdata/` of the workspace root.
fn testdata(relative: &[&str]) -> PathBuf {
    let mut path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..")
        .join("testdata");
    for part in relative {
        path = path.join(part);
    }
    path
}

/// Number of solution lines of the stored file.
const SOLUTIONS: usize = 115;

/// Index of the legend line (line 8) in the stored file.
const LEGEND_INDEX: usize = 7;

fn run() -> Result<Vec<u8>, Box<dyn std::error::Error>> {
    let obs = read_obs_file(testdata(&["rinex", "07590920.05o"]))?;
    let nav = read_nav_file(testdata(&["rinex", "07590920.05n"]))?;
    let (Some(first), Some(last)) = (obs.epochs.first(), obs.epochs.last()) else {
        return Err("no epoch".into());
    };
    let header = PosHeader {
        program: "rtklib2 test".to_string(),
        inputs: vec![
            "testdata/rinex/07590920.05o".to_string(),
            "testdata/rinex/07590920.05n".to_string(),
        ],
        first_epoch: first.time,
        last_epoch: last.time,
    };
    let mut writer = PosWriter::new(Vec::new(), &header)?;
    let mut spp = Spp::new(SppOptions::default());
    for epoch in &obs.epochs {
        if let Ok(solution) = spp.solve(epoch, &nav) {
            writer.write(&solution)?;
        }
    }
    Ok(writer.into_inner())
}

#[test]
fn the_pipeline_writes_the_solution_lines_and_the_legend_of_the_c_file() {
    let bytes = run().expect("pipeline");
    let stored = std::fs::read(testdata(&["reference", "spp_gps_0759.pos"])).expect("stored file");
    let ours: Vec<&[u8]> = bytes.split_inclusive(|b| *b == b'\n').collect();
    let theirs: Vec<&[u8]> = stored.split_inclusive(|b| *b == b'\n').collect();

    let solution_lines = ours.iter().filter(|line| !line.starts_with(b"%")).count();
    assert_eq!(solution_lines, SOLUTIONS);
    assert_eq!(ours[LEGEND_INDEX], theirs[LEGEND_INDEX]);
}
