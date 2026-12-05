//! Local tests that check the UBX decoders against the C output made from the local
//! receiver log (Q3, task RR-29). Every test here is ignored and starts with `local_`:
//! it runs only with `--ignored` and the variable `RTKLIB2_LOCAL_TESTDATA`.
//!
//! These tests stay silent about data. A failing test writes only the location of the
//! failed check (see `quiet_panics`), so no value of the local files reaches the
//! output. They compare with `assert!` and a rule id, never with a macro that shows
//! both values.

mod common;
mod local_record;

use local_record::{LOCAL_RECORD, ZEDF9P_20261205, ZEDF9P_20261205_COUNTS, read_local_record};

/// The folder name that every path of the record starts with.
const LOCAL_FOLDER_PREFIX: &str = "testdata-local/";

/// Sets a panic hook that writes only the location of the panic. So no text of an
/// `assert!` and no value of a panic of a slice or of a parser reaches the output.
fn quiet_panics() {
    std::panic::set_hook(Box::new(|info| {
        let (file, line) = info
            .location()
            .map_or(("unknown", 0), |at| (at.file(), at.line()));
        eprintln!("local test failed at {file}:{line}");
    }));
}

/// Rule R4: the block of the data set passes the rules P1 to P11 with the table, and
/// each file of the block is in the local folder with the size of its line. The
/// SHA-256 values are checked by the tester, not by a test.
#[test]
#[ignore = "local data (Q3)"]
fn local_record() {
    quiet_panics();
    let record = read_local_record(
        &common::local_testdata(LOCAL_RECORD),
        ZEDF9P_20261205,
        &ZEDF9P_20261205_COUNTS,
    );
    let mut files = 0usize;
    for (path, size) in record.files() {
        files += 1;
        let relative = path.strip_prefix(LOCAL_FOLDER_PREFIX);
        assert!(relative.is_some(), "the path starts with the local folder");
        let relative = relative.unwrap_or_default();
        let on_disk = common::local_testdata(relative);
        let metadata = std::fs::metadata(on_disk);
        assert!(metadata.is_ok(), "the file has metadata");
        let on_disk_size = metadata.map_or(0, |m| m.len());
        assert!(
            on_disk_size == size,
            "the size of the file is the size of the record"
        );
    }
    assert!(files > 0, "the block has files");
}
