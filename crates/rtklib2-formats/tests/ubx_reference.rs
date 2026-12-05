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

use local_record::{
    LOCAL_FOLDER_PREFIX, LOCAL_RECORD, ZEDF9P_20261205, ZEDF9P_20261205_COUNTS, data_set_files,
    read_local_record,
};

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

/// Rule R4: the block of the data set passes the rules P1 to P11 with the table, it
/// lists the 9 files of section 10 of `testdata/reference/commands.txt`, and each file
/// is in the local folder with the size of its line. The SHA-256 values are checked by
/// the tester, not by a test.
///
/// The existence of each file is checked here, on a line of its own, so the location of
/// a failure names the cause (the helpers of `common` panic on one line for all files).
#[test]
#[ignore = "local data (Q3)"]
fn local_record() {
    quiet_panics();
    let folder = common::local_testdata_dir();
    let record_file = folder.join(LOCAL_RECORD);
    assert!(record_file.is_file(), "R4 the record file exists");
    let record = read_local_record(&record_file, ZEDF9P_20261205, &ZEDF9P_20261205_COUNTS);
    let listed: Vec<String> = record.files().map(|(path, _)| path.to_string()).collect();
    assert!(
        listed == data_set_files(ZEDF9P_20261205),
        "R4 the block lists the files of section 10"
    );
    for (path, size) in record.files() {
        let relative = path.strip_prefix(LOCAL_FOLDER_PREFIX);
        assert!(
            relative.is_some(),
            "R4 the path starts with the local folder"
        );
        let on_disk = folder.join(relative.unwrap_or_default());
        assert!(on_disk.is_file(), "R4 a listed file exists");
        let metadata = std::fs::metadata(on_disk);
        assert!(metadata.is_ok(), "R4 the file has metadata");
        let on_disk_size = metadata.map_or(0, |m| m.len());
        assert!(
            on_disk_size == size,
            "R4 the size of the file is the size of the record"
        );
    }
}
