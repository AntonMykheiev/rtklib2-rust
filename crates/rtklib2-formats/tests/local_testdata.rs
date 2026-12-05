//! Tests of the helpers that find the local test data folder (Q3 of the GUI epic).
//!
//! The helpers are in `tests/common/mod.rs`. The tests give the value of the variable
//! to `local_testdata_dir_from`, so they change no environment variable and race with
//! no other test.

mod common;

use std::ffi::OsString;
use std::panic::catch_unwind;

/// The text of a panic.
fn panic_text(result: std::thread::Result<std::path::PathBuf>) -> String {
    let payload = result.expect_err("the helper must panic");
    if let Some(text) = payload.downcast_ref::<String>() {
        text.clone()
    } else if let Some(text) = payload.downcast_ref::<&str>() {
        (*text).to_string()
    } else {
        String::new()
    }
}

#[test]
fn missing_variable_panics_with_its_name() {
    let text = panic_text(catch_unwind(|| common::local_testdata_dir_from(None)));
    assert!(text.contains("RTKLIB2_LOCAL_TESTDATA"), "{text}");
    assert!(text.contains("Q3"), "{text}");
}

#[test]
fn value_that_is_not_a_folder_panics_with_its_name() {
    let missing = std::env::temp_dir().join("rtklib2-no-such-local-testdata-folder");
    let text = panic_text(catch_unwind(|| {
        common::local_testdata_dir_from(Some(OsString::from(missing)))
    }));
    assert!(text.contains("RTKLIB2_LOCAL_TESTDATA"), "{text}");
    assert!(text.contains("not a folder"), "{text}");
}

#[test]
fn existing_folder_is_returned() {
    let dir = std::env::temp_dir();
    let got = common::local_testdata_dir_from(Some(dir.clone().into_os_string()));
    assert_eq!(got, dir);
}

/// A file in the local folder is ignored by Git (rule "Local data (Q3)": a receiver log
/// is never committed). `git check-ignore -q` exits 0 when the path is ignored.
#[test]
fn local_folder_is_ignored_by_git() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    for path in ["testdata-local/ubx/x.ubx", "testdata-local/reference/x.txt"] {
        let status = std::process::Command::new("git")
            .arg("-C")
            .arg(&root)
            .args(["check-ignore", "-q", path])
            .status()
            .expect("run git");
        assert!(status.success(), "git does not ignore {path}");
    }
}
