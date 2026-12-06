//! Tests of the helpers that find the local test data folder (Q3 of the GUI epic).
//!
//! The helpers are in `tests/common/mod.rs`. The tests give the value of the variable
//! to `local_testdata_dir_from`, so they change no environment variable and race with
//! no other test.
//!
//! It also tests the reader of the local record file (`tests/local_record/mod.rs`).

mod common;
mod local_record;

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

// Tests of the reader of the local record file (`tests/local_record/mod.rs`, task
// RR-29). The texts are made up here: their names, sizes and counts are not the ones of
// a real record, and no test reads `testdata-local/`.

/// A made-up SHA-256 value.
fn made_up_hash() -> String {
    "0123456789abcdef".repeat(4)
}

/// A made-up table of ids with the number of values of each.
const MADE_UP_TABLE: [(&str, usize); 2] = [("A1", 2), ("A2", 1)];

/// The lines joined with LF, with an LF at the end.
fn record_text(lines: &[&str]) -> String {
    let mut text = lines.join("\n");
    text.push('\n');
    text
}

/// A made-up block of the wanted set `w` that meets every rule.
fn good_block(extra: &[&str]) -> Vec<String> {
    let hash = made_up_hash();
    let mut lines = vec![
        "set w".to_string(),
        format!("file p/a 12 {hash}"),
        "count A1 5 6".to_string(),
        "count A2 7".to_string(),
    ];
    lines.extend(extra.iter().map(|line| line.to_string()));
    lines.push("end".to_string());
    lines
}

fn join_owned(lines: &[String]) -> String {
    let refs: Vec<&str> = lines.iter().map(String::as_str).collect();
    record_text(&refs)
}

/// The error of a text that must not parse, for the set `w` and the made-up table.
fn record_error(text: &str) -> String {
    local_record::parse_local_record(text, "w", &MADE_UP_TABLE)
        .err()
        .expect("the text must give an error")
}

/// The text of a panic of any result (`panic_text` is the one owner of the downcasts).
fn any_panic_text<T>(result: std::thread::Result<T>) -> String {
    panic_text(result.map(|_| std::path::PathBuf::new()))
}

/// A path in the temp folder for a made-up record file. The name holds the process id,
/// so two runs on one machine never use the same file.
fn temp_record_path(name: &str) -> std::path::PathBuf {
    std::env::temp_dir().join(format!("rtklib2-made-up-{name}-{}.txt", std::process::id()))
}

/// Rule R1: a text with comment lines and a block of another set before and after the
/// wanted block gives the values of the wanted block. A comment may hold anything that
/// is printable (rule P3), and the ids of another block are not checked (rule P11).
#[test]
fn record_reader_gives_the_values_of_the_wanted_block() {
    let hash = made_up_hash();
    let before = format!("file zz/b 3 {hash}");
    let wanted = format!("file p/b 14 {hash}");
    let first = format!("file p/a 12 {hash}");
    let after = format!("file q/a 1 {hash}");
    let text = record_text(&[
        "#  a comment   with many   blanks",
        "set before",
        &before,
        "count Z9 1",
        "end",
        "set w",
        &first,
        &wanted,
        "# a comment inside a block",
        "count A2 7",
        "count A1 5 6",
        "end",
        "set after",
        &after,
        "end",
    ]);
    let record =
        local_record::parse_local_record(&text, "w", &MADE_UP_TABLE).expect("the text is valid");
    assert_eq!(record.count("A1"), &[5, 6]);
    assert_eq!(record.count("A2"), &[7]);
    assert_eq!(record.file_size("p/a"), 12);
    assert_eq!(record.file_size("p/b"), 14);
    // The values of another block are not in the record.
    let other = any_panic_text(catch_unwind(|| record.count("Z9").len()));
    assert!(other.contains("Z9"), "{other}");
    let files: Vec<(&str, u64)> = record.files().collect();
    assert_eq!(files, vec![("p/a", 12), ("p/b", 14)]);
}

/// Rule R1: the values of a count may be as large as `u64`.
#[test]
fn record_reader_accepts_the_largest_u64() {
    let text = record_text(&[
        "set w",
        "count A1 18446744073709551615 0",
        "count A2 1",
        "end",
    ]);
    let record =
        local_record::parse_local_record(&text, "w", &MADE_UP_TABLE).expect("the text is valid");
    assert_eq!(record.count("A1"), &[u64::MAX, 0]);
}

/// Rule P1: bytes, final LF, no empty line.
#[test]
fn record_reader_p1_bytes_and_lines() {
    for text in [
        "set w\r\nend\n".to_string(),
        "set w\n\nend\n".to_string(),
        "\nset w\nend\n".to_string(),
        "set w\nend".to_string(),
        String::new(),
        "set w\n\u{e9}\nend\n".to_string(),
    ] {
        assert!(record_error(&text).starts_with("P1 line "), "{text:?}");
    }
    assert!(record_error("set w\nend").contains("line 2"));
}

/// Rule P2: one blank between fields, none at the start or the end.
#[test]
fn record_reader_p2_blanks() {
    for text in ["set  w\nend\n", "set w \nend\n", " set w\nend\n"] {
        assert!(record_error(text).starts_with("P2 line 1"), "{text:?}");
    }
}

/// Rule P4: the first field.
#[test]
fn record_reader_p4_first_field() {
    assert!(record_error("bogus w\nend\n").starts_with("P4 line 1"));
    assert!(record_error("Set w\nend\n").starts_with("P4 line 1"));
}

/// Rule P5: the blocks.
#[test]
fn record_reader_p5_blocks() {
    let hash = made_up_hash();
    let file = format!("file p/a 12 {hash}");
    for text in [
        // a set inside a block
        record_text(&["set w", "set v", "end"]),
        // an end outside a block
        record_text(&["end"]),
        record_text(&["set v", "end", "end"]),
        // a file or count line outside a block
        record_text(&[&file, "set w", "end"]),
        record_text(&["set v", "end", &file]),
        record_text(&["count A2 1", "set w", "end"]),
        // a text that ends inside a block
        record_text(&["set w", &file]),
        record_text(&["set w"]),
        // a wrong number of fields of set and end
        record_text(&["set", "end"]),
        record_text(&["set w x", "end"]),
        record_text(&["set w", "end x"]),
    ] {
        assert!(record_error(&text).starts_with("P5 line "), "{text}");
    }
    assert!(record_error(&record_text(&["set w", &file])).contains("no end"));
}

/// Rule P6: a set name once.
#[test]
fn record_reader_p6_set_name_once() {
    let mut lines = vec!["set v".to_string(), "end".to_string()];
    lines.extend(good_block(&[]));
    lines.push("set v".to_string());
    lines.push("end".to_string());
    // The second `set v` is line 8: 2 lines, then the 5 lines of the good block.
    assert!(record_error(&join_owned(&lines)).starts_with("P6 line 8"));
}

/// Rule P7: the `file` line.
#[test]
fn record_reader_p7_file_line() {
    let hash = made_up_hash();
    let upper = hash.to_uppercase();
    let short = &hash[1..];
    let long = format!("{hash}0");
    for file in [
        // 3 fields and 5 fields
        "file p/a 12".to_string(),
        format!("file p/a 12 {hash} x"),
        // a size with a sign, a size that is not a number, a size that is too large
        format!("file p/a +12 {hash}"),
        format!("file p/a -12 {hash}"),
        format!("file p/a 1x {hash}"),
        format!("file p/a 18446744073709551616 {hash}"),
        // a hash with upper case, too short, too long, not hex
        format!("file p/a 12 {upper}"),
        format!("file p/a 12 {short}"),
        format!("file p/a 12 {long}"),
        format!("file p/a 12 {}", "g".repeat(64)),
    ] {
        let text = record_text(&["set w", &file, "end"]);
        assert!(record_error(&text).starts_with("P7 line 2"), "{file}");
    }
}

/// Rule P8: the paths of a block rise strictly in byte order. A block of another set
/// is checked too.
#[test]
fn record_reader_p8_paths_rise() {
    let hash = made_up_hash();
    let a = format!("file p/b 1 {hash}");
    let b = format!("file p/a 1 {hash}");
    let c = format!("file P/z 1 {hash}");
    for lines in [
        vec!["set w", &a, &a, "end"],
        vec!["set w", &a, &b, "end"],
        // an upper case letter is before a lower case one in byte order
        vec!["set w", &b, &c, "end"],
        vec!["set v", &a, &b, "end", "set w", "end"],
    ] {
        let text = record_text(&lines);
        assert!(record_error(&text).starts_with("P8 line 3"), "{text}");
    }
}

/// Rule P9: the `count` line.
#[test]
fn record_reader_p9_count_line() {
    for count in [
        "count A1",
        "count A1 +5 6",
        "count A1 5 x",
        "count A1 18446744073709551616 6",
    ] {
        let text = record_text(&["set w", count, "end"]);
        assert!(record_error(&text).starts_with("P9 line 2"), "{count}");
    }
}

/// Rule P10: the text has a block of the wanted set.
#[test]
fn record_reader_p10_wanted_set() {
    assert!(record_error(&record_text(&["set v", "end"])).starts_with("P10"));
    assert!(record_error("# only a comment\n").starts_with("P10"));
}

/// Rule P11: each id of the table once, with its number of values, and no other id.
#[test]
fn record_reader_p11_table() {
    let missing = record_text(&["set w", "count A1 5 6", "end"]);
    assert!(record_error(&missing).starts_with("P11 line 3"));
    assert!(record_error(&missing).contains("A2"));
    let twice = record_text(&["set w", "count A1 5 6", "count A1 5 6", "count A2 7", "end"]);
    assert!(record_error(&twice).starts_with("P11 line 3"));
    for wrong in ["count A1 5", "count A1 5 6 7", "count A2 7 8"] {
        let text = record_text(&["set w", wrong, "count A2 7", "end"]);
        assert!(record_error(&text).starts_with("P11 line 2"), "{wrong}");
    }
    let other = record_text(&["set w", "count A1 5 6", "count A2 7", "count A3 1", "end"]);
    assert!(record_error(&other).starts_with("P11 line 4"));
}

/// The error texts never hold the text of a line (they name a rule and a line number).
#[test]
fn record_reader_error_texts_hold_no_line_text() {
    let secret = "count A1 41 42 43 44";
    let text = record_text(&["set w", secret, "count A2 7", "end"]);
    let error = record_error(&text);
    assert!(error.starts_with("P11 line 2"));
    for part in ["41", "42", "43", "44"] {
        assert!(!error.contains(part), "{error}");
    }
}

/// Rule R3: a missing id or path panics, and the panic text names it.
#[test]
fn record_reader_missing_id_and_path_panic_with_their_names() {
    let text = join_owned(&good_block(&[]));
    let record =
        local_record::parse_local_record(&text, "w", &MADE_UP_TABLE).expect("the text is valid");
    let id = any_panic_text(catch_unwind(|| record.count("N99").len()));
    assert!(id.contains("N99"), "{id}");
    let path = any_panic_text(catch_unwind(|| record.file_size("no/such/file")));
    assert!(path.contains("no/such/file"), "{path}");
}

/// `read_local_record` panics with the path, the set and the error text.
#[test]
fn record_reader_read_panics_with_path_set_and_rule() {
    let path = temp_record_path("rule-p2");
    std::fs::write(&path, "set  w\nend\n").expect("write a temp file");
    let result = catch_unwind(|| {
        local_record::read_local_record(&path, "w", &MADE_UP_TABLE)
            .count("A1")
            .len()
    });
    std::fs::remove_file(&path).expect("remove the temp file");
    let text = any_panic_text(result);
    assert!(text.contains("rtklib2-made-up-rule-p2-"), "{text}");
    assert!(text.contains("set w"), "{text}");
    assert!(text.contains("P2 line 1"), "{text}");
}

/// Each rule id that a parse can give reaches the panic text of `read_local_record`.
/// (The rule P3 is no error: a comment is skipped.)
#[test]
fn record_reader_read_names_each_rule_in_its_panic_text() {
    let cases = [
        ("P1", "set w\r\nend\n"),
        ("P2", "set  w\nend\n"),
        ("P4", "bogus w\n"),
        ("P5", "end\n"),
        ("P6", "set v\nend\nset v\nend\n"),
        ("P7", "set w\nfile p/a 12\nend\n"),
        ("P8", "set v\nfile p/b 1 HASH\nfile p/a 1 HASH\nend\n"),
        ("P9", "set w\ncount A1\nend\n"),
        ("P10", "set v\nend\n"),
        ("P11", "set w\nend\n"),
    ];
    let hash = made_up_hash();
    for (rule, text) in cases {
        let text = text.replace("HASH", &hash);
        let path = temp_record_path(&format!("each-{rule}"));
        std::fs::write(&path, text).expect("write a temp file");
        let result = catch_unwind(|| {
            local_record::read_local_record(&path, "w", &MADE_UP_TABLE)
                .count("A1")
                .len()
        });
        std::fs::remove_file(&path).expect("remove the temp file");
        let panic = any_panic_text(result);
        assert!(panic.contains(&format!("{rule} ")), "{rule}: {panic}");
    }
}

/// A record file that is not ASCII (not even UTF-8) panics with P1 and the path, and
/// the panic text holds none of its bytes.
#[test]
fn record_reader_read_panics_with_p1_for_bytes_that_are_not_utf8() {
    let path = temp_record_path("not-utf8");
    std::fs::write(&path, b"set w\n\xff\xfe\nend\n").expect("write a temp file");
    let result = catch_unwind(|| {
        local_record::read_local_record(&path, "w", &MADE_UP_TABLE)
            .count("A1")
            .len()
    });
    std::fs::remove_file(&path).expect("remove the temp file");
    let text = any_panic_text(result);
    assert!(text.contains("rtklib2-made-up-not-utf8-"), "{text}");
    assert!(text.contains("P1 the bytes are not ASCII"), "{text}");
    // A lossy copy of the bytes or the `Debug` text of the `FromUtf8Error` would show
    // them (N6 of the review of RR-29, stage 1).
    assert!(!text.contains('\u{fffd}'), "{text}");
    assert!(!text.contains("bytes: ["), "{text}");
}

/// The files of a data set: 12 paths from the repository root, named from the set name,
/// in strictly rising byte order (rule P8), as section 10 of
/// `testdata/reference/commands.txt` lists them.
#[test]
fn record_reader_data_set_files_are_twelve_paths_in_byte_order() {
    let files = local_record::data_set_files("s1");
    assert_eq!(
        files,
        [
            "testdata-local/reference/s1.gnav",
            "testdata-local/reference/s1.nav",
            "testdata-local/reference/s1.obs",
            "testdata-local/reference/s1_304.nav",
            "testdata-local/reference/s1_304.obs",
            "testdata-local/reference/s1_304_spp_all.pos",
            "testdata-local/reference/s1_304_spp_gre.pos",
            "testdata-local/reference/s1_305.nav",
            "testdata-local/reference/s1_305nav_spp_all.pos",
            "testdata-local/reference/s1_305nav_spp_gre.pos",
            "testdata-local/reference/s1_spp_gps.pos",
            "testdata-local/ubx/s1.ubx",
        ]
    );
    assert!(
        files
            .windows(2)
            .all(|pair| pair[0].as_bytes() < pair[1].as_bytes())
    );
    assert!(
        files
            .iter()
            .all(|path| path.starts_with(local_record::LOCAL_FOLDER_PREFIX))
    );
}

/// The table of the data set `zedf9p_20261205` has the 19 ids with the number of
/// values of RR-26 comment 19211, NB2, and of RR-77 (a table of the record, not a number
/// of a file).
#[test]
fn record_reader_table_of_the_first_data_set() {
    assert_eq!(local_record::ZEDF9P_20261205, "zedf9p_20261205");
    assert_eq!(local_record::LOCAL_RECORD, "reference/local-record.txt");
    let table = local_record::ZEDF9P_20261205_COUNTS;
    for (index, (id, _)) in table.iter().enumerate() {
        assert_eq!(*id, format!("N{:02}", index + 1));
    }
    let sizes: Vec<usize> = table.iter().map(|(_, n)| *n).collect();
    assert_eq!(
        sizes,
        [2, 7, 7, 1, 7, 2, 2, 7, 2, 9, 5, 5, 7, 7, 7, 3, 7, 7, 7]
    );
}

/// The named path helpers of a data set give the file names of section 10 of
/// `testdata/reference/commands.txt` (the variables `F`, `P3`, `P4`, `P5`, `P7` and `P8`
/// and the log `testdata-local/ubx/<name>.ubx` of its script), written here by hand for the made-up
/// set `s1`.
#[test]
fn record_reader_path_helpers_name_the_files_of_section_10() {
    assert_eq!(local_record::ubx_log_relative("s1"), "ubx/s1.ubx");
    assert_eq!(
        local_record::rinex2_gnav_relative("s1"),
        "reference/s1.gnav"
    );
    assert_eq!(local_record::rinex2_nav_relative("s1"), "reference/s1.nav");
    assert_eq!(local_record::rinex2_obs_relative("s1"), "reference/s1.obs");
    assert_eq!(
        local_record::rinex3_nav_relative("s1"),
        "reference/s1_304.nav"
    );
    assert_eq!(
        local_record::rinex3_obs_relative("s1"),
        "reference/s1_304.obs"
    );
    assert_eq!(
        local_record::spp_all_pos_relative("s1"),
        "reference/s1_304_spp_all.pos"
    );
    assert_eq!(
        local_record::spp_gre_pos_relative("s1"),
        "reference/s1_304_spp_gre.pos"
    );
    assert_eq!(
        local_record::spp_gps_pos_relative("s1"),
        "reference/s1_spp_gps.pos"
    );
    assert_eq!(
        local_record::rinex305_nav_relative("s1"),
        "reference/s1_305.nav"
    );
    assert_eq!(
        local_record::spp_gre_305nav_pos_relative("s1"),
        "reference/s1_305nav_spp_gre.pos"
    );
    assert_eq!(
        local_record::spp_all_305nav_pos_relative("s1"),
        "reference/s1_305nav_spp_all.pos"
    );
}

/// `local_file` gives the path of an existing file, and panics with a fixed text for a
/// missing file. The text holds neither the folder nor the file name.
#[test]
fn record_reader_local_file_checks_that_the_file_exists() {
    let folder = std::env::temp_dir();
    let name = format!("rtklib2-made-up-local-file-{}.txt", std::process::id());
    std::fs::write(folder.join(&name), b"made up\n").expect("write a temp file");
    let found = catch_unwind(|| local_record::local_file(&folder, &name));
    std::fs::remove_file(folder.join(&name)).expect("remove the temp file");
    assert_eq!(found.expect("the file exists"), folder.join(&name));

    let missing = format!("rtklib2-made-up-missing-{}.txt", std::process::id());
    let text = panic_text(catch_unwind(|| local_record::local_file(&folder, &missing)));
    assert!(text.contains("does not exist"), "{text}");
    assert!(!text.contains(&missing), "{text}");
    assert!(!text.contains(&*folder.to_string_lossy()), "{text}");
}
