//! Local tests that check the UBX decoders against the C output made from the local
//! receiver log (Q3, task RR-29). Every test here is ignored and starts with `local_`:
//! it runs only with `--ignored` and the variable `RTKLIB2_LOCAL_TESTDATA`.
//!
//! These tests stay silent about data. A failing test writes only the location of the
//! failed check (see `quiet_panics`), so no value of the local files reaches the
//! output. They compare with `assert!` and a rule id, never with a macro that shows
//! both values.

mod common;
mod convbin;
mod local_record;

use local_record::{
    LOCAL_FOLDER_PREFIX, LOCAL_RECORD, ZEDF9P_20261205, ZEDF9P_20261205_COUNTS, data_set_files,
    local_file, read_local_record, rinex2_obs_relative, ubx_log_relative,
};
use rtklib2_core::time::Time;

/// The factor of the number rule for a printed value: `|x - p| <= 0.51 u`, where `u` is
/// the size of the last printed digit (D12 of the record of RR-29, comment 19248; the
/// rule of RR-13 comment 19146 for formats). 0.5 is the rounding of the print; 0.01 is
/// the margin for the few ulp between the Rust and the C value.
const PRINT_BOUND_FACTOR: f64 = 0.51;

/// Size of the last digit of an observation value: `%14.3f` (`src/rinex.c:2363`).
const OBS_UNIT: f64 = 0.001;

/// Size of the last digit of the epoch second: `%010.7f` (`src/rinex.c:2513`).
const EPOCH_SECOND_UNIT: f64 = 1e-7;

/// The modulus of the printed value: `fmod(obs,1e9)` (`src/rinex.c:2363`).
const OBS_MODULUS: f64 = 1e9;

/// A count of the log as the `u64` of the record.
fn as_record_count(number: usize) -> u64 {
    u64::try_from(number).unwrap_or(u64::MAX)
}

/// The number of satellites of each system, in the order of the record counts (G R E S J
/// C I).
fn counts_per_system(satellites: impl Iterator<Item = rtklib2_core::sat::Satellite>) -> [u64; 7] {
    let mut counts = [0; 7];
    for satellite in satellites {
        let position = convbin::RECORD_SYSTEM_ORDER
            .iter()
            .position(|system| *system == satellite.system());
        if let Some(position) = position {
            counts[position] += 1;
        }
    }
    counts
}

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
/// The existence of each file is checked by `local_file`, which is `#[track_caller]`, so
/// the location of a failure names the line of the call.
#[test]
#[ignore = "local data (Q3)"]
fn local_record() {
    quiet_panics();
    let folder = common::local_testdata_dir();
    let record_file = local_file(&folder, LOCAL_RECORD);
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
        let on_disk = local_file(&folder, relative.unwrap_or_default());
        let metadata = std::fs::metadata(on_disk);
        assert!(metadata.is_ok(), "R4 the file has metadata");
        let on_disk_size = metadata.map_or(0, |m| m.len());
        assert!(
            on_disk_size == size,
            "R4 the size of the file is the size of the record"
        );
    }
}

/// Rules O0 to O5 (RR-29, comment 19249): the observations that the RAWX decoder gives,
/// after the rules that convbin applies (`convbin::written_epochs`), against the 2.11
/// observation file of run 1 and against the record. The counts come from the record
/// (`count`), never from this test.
#[test]
#[ignore = "local data (Q3)"]
fn local_observations() {
    quiet_panics();
    let folder = common::local_testdata_dir();
    let record_file = local_file(&folder, LOCAL_RECORD);
    let record = read_local_record(&record_file, ZEDF9P_20261205, &ZEDF9P_20261205_COUNTS);
    let log_file = local_file(&folder, &ubx_log_relative(ZEDF9P_20261205));
    let obs_file = local_file(&folder, &rinex2_obs_relative(ZEDF9P_20261205));
    let log_bytes = std::fs::read(log_file);
    assert!(log_bytes.is_ok(), "O0 the log can be read");
    let log = convbin::decode_ubx_log(&log_bytes.unwrap_or_default());
    let obs = convbin::read_obs_211(&obs_file);
    let (written, shared) = convbin::written_epochs(&log.epochs, &obs.types);

    // O0 premises.
    assert!(
        log.epochs
            .iter()
            .all(|epoch| epoch.satellites.len() <= convbin::MAXOBS),
        "O0 an epoch has more than MAXOBS satellites (K2)"
    );
    assert!(shared == 0, "O0 a slot has two signals (K1)");

    // O1 the number of types and of epochs.
    assert!(
        as_record_count(obs.types.len()) == record.count("N04")[0],
        "O1 the number of types"
    );
    assert!(
        as_record_count(obs.epochs.len()) == record.count("N01")[0],
        "O1 the number of epochs of the file"
    );
    assert!(
        as_record_count(written.len()) == record.count("N01")[0],
        "O1 the number of written epochs"
    );

    // O2 the satellites per system, G R E S, and none of J C I.
    let in_file = counts_per_system(
        obs.epochs
            .iter()
            .flat_map(|epoch| epoch.satellites.iter().copied()),
    );
    let in_written = counts_per_system(
        written
            .iter()
            .flat_map(|epoch| epoch.satellites.iter().map(|sat| sat.satellite)),
    );
    let by_system = record.count("N02");
    assert!(in_file[..4] == by_system[..4], "O2 G R E S in the file");
    assert!(in_file[4..] == [0, 0, 0], "O2 J C I in the file");
    assert!(
        in_written[..4] == by_system[..4],
        "O2 G R E S in the written epochs"
    );
    assert!(
        in_written[4..] == [0, 0, 0],
        "O2 J C I in the written epochs"
    );

    for (written_epoch, epoch_text) in written.iter().zip(&obs.epochs) {
        // O3 the same satellites in the same order, and the time.
        let same_satellites = written_epoch
            .satellites
            .iter()
            .map(|sat| sat.satellite)
            .eq(epoch_text.satellites.iter().copied());
        assert!(same_satellites, "O3 the satellites and their order");
        let text_time = Time::from_calendar(epoch_text.calendar);
        assert!(text_time.is_ok(), "O3 the time of the file is a time");
        let time_difference = written_epoch.time - text_time.unwrap_or(written_epoch.time);
        assert!(
            time_difference.abs() <= PRINT_BOUND_FACTOR * EPOCH_SECOND_UNIT,
            "O3 the epoch time"
        );

        for (sat, fields) in written_epoch.satellites.iter().zip(&epoch_text.fields) {
            let codes = convbin::slot_codes(&sat.slots);
            for (rinex_type, field) in obs.types.iter().zip(fields) {
                // O4 the value of the field.
                let kind = rinex_type.bytes().next().unwrap_or(b'?');
                assert!(
                    matches!(kind, b'C' | b'P' | b'L' | b'D' | b'S'),
                    "O4 the type has a known kind"
                );
                let slot = convbin::rinex2_slot(
                    convbin::RINEX_VERSION,
                    sat.satellite.system(),
                    &codes,
                    rinex_type,
                );
                let signal = slot.and_then(|index| sat.slots[index].as_ref());
                let value = signal
                    .and_then(|signal| match kind {
                        b'L' => signal.phase,
                        b'D' => signal.doppler,
                        b'S' => signal.snr,
                        _ => signal.pseudorange,
                    })
                    .filter(|value| *value != 0.0);
                assert!(
                    value.is_some() == field.value.is_some(),
                    "O4 the field is blank exactly when there is no value"
                );
                if let (Some(value), Some(printed)) = (value, field.value) {
                    assert!(
                        (value % OBS_MODULUS - printed).abs() <= PRINT_BOUND_FACTOR * OBS_UNIT,
                        "O4 the value of the field"
                    );
                }

                // O5 the LLI digit of a phase field and the blank deviation.
                let expected_lli = signal
                    .filter(|_| kind == b'L')
                    .map(|signal| signal.lli & convbin::LLI_MASK)
                    .filter(|lli| *lli != 0);
                assert!(field.lli == expected_lli, "O5 the LLI digit");
                assert!(field.deviation_blank, "O5 the deviation column is blank");
            }
        }
    }
}
