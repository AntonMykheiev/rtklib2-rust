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
    LOCAL_FOLDER_PREFIX, LOCAL_RECORD, RECORD_SYSTEM_ORDER, RECORD_SYSTEMS, ZEDF9P_20261205,
    ZEDF9P_20261205_COUNTS, data_set_files, local_file, read_local_record, rinex2_obs_relative,
    ubx_log_relative,
};
use rtklib2_core::time::Time;

/// The modulus of the printed value: `fmod(obs,1e9)` (`src/rinex.c:2363`).
const OBS_MODULUS: f64 = 1e9;

/// A count of the log as the `u64` of the record.
fn as_record_count(number: usize) -> u64 {
    u64::try_from(number).unwrap_or(u64::MAX)
}

/// The number of satellites of each system, in the order of the record counts (G R E S J
/// C I).
fn counts_per_system(
    satellites: impl Iterator<Item = rtklib2_core::sat::Satellite>,
) -> [u64; RECORD_SYSTEMS] {
    let mut counts = [0; RECORD_SYSTEMS];
    for satellite in satellites {
        let position = RECORD_SYSTEM_ORDER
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

    // O0 premises. K2: C reads measurements only while `n<MAXOBS` (`src/rcv/ublox.c:443`)
    // and `n` grows at `src/rcv/ublox.c:532`, so an epoch with exactly MAXOBS satellites
    // already loses the later signals. The premise is fewer than MAXOBS satellites.
    assert!(
        log.epochs
            .iter()
            .all(|epoch| epoch.satellites.len() < convbin::MAXOBS),
        "O0 an epoch has MAXOBS satellites or more (K2)"
    );
    assert!(shared == 0, "O0 a slot has two signals (K1)");

    // O1 the number of types and of epochs. The set must have epochs, so the comparison
    // below cannot pass on an empty set.
    assert!(record.count("N01")[0] > 0, "O1 the file has epochs");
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

    // O2 the satellites per system against the record; the record has none of J C I.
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
    assert!(
        RECORD_SYSTEM_ORDER
            .iter()
            .zip(by_system)
            .all(|(system, n)| convbin::in_version_211(*system) || *n == 0),
        "O2 the record has no system that a 2.11 file cannot hold"
    );
    assert!(in_file[..] == by_system[..], "O2 the systems in the file");
    assert!(
        in_written[..] == by_system[..],
        "O2 the systems in the written epochs"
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
            time_difference.abs() <= convbin::print_bound(convbin::SECOND_DECIMALS),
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
                        (value % OBS_MODULUS - printed).abs()
                            <= convbin::print_bound(convbin::VALUE_DECIMALS),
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
