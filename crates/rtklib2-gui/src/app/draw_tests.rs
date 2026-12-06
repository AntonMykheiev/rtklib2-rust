//! Tests that draw the views without a window, a display, a port or a thread (RR-60).
//!
//! A frame runs through `egui::Context::run_ui`, the call that eframe makes for each
//! frame. The shapes of the frame are tessellated, as eframe does before the paint.
//! All data is made up: no value of a real receiver.
//!
//! The tests rely on the lock check of epaint in a debug build (`mutex.rs`, the `read`
//! and `write` functions of the lock): a thread that takes the lock of the context twice,
//! with at least one write lock, panics after 10 s. Without debug assertions such a defect
//! would hang the test. So this module is built only with debug assertions; the reason is
//! at the `mod draw_tests;` line in `app.rs`.

use std::path::PathBuf;
use std::time::{Duration, Instant};

use eframe::egui;
use rtklib2_core::sat::System;
use rtklib2_formats::ubx::mon::MonRf;
use rtklib2_formats::ubx::nav::{HpPosition, NavDop, NavHpPosLlh, NavPvt};
use rtklib2_formats::ubx::nav_sat::{NavSat, NavSig};
use rtklib2_formats::ubx::{Message, ReaderStats};

use super::tests::ver_decoded;
use super::*;
use crate::config_model::tests::loaded;
use crate::config_model::{Confirm, ItemStatus, confirm_text, reset_name};
use crate::live_spp::tests::{ecef, failed, solved, solved_with_offsets, update};
use crate::live_spp::{SppRun, StoreSummary};
use crate::message::Decoded;
use crate::panels::config::show as show_config;
use crate::session::{ResetKind, StreamStats, TagIssuer};
use rtklib2_formats::ubx::cfg::{KeyId, RawValue, keys};

/// The size of the made-up screen in points.
const SCREEN: egui::Vec2 = egui::vec2(1280.0, 800.0);

/// How many frames each state is drawn.
const FRAMES: usize = 2;

/// What a frame left: the texts that it drew, and whether it made an AccessKit update.
struct Drawn {
    text: String,
    accesskit: bool,
}

/// The texts that egui draws for a clash of two widget ids in a debug build
/// (`egui-0.38.0/src/context.rs`, `check_for_id_clash`: line 1517 "Double use of", line
/// 1519 "First use of", line 1520 "Second use of"). The check is on when debug
/// assertions are on (`memory/mod.rs:347`). It shows text, it does not panic.
const ID_CLASH_TEXTS: [&str; 3] = ["Double use of", "First use of", "Second use of"];

impl Drawn {
    fn has(&self, part: &str) -> bool {
        self.text.contains(part)
    }
}

/// Collects the texts of the shapes.
fn collect_text(shape: &egui::epaint::Shape, out: &mut String) {
    match shape {
        egui::epaint::Shape::Text(text) => {
            out.push_str(text.galley.text());
            out.push('\n');
        }
        egui::epaint::Shape::Vec(shapes) => {
            for shape in shapes {
                collect_text(shape, out);
            }
        }
        _ => (),
    }
}

/// One frame with the given events. The texture delta is cleared, not uploaded: epaint
/// panics in a debug build when a delta that is not empty is dropped
/// (`epaint-0.38.0/src/textures.rs:335-343`). The shapes are tessellated and the list
/// must not be empty. No text of an id clash may be drawn (see [`ID_CLASH_TEXTS`]).
fn frame(ctx: &egui::Context, events: Vec<egui::Event>, draw: impl FnMut(&mut egui::Ui)) -> Drawn {
    let input = egui::RawInput {
        screen_rect: Some(egui::Rect::from_min_size(egui::Pos2::ZERO, SCREEN)),
        events,
        ..egui::RawInput::default()
    };
    let mut output = ctx.run_ui(input, draw);
    output.textures_delta.clear();
    let mut text = String::new();
    for clipped in &output.shapes {
        collect_text(&clipped.shape, &mut text);
    }
    let accesskit = output.platform_output.accesskit_update.is_some();
    let primitives = ctx.tessellate(output.shapes, output.pixels_per_point);
    assert!(!primitives.is_empty(), "the frame drew nothing");
    assert!(
        ctx.options(|options| options.warn_on_id_clash),
        "the id clash check of egui is off: the test cannot see a clash"
    );
    for clash in ID_CLASH_TEXTS {
        assert!(!text.contains(clash), "egui drew an id clash: {clash}");
    }
    Drawn { text, accesskit }
}

/// What the snapshot holds for one key of the screen: the key, its current value, the
/// reason of a refusal and the item state.
type KeySnapshot = (KeyId, Option<RawValue>, Option<String>, Option<ItemStatus>);

/// The state of the configuration model that a frame without input must not change.
/// It holds the open dialog, the layer choices, the changes, `busy()`, the note and the
/// restart hint, and for each key of the screen a `KeySnapshot`.
///
/// It does not see:
/// - an edit that equals its RAM value (`current_value` gives the RAM value again, and
///   `changes()` and `is_changed` leave such an edit out);
/// - the cells of the BBR, Flash and Default columns;
/// - `has_ram_read()`.
#[derive(Debug, PartialEq)]
struct Snapshot {
    confirm: Option<Confirm>,
    layers: (bool, bool),
    changes: Vec<(KeyId, RawValue)>,
    busy: bool,
    note: String,
    restart_hint: bool,
    keys: Vec<KeySnapshot>,
}

fn snapshot(model: &ConfigModel) -> Snapshot {
    Snapshot {
        confirm: model.confirm().cloned(),
        layers: model.chosen_layers(),
        changes: model.changes(),
        busy: model.busy(),
        note: model.note().to_owned(),
        restart_hint: model.restart_hint(),
        keys: keys::ALL
            .iter()
            .map(|info| {
                (
                    info.id,
                    model.current_value(info.id),
                    model.refused(info.id).map(str::to_owned),
                    model.item_status(info.id),
                )
            })
            .collect(),
    }
}

/// Draws the configuration screen for `FRAMES` frames with no input. Each frame must
/// return no button and must leave the snapshot as it was. Returns the last frame.
fn draw_config(ctx: &egui::Context, model: &mut ConfigModel, connected: bool) -> Drawn {
    let before = snapshot(model);
    let mut last: Option<Drawn> = None;
    let mut accesskit = false;
    for _ in 0..FRAMES {
        let mut button = None;
        let drawn = frame(ctx, Vec::new(), |ui| {
            button = show_config(ui, model, connected);
        });
        assert_eq!(button, None, "a frame with no input builds no button");
        assert_eq!(snapshot(model), before, "a frame changed the model");
        accesskit |= drawn.accesskit;
        last = Some(drawn);
    }
    let mut last = last.expect("FRAMES is not zero");
    last.accesskit = accesskit;
    last
}

/// The frame shows the dialog of `model`: its title and its text.
fn assert_dialog_drawn(drawn: &Drawn, model: &ConfigModel) {
    let confirm = model.confirm().expect("a dialog is open");
    assert!(
        drawn.has(&confirm_text(confirm)),
        "the dialog text is not drawn: {drawn_text}",
        drawn_text = drawn.text
    );
}

fn ram_model() -> ConfigModel {
    loaded().0
}

/// The rate that the number arm draws after the field of CFG-RATE-MEAS for the value
/// of the RAM fixture. By hand (UBX-22008968 R01, 6.9.18): the fixture holds 1000, the
/// scale is 0.001 s (`keys.rs`), so the period is 1 s and the rate is 1 / 1 s = 1 Hz.
/// The text form is `hz_text`: the number without trailing zeros, a space, "Hz".
const READ_RATE_TEXT: &str = "1 Hz";

/// The rate after the edit of CFG-RATE-MEAS to 0.2 s: 1 / 0.2 s = 5 Hz (6.9.18).
const EDITED_RATE_TEXT: &str = "5 Hz";

#[test]
fn the_configuration_screen_draws_before_a_read_and_while_reading() {
    let ctx = egui::Context::default();
    for connected in [true, false] {
        let mut model = ConfigModel::new();
        let drawn = draw_config(&ctx, &mut model, connected);
        assert!(drawn.has("Read all layers"));
        assert!(!drawn.has("Waiting for the receiver"), "nothing is waiting");
        assert!(!model.has_ram_read());
    }
    let mut model = ConfigModel::new();
    let mut tags = TagIssuer::default();
    let requests = model.press_read(&mut tags);
    assert!(!requests.is_empty(), "a read is polled");
    assert!(model.busy());
    let drawn = draw_config(&ctx, &mut model, true);
    assert!(drawn.has("Waiting for the receiver"));
    assert!(model.busy(), "the frames do not end the read");
}

#[test]
fn the_configuration_screen_draws_after_a_ram_read() {
    let ctx = egui::Context::default();
    for connected in [true, false] {
        let mut model = ram_model();
        assert!(model.has_ram_read());
        let drawn = draw_config(&ctx, &mut model, connected);
        // The rate label comes after the field of a number: it is drawn only when the
        // number arm has run to its end.
        assert!(drawn.has(READ_RATE_TEXT), "the number fields are not drawn");
        assert!(!drawn.has("Waiting for the receiver"));
    }
}

#[test]
fn the_configuration_screen_draws_edits_refusals_and_a_waiting_write() {
    let ctx = egui::Context::default();
    // C4: accepted edits.
    let mut model = ram_model();
    assert_eq!(model.set_number_text(keys::RATE_MEAS.id, "0.2"), Ok(()));
    assert_eq!(model.set_named(keys::NAVSPG_DYNMODEL.id, 2), Ok(()));
    assert_eq!(model.set_bool(keys::SIGNAL_GLO_ENA.id, true), Ok(()));
    assert_eq!(model.changes().len(), 3);
    let drawn = draw_config(&ctx, &mut model, true);
    // 0.2 s is 5 Hz, not the 1 Hz that was read: the label shows the edit.
    assert!(drawn.has(EDITED_RATE_TEXT), "the edited rate is drawn");
    assert!(!drawn.has(READ_RATE_TEXT), "the read rate is still drawn");

    // C5: refused edits.
    let mut refused = ram_model();
    assert!(refused.set_number_text(keys::RATE_MEAS.id, "0.01").is_err());
    assert!(refused.set_number_text(keys::RATE_NAV.id, "x").is_err());
    let reason = refused
        .refused(keys::RATE_NAV.id)
        .expect("a reason")
        .to_owned();
    assert_eq!(reason, "this is not a number");
    let drawn = draw_config(&ctx, &mut refused, true);
    assert!(drawn.has(&reason), "the refusal shows in the state column");
    assert!(refused.changes().is_empty());

    // C6: a write waits.
    let mut tags = TagIssuer::default();
    let requests = model.press_write(&mut tags);
    assert!(!requests.is_empty(), "the write is queued");
    assert!(model.busy());
    let drawn = draw_config(&ctx, &mut model, true);
    assert!(drawn.has("Waiting for the receiver"));

    // C7: the interrupted write after a disconnect.
    model.on_disconnect(&mut tags);
    let drawn = draw_config(&ctx, &mut model, false);
    assert!(
        drawn.has(model.note()),
        "the note of the disconnect is drawn"
    );
    assert!(!model.note().is_empty());
}

#[test]
fn every_dialog_draws_and_stays_open_without_input() {
    let ctx = egui::Context::default();
    let mut tags = TagIssuer::default();
    for connected in [true, false] {
        // C8: Write to Flash, then with BBR too.
        for also_bbr in [false, true] {
            let mut model = ram_model();
            assert_eq!(model.set_number_text(keys::RATE_MEAS.id, "0.2"), Ok(()));
            model.choose_flash(true);
            model.choose_bbr(also_bbr);
            assert!(model.press_write(&mut tags).is_empty(), "Flash asks first");
            assert!(matches!(model.confirm(), Some(Confirm::Write { .. })));
            let drawn = draw_config(&ctx, &mut model, connected);
            assert_dialog_drawn(&drawn, &model);
            assert!(drawn.has("Write to Flash"));
        }
        // C9: Back to defaults with each choice of layers.
        for (bbr, flash) in [(false, false), (true, false), (false, true), (true, true)] {
            let mut model = ram_model();
            model.ask_defaults();
            model.set_defaults_layers(bbr, flash);
            let drawn = draw_config(&ctx, &mut model, connected);
            assert_dialog_drawn(&drawn, &model);
            assert_eq!(
                model.confirm(),
                Some(&Confirm::Defaults { bbr, flash }),
                "the dialog keeps its layers"
            );
        }
        // C10: each reset.
        for kind in [
            ResetKind::Hot,
            ResetKind::Warm,
            ResetKind::Cold,
            ResetKind::Restart,
        ] {
            let mut model = ram_model();
            model.ask_reset(kind);
            let drawn = draw_config(&ctx, &mut model, connected);
            assert_dialog_drawn(&drawn, &model);
            assert!(drawn.has(reset_name(kind)));
        }
    }
}

#[test]
fn escape_closes_a_dialog_and_builds_nothing() {
    let ctx = egui::Context::default();
    let mut model = ram_model();
    model.ask_reset(ResetKind::Restart);
    let mut buttons = Vec::new();
    let mut run = |model: &mut ConfigModel, events: Vec<egui::Event>| {
        let mut button = None;
        frame(&ctx, events, |ui| {
            button = show_config(ui, model, true);
        });
        buttons.push(button);
    };
    run(&mut model, Vec::new());
    run(&mut model, Vec::new());
    assert_eq!(
        model.confirm(),
        Some(&Confirm::Reset(ResetKind::Restart)),
        "the dialog stays open without input"
    );
    let escape = egui::Event::Key {
        key: egui::Key::Escape,
        physical_key: Some(egui::Key::Escape),
        pressed: true,
        repeat: false,
        modifiers: egui::Modifiers::NONE,
    };
    run(&mut model, vec![escape]);
    assert_eq!(model.confirm(), None, "Escape closes the dialog");
    assert_eq!(model.chosen_layers(), (false, false));
    assert_eq!(buttons, [None, None, None], "nothing was built");
}

// ---- the whole window --------------------------------------------------------------

/// Made-up data (no value of a real receiver): positions on the equator at longitude 0.
fn pvt(itow: u32, lat_deg: f64) -> NavPvt {
    // The one owner of the made-up NAV-PVT: iTOW, `gnssFixOK`, the position at longitude
    // 0 and height 10 m. This helper adds the four extra fields.
    let mut pvt = crate::live_spp::tests::pvt(itow, true, Some(lat_deg));
    pvt.num_sv = 2;
    pvt.h_acc_m = 1.5;
    pvt.v_acc_m = 2.5;
    pvt.pdop = 1.25;
    pvt
}

fn hp(itow: u32, lat_deg: f64) -> NavHpPosLlh {
    // 3.15.7: 36 bytes.
    let mut hp = NavHpPosLlh::from_payload(&[0u8; 36]).expect("36 zero bytes decode");
    hp.itow_ms = itow;
    hp.position = Some(HpPosition {
        lon_deg: 0.0,
        lat_deg,
        height_m: 10.0,
        hmsl_m: 10.0,
    });
    hp
}

fn dop() -> NavDop {
    // 3.15.3: 18 bytes.
    let mut dop = NavDop::from_payload(&[0u8; 18]).expect("18 zero bytes decode");
    dop.pdop = 1.25;
    dop.hdop = 0.75;
    dop
}

fn sat() -> NavSat {
    // 3.15.16: 8 bytes and 12 for each satellite; version 1 at offset 4, numSvs at 5.
    // G05, E03 and G09.
    let mut payload = vec![0u8; 8 + 12 * 3];
    payload[4] = 1;
    payload[5] = 3;
    for (index, (gnss, sv)) in [(0u8, 5u8), (2, 3), (0, 9)].into_iter().enumerate() {
        payload[8 + 12 * index] = gnss;
        payload[9 + 12 * index] = sv;
        payload[10 + 12 * index] = 40;
    }
    let mut sat = NavSat::from_payload(&payload).expect("the payload decodes");
    sat.satellites[0].elevation_deg = Some(45);
    sat.satellites[0].azimuth_deg = Some(90);
    sat.satellites[0].used = true;
    sat.satellites[1].elevation_deg = Some(10);
    sat.satellites[1].azimuth_deg = Some(200);
    sat.satellites[1].used = false;
    sat.satellites[2].elevation_deg = None;
    sat.satellites[2].azimuth_deg = None;
    sat
}

fn sig() -> NavSig {
    // 3.15.18: 8 bytes and 16 for each signal; numSigs at offset 5. G05 and E03, sigId 0.
    let mut payload = vec![0u8; 8 + 16 * 2];
    payload[5] = 2;
    for (index, (gnss, sv)) in [(0u8, 5u8), (2, 3)].into_iter().enumerate() {
        payload[8 + 16 * index] = gnss;
        payload[9 + 16 * index] = sv;
    }
    let mut sig = NavSig::from_payload(&payload).expect("the payload decodes");
    sig.signals[0].cno_dbhz = 40;
    sig.signals[0].pr_used = true;
    sig.signals[1].cno_dbhz = 30;
    sig.signals[1].pr_used = false;
    sig
}

fn rf() -> MonRf {
    // 3.14.9: 4 bytes and 24 for each block; version 0 at offset 0, nBlocks at 1.
    let mut payload = vec![0u8; 4 + 24];
    payload[1] = 1;
    MonRf::from_payload(&payload).expect("the payload decodes")
}

/// A window that is connected and holds made-up data of two epochs, a RAM read of the
/// configuration, and a recording.
fn window_with_data() -> App {
    let mut app = App::new(egui::Context::default());
    app.model.begin_connect("/dev/x", TagIssuer::default(), &[]);
    // `begin_connect` resets the model: the configuration comes after it.
    app.model.config = ram_model();
    app.model.apply(Event::Opened);
    let now = Instant::now();
    let messages = [
        Decoded::NavPvt(Box::new(pvt(1000, 0.0))),
        Decoded::NavHpPosLlh(hp(1000, 0.0)),
        Decoded::NavDop(dop()),
        Decoded::NavSat(sat()),
        Decoded::NavSig(sig()),
        Decoded::MonRf(rf()),
        ver_decoded(),
        Decoded::NavPvt(Box::new(pvt(2000, 0.00001))),
        Decoded::NavHpPosLlh(hp(2000, 0.00001)),
    ];
    for message in messages {
        app.model.apply(Event::Message(message, now));
    }
    app.model.apply(Event::Stats(StreamStats {
        bytes_read: 1000,
        reader: ReaderStats::default(),
        dropped_events: 0,
        recorded_bytes: 500,
    }));
    app.model
        .apply(Event::RecordingStarted(PathBuf::from("a.ubx")));
    app
}

/// Draws every view for `FRAMES` frames. Returns the last frame of each view with its
/// title. The window must not open a session and must not change its status.
fn draw_every_view(app: &mut App) -> Vec<(&'static str, Drawn)> {
    // The context of the app, as in the program: a lock call on it inside `draw` is seen.
    let ctx = app.ctx.clone();
    let status = app.model.status.clone();
    let mut drawn = Vec::new();
    for (view, title) in View::ALL {
        app.view = view;
        let mut last = None;
        let mut accesskit = false;
        for _ in 0..FRAMES {
            let drawn = frame(&ctx, Vec::new(), |ui| app.draw(ui));
            accesskit |= drawn.accesskit;
            last = Some(drawn);
        }
        let mut last: Drawn = last.expect("FRAMES is not zero");
        last.accesskit = accesskit;
        for (_, other) in View::ALL {
            assert!(last.has(other), "the tab {other} is not drawn in {title}");
        }
        drawn.push((title, last));
    }
    assert!(app.session.is_none(), "drawing opened a session");
    assert_eq!(app.model.status, status, "drawing changed the status");
    assert!(
        app.model.take_outbox().is_empty(),
        "drawing queued a request"
    );
    drawn
}

fn view<'a>(drawn: &'a [(&'static str, Drawn)], title: &str) -> &'a Drawn {
    &drawn
        .iter()
        .find(|(name, _)| *name == title)
        .expect("every view is drawn")
        .1
}

#[test]
fn every_view_draws_before_any_data() {
    let mut app = App::new(egui::Context::default());
    let drawn = draw_every_view(&mut app);
    assert_eq!(drawn.len(), View::ALL.len());
    assert!(view(&drawn, "Fix and sky").has("No NAV-PVT yet"));
    assert!(view(&drawn, "Fix and sky").has("No NAV-SAT yet"));
    assert!(view(&drawn, "Signals").has("No NAV-SIG yet"));
    assert!(view(&drawn, "Dashboard").has("Horizontal position"));
    assert!(view(&drawn, "Device").has("No MON-VER yet"));
    assert!(view(&drawn, "Device").has("No MON-RF yet"));
    assert!(view(&drawn, "Configuration").has("Read all layers"));
    assert!(view(&drawn, "Messages").has("No data yet"));
    assert_eq!(app.model.status, STATUS_NOT_CONNECTED);
}

/// What the seven views draw for the made-up data of `window_with_data`.
fn assert_views_with_data(drawn: &[(&'static str, Drawn)]) {
    let receiver = view(drawn, "Fix and sky");
    assert!(!receiver.has("No NAV-PVT yet"));
    assert!(receiver.has("G05"));
    assert!(view(drawn, "Signals").has("G05"));
    assert!(!view(drawn, "Signals").has("No NAV-SIG yet"));
    assert!(view(drawn, "Device").has("ZED-F9P"));
    assert!(view(drawn, "Messages").has("NAV-PVT"));
    // The Configuration view holds a RAM read: it draws the number fields.
    assert!(view(drawn, "Configuration").has(READ_RATE_TEXT));
}

#[test]
fn every_view_draws_with_made_up_data() {
    let mut app = window_with_data();
    assert!(app.model.status.starts_with("Recording to"));
    let drawn = draw_every_view(&mut app);
    assert_views_with_data(&drawn);
    // AccessKit is off by default: no frame makes an update (the tests with AccessKit
    // on assert the opposite).
    assert!(drawn.iter().all(|(_, view)| !view.accesskit));
}

#[test]
fn every_view_draws_after_the_connection_ended() {
    let mut app = window_with_data();
    assert!(app.model.apply(Event::Disconnected("x".to_owned())));
    app.model.mark_ended(Instant::now());
    assert!(app.model.has_ended());
    let drawn = draw_every_view(&mut app);
    assert_eq!(app.model.status, "x");
    assert!(view(&drawn, "Fix and sky").has("G05"));
    assert!(view(&drawn, "Messages").has("NAV-PVT"));
    assert!(view(&drawn, "Configuration").has(READ_RATE_TEXT));
}

// ---- frames with AccessKit on ------------------------------------------------------

// eframe turns AccessKit on when an assistive client asks for the tree
// (`eframe-0.38.0/src/native/winit_integration.rs:203-204`). `Context::enable_accesskit`
// (`egui-0.38.0/src/context.rs:4270`) does the same without a window. `FullOutput`
// holds the update in `platform_output.accesskit_update` (`data/output.rs:185`; the
// `accesskit` crate is a dependency of egui 0.38.0 with no feature switch).

#[test]
fn every_view_draws_with_accesskit_on() {
    let mut app = window_with_data();
    app.ctx.enable_accesskit();
    let drawn = draw_every_view(&mut app);
    assert_views_with_data(&drawn);
    for (title, view) in &drawn {
        assert!(view.accesskit, "no AccessKit update in the view {title}");
    }
}

#[test]
fn the_configuration_screen_and_every_dialog_draw_with_accesskit_on() {
    let ctx = egui::Context::default();
    ctx.enable_accesskit();
    let mut model = ram_model();
    let drawn = draw_config(&ctx, &mut model, true);
    assert!(drawn.has(READ_RATE_TEXT));
    assert!(drawn.accesskit, "no AccessKit update for the screen");
    let mut tags = TagIssuer::default();
    let mut dialogs = Vec::new();
    let mut flash = ram_model();
    assert_eq!(flash.set_number_text(keys::RATE_MEAS.id, "0.2"), Ok(()));
    flash.choose_flash(true);
    assert!(flash.press_write(&mut tags).is_empty(), "Flash asks first");
    dialogs.push(flash);
    let mut defaults = ram_model();
    defaults.ask_defaults();
    defaults.set_defaults_layers(true, true);
    dialogs.push(defaults);
    for kind in [
        ResetKind::Hot,
        ResetKind::Warm,
        ResetKind::Cold,
        ResetKind::Restart,
    ] {
        let mut reset = ram_model();
        reset.ask_reset(kind);
        dialogs.push(reset);
    }
    for mut model in dialogs {
        let drawn = draw_config(&ctx, &mut model, true);
        assert_dialog_drawn(&drawn, &model);
        assert!(drawn.accesskit, "no AccessKit update for a dialog");
    }
}

// ---- the view "rtklib2" (RR-34) -----------------------------------------------------

// The states of the view D1 to D8. Each is drawn with AccessKit on for `FRAMES` frames
// with made-up data. The app has no session, queues no request and keeps its status text;
// a frame with no input never changes the switch.

/// A window on the view "rtklib2": the switch is `on`; with `connected` a port is
/// taken as open (the model only) and a run exists.
fn spp_app(on: bool, connected: bool) -> App {
    let mut app = App::new(egui::Context::default());
    app.view = View::Rtklib2;
    assert!(
        app.spp_switch.set(on, false).is_empty(),
        "no session: no step"
    );
    assert_eq!(app.spp_switch.is_on(), on);
    if connected {
        app.model.begin_connect("/dev/x", TagIssuer::default(), &[]);
        app.model.apply(Event::Opened);
        app.model.spp.start(SppRun::test(1));
    }
    app
}

/// The made-up NAV-PVT of the pair: iTOW 1000 ms, latitude 0.
fn spp_fix(at: Instant) -> Event {
    Event::Message(Decoded::NavPvt(Box::new(pvt(1000, 0.0))), at)
}

/// A solution at latitude 1e-5 deg, longitude 0, height 10 m, at 1.0 s of the week.
fn spp_solution(at: Instant, store: StoreSummary) -> Event {
    let mut update = update(1, vec![solved(1.0, ecef(1e-5, 0.0, 10.0))], at);
    update.store = store;
    Event::Spp(update)
}

/// A store with the largest count of each listed system (the PRN ranges of
/// `crates/rtklib2-core/src/sat.rs`; NavIC and SBAS give no live record).
fn five_system_store() -> StoreSummary {
    StoreSummary {
        systems: vec![
            (System::Gps, 32),
            (System::Glonass, 27),
            (System::Galileo, 36),
            (System::Qzss, 10),
            (System::BeiDou, 50),
        ],
        klobuchar: true,
    }
}

fn gps_store() -> StoreSummary {
    StoreSummary {
        systems: vec![(System::Gps, 9)],
        klobuchar: true,
    }
}

/// Draws the view for `FRAMES` frames with AccessKit on. Returns the last frame.
fn draw_spp(app: &mut App) -> Drawn {
    app.ctx.enable_accesskit();
    let ctx = app.ctx.clone();
    let status = app.model.status.clone();
    let switch = app.spp_switch.is_on();
    let mut accesskit = false;
    let mut last = None;
    for _ in 0..FRAMES {
        let drawn = frame(&ctx, Vec::new(), |ui| app.draw(ui));
        accesskit |= drawn.accesskit;
        last = Some(drawn);
    }
    let mut last: Drawn = last.expect("FRAMES is not zero");
    assert!(accesskit, "no AccessKit update");
    last.accesskit = accesskit;
    assert!(last.has("rtklib2 SPP"), "the switch is not drawn");
    assert!(app.session.is_none(), "drawing opened a session");
    // The outbox cannot see an SPP request (it goes through `queue_automatic`, which does
    // nothing without a session); the guard against a step of the SPP switch is the
    // unchanged switch, checked below.
    assert!(
        app.model.take_outbox().is_empty(),
        "drawing queued a request"
    );
    assert_eq!(app.model.status, status, "drawing changed the status");
    assert_eq!(app.spp_switch.is_on(), switch, "drawing changed the switch");
    last
}

// D1.
#[test]
fn the_rtklib2_view_draws_with_the_switch_off() {
    let mut app = spp_app(false, false);
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("rtklib2 SPP is off."));
    assert!(!drawn.has("rtklib2 minus receiver"), "no plot while off");
}

// D2.
#[test]
fn the_rtklib2_view_draws_with_the_switch_on_and_no_port() {
    let mut app = spp_app(true, false);
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("rtklib2 SPP is on. It starts when a port is open."));
    // N1: an epoch of an earlier connection is kept: the text still says that no port is
    // open, the rows stay.
    let mut app = spp_app(true, false);
    app.model.spp.start(SppRun::test(1));
    app.model.apply(spp_solution(Instant::now(), gps_store()));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("rtklib2 SPP is on. It starts when a port is open."));
    assert!(!drawn.has("Solution"), "no state text of a live run");
    assert!(drawn.has("1 with a solution, 0 without, 0 paired"));
}

// D3.
#[test]
fn the_rtklib2_view_draws_while_it_waits_for_rawx() {
    let mut app = spp_app(true, true);
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("Waiting for RXM-RAWX"));
    assert!(drawn.has("ephemerides: none"));
    assert!(drawn.has("rtklib2 minus receiver"), "the plot is drawn");
}

// D4.
#[test]
fn the_rtklib2_view_draws_while_it_waits_for_ephemerides() {
    let mut app = spp_app(true, true);
    let at = Instant::now();
    app.model.apply(Event::Spp(update(
        1,
        vec![failed(1.0, rtklib2_core::Error::NoObservations)],
        at,
    )));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("Waiting for ephemerides (RXM-SFRBX)"));
    assert!(drawn.has("0 with a solution, 1 without, 0 paired"));
}

// D5.
#[test]
fn the_rtklib2_view_draws_the_reason_of_an_error() {
    let mut app = spp_app(true, true);
    let mut event = update(
        1,
        vec![failed(
            1.0,
            rtklib2_core::Error::TooFewSatellites { used: 3 },
        )],
        Instant::now(),
    );
    event.store = gps_store();
    app.model.apply(Event::Spp(event));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("No solution: too few satellites: 3 used"));
    assert!(drawn.has("ephemerides: GPS 9"));
}

// D6.
#[test]
fn the_rtklib2_view_draws_a_solution_with_a_pair() {
    let mut app = spp_app(true, true);
    let at = Instant::now();
    app.model.apply(spp_fix(at));
    app.model.apply(spp_solution(at, gps_store()));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("Solution"));
    // The point is 1e-5 deg north of the receiver: 1.1057 m (T7 of `history.rs`).
    assert!(drawn.has("N 1.106 m"), "{}", drawn.text);
    assert!(drawn.has("rtklib2 minus receiver"));
    assert!(drawn.has("1 with a solution, 0 without, 1 paired"));
    assert_eq!(app.model.history.differences(at).count(), 1);
}

// D7.
#[test]
fn the_rtklib2_view_draws_a_solution_without_a_pair() {
    let mut app = spp_app(true, true);
    app.model.apply(spp_solution(Instant::now(), gps_store()));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("Solution"));
    assert!(drawn.has("No NAV-PVT with gnssFixOK within 12.5 ms of this epoch"));
    assert!(
        drawn.has("no pair yet"),
        "the plot says that no pair exists"
    );
}

// D8: the values of D6 that arrived 4 s ago are stale: the view says grey, and the
// texts are still drawn.
#[test]
fn the_rtklib2_view_draws_stale_values() {
    let mut app = spp_app(true, true);
    let old = Instant::now()
        .checked_sub(Duration::from_secs(4))
        .expect("the clock is older than 4 s");
    app.model.apply(spp_fix(old));
    app.model.apply(spp_solution(old, gps_store()));
    let view = crate::panels::rtklib2::spp_view(&app.model.spp, true, true, Instant::now());
    assert!(
        view.grey,
        "premise: the values are older than the stale limit"
    );
    assert!(!app.model.spp.any_fresh(Instant::now()));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("N 1.106 m"));
    assert!(drawn.has("rtklib2 minus receiver"));
}

// D9: the longest texts of the view: the option text of five systems, the store of five
// systems and an error text.
#[test]
fn the_rtklib2_view_draws_the_longest_texts() {
    let mut app = spp_app(true, true);
    let mut event = update(
        1,
        vec![failed(
            1.0,
            rtklib2_core::Error::TooFewSatellites { used: 3 },
        )],
        Instant::now(),
    );
    event.store = five_system_store();
    app.model.apply(Event::Spp(event));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("GPS, GLONASS, Galileo, QZSS, BeiDou, elevation mask 15 deg, RAIM off"));
    assert!(drawn.has("ephemerides: GPS 32, GLONASS 27, Galileo 36, QZSS 10, BeiDou 50"));
    assert!(drawn.has("Klobuchar: yes"));
    assert!(drawn.has("No solution: too few satellites: 3 used"));
}

// D10: the row "other systems" of a solution. The option text also holds the same names,
// so the whole galley (name and value, each followed by a newline) shows the row.
#[test]
fn the_rtklib2_view_draws_the_other_systems_of_a_solution() {
    let mut app = spp_app(true, true);
    let order = [
        System::Glonass,
        System::Galileo,
        System::BeiDou,
        System::Qzss,
    ];
    let mut event = update(
        1,
        vec![solved_with_offsets(1.0, ecef(1e-5, 0.0, 10.0), &order)],
        Instant::now(),
    );
    event.store = five_system_store();
    app.model.apply(Event::Spp(event));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("Solution"));
    assert!(drawn.has("\nother systems\n"));
    assert!(drawn.has("\nGLONASS, Galileo, QZSS, BeiDou\n"));
}

// D11: a solution that used no other system.
#[test]
fn the_rtklib2_view_draws_a_solution_with_no_other_system() {
    let mut app = spp_app(true, true);
    app.model.apply(spp_solution(Instant::now(), gps_store()));
    let drawn = draw_spp(&mut app);
    assert!(drawn.has("\nother systems\n"));
    assert!(drawn.has("\nnone\n"));
}
