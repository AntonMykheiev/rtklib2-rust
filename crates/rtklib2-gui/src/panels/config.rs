//! The configuration screen: reads the layers of the receiver, edits values, writes
//! them and shows what the receiver kept. The logic is in [`ConfigModel`]; this file
//! draws it and turns clicks into model calls. Only the three buttons of
//! [`ConfigButton`] need tags; the model builds their requests.

use eframe::egui;
use rtklib2_formats::ubx::cfg::{KeyInfo, Layer};

use crate::config_model::{
    ConfigModel, Confirm, Group, InputKind, LAYERS, Preset, confirm_text, group_rows, input_kind,
    layer_name, reset_name, value_text,
};
use crate::session::ResetKind;

/// The buttons whose action needs tags and builds requests.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ConfigButton {
    /// Read all layers.
    Read,
    /// Write changes (RAM, and BBR when chosen; Flash after a confirm).
    Write,
    /// The OK of the open dialog.
    ConfirmOk,
}

/// Width of an input field of a number.
const NUMBER_FIELD_WIDTH: f32 = 70.0;

/// Maximum height of the list in a dialog, so that a long key list scrolls.
const DIALOG_LIST_HEIGHT: f32 = 220.0;

/// The resets that the screen offers, in the order of the buttons.
const RESETS: [ResetKind; 4] = [
    ResetKind::Hot,
    ResetKind::Warm,
    ResetKind::Cold,
    ResetKind::Restart,
];

/// Draws the screen and the open dialog. Returns the button that the user pressed, if
/// it needs tags.
pub(crate) fn show(
    ui: &mut egui::Ui,
    model: &mut ConfigModel,
    connected: bool,
) -> Option<ConfigButton> {
    let mut pressed = None;
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(connected, egui::Button::new("Read all layers"))
            .clicked()
        {
            pressed = Some(ConfigButton::Read);
        }
        ui.separator();
        let (mut bbr, mut flash) = model.chosen_layers();
        ui.add_enabled(connected, egui::Checkbox::new(&mut bbr, "also write BBR"));
        ui.add_enabled(
            connected,
            egui::Checkbox::new(&mut flash, "also write Flash (asks first)"),
        );
        model.choose_bbr(bbr);
        model.choose_flash(flash);
        let can_write = connected && model.has_ram_read() && !model.busy();
        if ui
            .add_enabled(can_write, egui::Button::new("Write changes"))
            .on_hover_text("RAM is always written. The values are read back.")
            .clicked()
        {
            pressed = Some(ConfigButton::Write);
        }
    });
    if model.busy() {
        // Write and Back to defaults are off until every request has its report.
        ui.label("Waiting for the receiver. Write and Back to defaults are off until it answers.");
    }
    ui.horizontal_wrapped(|ui| {
        ui.label("Presets (fill values only):");
        for preset in Preset::ALL {
            let active = model.preset_active(preset);
            let button = ui.add_enabled(active, egui::Button::new(preset.name()));
            let button = match model.inactive_reason(preset) {
                Some(reason) => button.on_disabled_hover_text(reason),
                None => button,
            };
            if button.clicked() {
                model.apply_preset(preset);
            }
        }
    });
    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                connected && !model.busy(),
                egui::Button::new("Back to defaults"),
            )
            .clicked()
        {
            model.ask_defaults();
        }
        ui.separator();
        for kind in RESETS {
            if ui
                .add_enabled(connected, egui::Button::new(reset_name(kind)))
                .clicked()
            {
                model.ask_reset(kind);
            }
        }
    });
    if model.restart_hint() {
        ui.label("The defaults act after a restart. Use the Restart button.");
    }
    ui.label(model.note());
    ui.separator();
    egui::ScrollArea::vertical().show(ui, |ui| {
        for group in Group::ALL {
            ui.heading(group.title());
            show_group(ui, model, group);
        }
    });
    if let Some(button) = show_dialog(ui, model, connected) {
        pressed = Some(button);
    }
    pressed
}

/// The grid of one group.
fn show_group(ui: &mut egui::Ui, model: &mut ConfigModel, group: Group) {
    egui::Grid::new(("config_group", group.title()))
        .striped(true)
        .show(ui, |ui| {
            ui.label("Item");
            ui.label("Edit");
            for layer in LAYERS {
                let note = model.column_note(layer).unwrap_or_default();
                ui.label(format!("{}{note}", layer_name(layer)));
            }
            ui.label("State");
            ui.end_row();
            for row in group_rows(group) {
                show_row(ui, model, &row.info, row.indented);
                ui.end_row();
            }
        });
}

/// One row: the name, the edit widget, the four cells and the state.
fn show_row(ui: &mut egui::Ui, model: &mut ConfigModel, info: &KeyInfo, indented: bool) {
    ui.horizontal(|ui| {
        if indented {
            ui.add_space(ui.spacing().indent);
        }
        let name = egui::RichText::new(info.name);
        // An edited value that differs from RAM shows in bold until it is written.
        ui.label(if model.is_changed(info.id) {
            name.strong()
        } else {
            name
        });
    });
    show_edit(ui, model, info);
    for layer in LAYERS {
        ui.label(model.cell_text(layer, info));
    }
    let mut state = model
        .item_status(info.id)
        .map(|status| status.text())
        .unwrap_or_default();
    if let Some(reason) = model.refused(info.id) {
        state = reason.to_owned();
    }
    ui.label(state);
}

/// The edit widget of an item. A widget that cannot be used now is off.
fn show_edit(ui: &mut egui::Ui, model: &mut ConfigModel, info: &KeyInfo) {
    let editable = model.is_editable(info.id);
    let Some(current) = model.current_value(info.id) else {
        ui.label("");
        return;
    };
    match input_kind(info) {
        InputKind::Bool => {
            let mut value = current.bits() != 0;
            let response = ui.add_enabled(editable, egui::Checkbox::without_text(&mut value));
            if response.changed() {
                // A refusal shows in the state column.
                let _ = model.set_bool(info.id, value);
            }
        }
        InputKind::Named => {
            let mut chosen = current.bits();
            let selected = value_text(info, current);
            ui.add_enabled_ui(editable, |ui| {
                egui::ComboBox::from_id_salt(("config_named", info.id.value()))
                    .selected_text(selected)
                    .show_ui(ui, |ui| {
                        for (bits, name) in rtklib2_formats::ubx::cfg::keys::value_names(info.id) {
                            ui.selectable_value(&mut chosen, *bits, *name);
                        }
                    });
            });
            if chosen != current.bits() {
                let _ = model.set_named(info.id, chosen);
            }
        }
        InputKind::Number => {
            let id = egui::Id::unique(("config_number", info.id.value()));
            let mut text = ui
                .data(|data| data.get_temp::<String>(id))
                .unwrap_or_else(|| model.edit_text(info));
            let response = ui.add_enabled(
                editable,
                egui::TextEdit::singleline(&mut text).desired_width(NUMBER_FIELD_WIDTH),
            );
            if response.changed() {
                let _ = model.set_number_text(info.id, &text);
            }
            // While the field has the focus its text is kept, so that a half typed
            // number is not replaced by the value of the model. The focus is read
            // before `data_mut`: `Response::has_focus` locks the context, and a thread
            // that locks it a second time inside `data_mut` never gets the lock (egui
            // 0.38.0, response.rs:405-407, context.rs:1280-1282 and 1322-1324).
            let focused = response.has_focus();
            ui.data_mut(|data| {
                if focused {
                    data.insert_temp(id, text);
                } else {
                    data.remove::<String>(id);
                }
            });
            if let Some(unit) = info.unit {
                ui.label(unit);
            }
            if let Some(rate) = model.rate_text(info.id) {
                ui.label(rate);
            }
        }
    }
}

/// The title of a dialog.
fn dialog_title(confirm: &Confirm) -> String {
    match confirm {
        Confirm::Write { .. } => "Write to Flash".to_owned(),
        Confirm::Defaults { .. } => "Back to defaults".to_owned(),
        Confirm::Reset(kind) => reset_name(*kind).to_owned(),
    }
}

/// The open dialog, if there is one. Escape and a click outside cancel it.
fn show_dialog(
    ui: &mut egui::Ui,
    model: &mut ConfigModel,
    connected: bool,
) -> Option<ConfigButton> {
    let confirm = model.confirm().cloned()?;
    let mut pressed = None;
    let response = egui::Modal::new(egui::Id::unique("config_confirm")).show(ui.ctx(), |ui| {
        ui.heading(dialog_title(&confirm));
        if let Confirm::Defaults { bbr, flash } = confirm {
            let (mut bbr, mut flash) = (bbr, flash);
            ui.checkbox(&mut bbr, layer_name(Layer::Bbr));
            ui.checkbox(&mut flash, layer_name(Layer::Flash));
            model.set_defaults_layers(bbr, flash);
        }
        let text = model.confirm().map(confirm_text).unwrap_or_default();
        egui::ScrollArea::vertical()
            .max_height(DIALOG_LIST_HEIGHT)
            .show(ui, |ui| {
                ui.label(text);
            });
        ui.horizontal(|ui| {
            let ok = ui.add_enabled(connected && model.confirm_ready(), egui::Button::new("OK"));
            if ok.clicked() {
                pressed = Some(ConfigButton::ConfirmOk);
            }
            if ui.button("Cancel").clicked() {
                model.confirm_cancel();
            }
        });
    });
    if response.should_close() {
        model.confirm_cancel();
    }
    pressed
}
