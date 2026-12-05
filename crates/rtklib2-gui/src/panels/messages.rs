//! The message table: which messages come in and how often.

use std::time::Instant;

use eframe::egui;
use rtklib2_formats::ubx::message_name;

use super::{STALE_COLOR, value_label};
use crate::message::{MessageCounts, RATE_WINDOW};
use crate::session::StreamStats;

/// Said after a disconnect: the table does not move any more.
const DISCONNECTED_TEXT: &str = "Disconnected: the values stop at the disconnect";

/// Draws the reader counters and the table of messages. The table is seen at
/// `view_time`: the time of the disconnect after a disconnect (`ended`), when every cell
/// is grey, else the current time.
pub(crate) fn show(
    ui: &mut egui::Ui,
    counts: &MessageCounts,
    stats: Option<&StreamStats>,
    view_time: Instant,
    ended: bool,
) {
    ui.heading("Messages");
    if ended {
        ui.colored_label(STALE_COLOR, DISCONNECTED_TEXT);
    }
    match stats {
        Some(stats) => {
            ui.label(format!(
                "bytes {}   frames {}   skipped bytes {}   bad checksums {}   too long {}   dropped events {}",
                stats.bytes_read,
                stats.reader.frames,
                stats.reader.skipped_bytes,
                stats.reader.bad_checksums,
                stats.reader.too_long,
                stats.dropped_events,
            ));
        }
        None => {
            ui.label("No data yet");
        }
    }
    ui.separator();
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            egui::Grid::new("message_table")
                .striped(true)
                .num_columns(6)
                .show(ui, |ui| {
                    ui.strong("Class");
                    ui.strong("Id");
                    ui.strong("Name");
                    ui.strong("Count");
                    ui.strong(format!("Rate /s ({} s)", RATE_WINDOW.as_secs()));
                    ui.strong("Since last");
                    ui.end_row();
                    for row in counts.rows(view_time) {
                        value_label(ui, format!("0x{:02x}", row.class), ended);
                        value_label(ui, format!("0x{:02x}", row.id), ended);
                        value_label(ui, message_name(row.class, row.id).unwrap_or(""), ended);
                        value_label(ui, row.count.to_string(), ended);
                        value_label(ui, format!("{:.1}", row.rate), ended);
                        value_label(ui, format!("{:.1} s", row.since_last.as_secs_f64()), ended);
                        ui.end_row();
                    }
                });
        });
}
