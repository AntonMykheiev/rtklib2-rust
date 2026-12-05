//! The message table: which messages come in and how often.

use std::time::Instant;

use eframe::egui;
use rtklib2_formats::ubx::message_name;

use crate::message::{MessageCounts, RATE_WINDOW};
use crate::session::StreamStats;

/// Draws the reader counters and the table of messages.
pub(crate) fn show(
    ui: &mut egui::Ui,
    counts: &MessageCounts,
    stats: Option<&StreamStats>,
    now: Instant,
) {
    ui.heading("Messages");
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
                    for row in counts.rows(now) {
                        ui.monospace(format!("0x{:02x}", row.class));
                        ui.monospace(format!("0x{:02x}", row.id));
                        ui.label(message_name(row.class, row.id).unwrap_or(""));
                        ui.label(row.count.to_string());
                        ui.label(format!("{:.1}", row.rate));
                        ui.label(format!("{:.1} s", row.since_last.as_secs_f64()));
                        ui.end_row();
                    }
                });
        });
}
