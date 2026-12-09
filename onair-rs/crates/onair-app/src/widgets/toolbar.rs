// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The top bar: Start/Stop, the big frequency display, mode, source, gain
//! and audio. It edits the settings and reports what the app must act on;
//! it never talks to the engine itself.

use crate::format::{
    FREQ_DIGITS, first_significant, format_freq, format_offset, freq_digits, parse_freq_mhz,
    step_digit,
};
use crate::settings::{Settings, SourceType};
use crate::widgets::mode_picker::mode_picker;
use egui::{Align2, Color32, CornerRadius, FontId, Id, Rect, RichText, Sense, Ui, pos2, vec2};
use onair_core::{Hz, RxStatus};
use onair_modes::registry;

/// What the top bar asks the app to do this frame.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct ToolbarOut {
    pub start: bool,
    pub stop: bool,
    /// Send the source form to the engine (a choice changed, Enter or Apply).
    pub apply_source: bool,
    /// The mode changed (the app retunes to the mode's default frequency).
    pub mode_changed: bool,
    /// The user asked for the file dialog.
    pub browse_file: bool,
}

/// Read-only state the top bar shows.
pub struct ToolbarState<'a> {
    pub running: bool,
    pub engine_ok: bool,
    pub status: &'a RxStatus,
    /// The source form differs from the source the engine has.
    pub source_pending: bool,
    pub source_error: Option<&'a str>,
    /// Centre frequency the source reports (files cannot retune).
    pub band_center: Hz,
}

/// Text buffers of the editable fields, and the RTL-SDR list (kept between frames).
#[derive(Default)]
pub struct ToolbarText {
    center: Option<String>,
    /// Search text of the mode picker and of the test-signal picker.
    mode_search: String,
    test_search: String,
    /// The RTL-SDR dongles on USB (index, name); None = not looked yet.
    rtl_devices: Option<Vec<(u32, String)>>,
    /// The other radios (`onair_sdr::list_devices`); None = not looked yet.
    sdr_devices: Option<Vec<onair_sdr::DeviceInfo>>,
}

pub fn toolbar(
    ui: &mut Ui,
    s: &mut Settings,
    st: &ToolbarState<'_>,
    text: &mut ToolbarText,
) -> ToolbarOut {
    let mut out = ToolbarOut::default();
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        // Start / Stop, like the square record button of the C++ app.
        let (label, fill) = if st.running {
            ("Stop", Color32::from_rgb(200, 55, 50))
        } else {
            ("Start", Color32::from_rgb(40, 140, 70))
        };
        let b = egui::Button::new(RichText::new(label).size(18.0).color(Color32::WHITE))
            .fill(fill)
            .min_size(vec2(96.0, 44.0));
        if ui
            .add(b)
            .on_hover_text(if st.engine_ok {
                "Start or stop the receiver"
            } else {
                "Start the engine again"
            })
            .clicked()
        {
            if st.running {
                out.stop = true;
            } else {
                out.start = true;
            }
        }
        ui.add_space(8.0);

        freq_display(ui, &mut s.center, ui.make_persistent_id("center-digits"));
        ui.label(RichText::new("Hz").weak());
        ui.add_space(8.0);

        ui.vertical(|ui| {
            ui.label(RichText::new(registry::name(s.mode)).strong().size(15.0))
                .on_hover_text(registry::info(s.mode).map_or("", |i| i.blurb));
            ui.horizontal(|ui| {
                let ok = Color32::from_rgb(110, 200, 120);
                if st.running {
                    if st.status.locked {
                        ui.colored_label(ok, "locked");
                    } else {
                        ui.weak("searching");
                    }
                    if let Some(snr) = st.status.snr_db {
                        ui.colored_label(ok, format!("SNR {snr:.1} dB"));
                    }
                    if !st.status.text.is_empty() {
                        ui.label(&st.status.text);
                    }
                } else {
                    ui.weak("stopped");
                }
            });
        });
        ui.separator();
        ui.vertical(|ui| {
            ui.weak("Channel");
            let ch = st.band_center + s.offset;
            ui.monospace(format!(
                "{}  ({})",
                format_freq(ch),
                format_offset(s.offset)
            ));
        });
    });
    ui.add_space(2.0);

    ui.horizontal_wrapped(|ui| {
        ui.label("Mode");
        if mode_picker(ui, "mode-picker", &mut s.mode, &mut text.mode_search, false) {
            out.mode_changed = true;
        }

        ui.separator();
        ui.label("Centre");
        let buf = text
            .center
            .get_or_insert_with(|| format!("{:.6}", s.center / 1e6));
        let resp = ui.add(
            egui::TextEdit::singleline(buf)
                .id_salt("center-mhz")
                .desired_width(90.0),
        );
        if resp.lost_focus() {
            if let Some(f) = parse_freq_mhz(buf) {
                s.center = f;
            }
            text.center = None;
        } else if !resp.has_focus() {
            // follow the digits and mode changes
            text.center = Some(format!("{:.6}", s.center / 1e6));
        }
        ui.label("MHz");

        ui.separator();
        ui.label("Source");
        let before = (
            s.source.kind,
            s.source.test_mode,
            s.source.test_follows_mode,
        );
        egui::ComboBox::from_id_salt("source-picker")
            .selected_text(s.source.kind.name())
            .width(100.0)
            .show_ui(ui, |ui| {
                for k in SourceType::ALL {
                    ui.selectable_value(&mut s.source.kind, k, k.name());
                }
            });
        source_fields(ui, s, &mut out, text);
        if (
            s.source.kind,
            s.source.test_mode,
            s.source.test_follows_mode,
        ) != before
        {
            out.apply_source = true;
        }
        if st.source_pending
            && ui
                .button("Apply")
                .on_hover_text("Use this source now")
                .clicked()
        {
            out.apply_source = true;
        }
        if let Some(e) = st.source_error {
            ui.colored_label(ui.visuals().error_fg_color, e);
        }
    });

    ui.horizontal_wrapped(|ui| {
        ui.checkbox(&mut s.gain_auto, "Auto gain");
        ui.add_enabled(
            !s.gain_auto,
            egui::Slider::new(&mut s.gain_db, 0.0..=50.0)
                .suffix(" dB")
                .step_by(0.5),
        );
        if registry::info(s.mode).is_some_and(|i| i.audio) {
            ui.separator();
            ui.label("Volume");
            ui.add_enabled(
                !s.muted,
                egui::Slider::new(&mut s.volume, 0.0..=1.0).show_value(false),
            );
            ui.weak(format!("{:.0} %", s.volume * 100.0));
            ui.checkbox(&mut s.muted, "Mute");
        }
    });
    ui.add_space(2.0);
    out
}

fn source_fields(ui: &mut Ui, s: &mut Settings, out: &mut ToolbarOut, text: &mut ToolbarText) {
    let f = &mut s.source;
    let enter =
        |r: &egui::Response| r.lost_focus() && r.ctx.input(|i| i.key_pressed(egui::Key::Enter));
    match f.kind {
        SourceType::Device => {
            let devices = text.sdr_devices.get_or_insert_with(onair_sdr::list_devices);
            let current = devices
                .iter()
                .find(|d| d.driver == f.device_driver && d.args == f.device_args)
                .map(|d| d.name.clone())
                .unwrap_or_else(|| {
                    if f.device_driver.is_empty() {
                        "(choose)".to_owned()
                    } else {
                        f.device_driver.clone()
                    }
                });
            let before = (f.device_driver.clone(), f.device_args.clone());
            egui::ComboBox::from_id_salt("sdr-device-picker")
                .selected_text(current)
                .width(200.0)
                .show_ui(ui, |ui| {
                    for d in devices.iter() {
                        if ui
                            .selectable_label(
                                d.driver == f.device_driver && d.args == f.device_args,
                                &d.name,
                            )
                            .clicked()
                        {
                            f.device_driver = d.driver.clone();
                            f.device_args = d.args.clone();
                        }
                    }
                    if !devices.is_empty() {
                        ui.separator();
                    }
                    ui.weak("Drivers");
                    for drv in onair_sdr::drivers() {
                        if ui.selectable_label(f.device_driver == *drv, *drv).clicked() {
                            f.device_driver = (*drv).to_owned();
                        }
                    }
                    if onair_sdr::drivers().is_empty() {
                        ui.weak("No radio drivers yet");
                    }
                });
            if (f.device_driver.clone(), f.device_args.clone()) != before {
                out.apply_source = true;
            }
            let r = ui.add(
                egui::TextEdit::singleline(&mut f.device_args)
                    .id_salt("sdr-device-args")
                    .hint_text("arguments")
                    .desired_width(140.0),
            );
            out.apply_source |= enter(&r);
            if ui
                .button("Refresh")
                .on_hover_text("Look for radios again")
                .clicked()
            {
                text.sdr_devices = Some(onair_sdr::list_devices());
            }
        }
        SourceType::TestSignal => {
            ui.checkbox(&mut f.test_follows_mode, "of the mode")
                .on_hover_text("The test signal follows the selected mode");
            if f.test_follows_mode {
                f.test_mode = s.mode;
            } else {
                mode_picker(
                    ui,
                    "test-mode-picker",
                    &mut f.test_mode,
                    &mut text.test_search,
                    true,
                );
            }
        }
        SourceType::File => {
            let name = std::path::Path::new(&f.file_path)
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_else(|| "(no file)".to_owned());
            ui.label(RichText::new(name).monospace())
                .on_hover_text(&f.file_path);
            if ui.button("Open…").clicked() {
                out.browse_file = true;
            }
            ui.label("rate");
            let r = ui.add(
                egui::TextEdit::singleline(&mut f.file_rate)
                    .id_salt("file-rate")
                    .hint_text("auto")
                    .desired_width(70.0),
            );
            out.apply_source |= enter(&r);
            ui.label("centre MHz");
            let r = ui.add(
                egui::TextEdit::singleline(&mut f.file_center)
                    .id_salt("file-center")
                    .hint_text("auto")
                    .desired_width(80.0),
            );
            out.apply_source |= enter(&r);
            if ui.checkbox(&mut f.file_loop, "loop").changed() {
                out.apply_source = true;
            }
        }
        SourceType::RtlTcp => {
            let r = ui.add(
                egui::TextEdit::singleline(&mut f.rtl_host)
                    .id_salt("rtl-host")
                    .desired_width(110.0),
            );
            out.apply_source |= enter(&r);
            ui.label(":");
            ui.add(egui::DragValue::new(&mut f.rtl_port).range(1..=65535));
        }
        SourceType::RtlUsb => {
            let devices = text
                .rtl_devices
                .get_or_insert_with(onair_source::list_rtl_devices);
            let current = devices
                .iter()
                .find(|d| d.0 == f.rtl_usb_index)
                .map(|d| d.1.clone())
                .unwrap_or_else(|| format!("#{} (not found)", f.rtl_usb_index));
            let before = f.rtl_usb_index;
            egui::ComboBox::from_id_salt("rtl-usb-picker")
                .selected_text(current)
                .width(220.0)
                .show_ui(ui, |ui| {
                    if devices.is_empty() {
                        ui.weak("No RTL-SDR found");
                    }
                    for (i, name) in devices.iter() {
                        ui.selectable_value(&mut f.rtl_usb_index, *i, name);
                    }
                });
            if f.rtl_usb_index != before {
                out.apply_source = true;
            }
            if ui
                .button("Refresh")
                .on_hover_text("Look for RTL-SDR dongles on USB again")
                .clicked()
            {
                text.rtl_devices = Some(onair_source::list_rtl_devices());
            }
            if text.rtl_devices.as_ref().is_some_and(Vec::is_empty) {
                ui.weak("none found").on_hover_text(if cfg!(windows) {
                    "Plug the dongle in. On Windows, install the WinUSB driver for it with Zadig."
                } else {
                    "Plug the dongle in. On Linux, install the udev rules (packaging/linux/60-onair-sdr.rules)."
                });
            }
        }
    }
}

/// The big frequency readout. Scroll on a digit, or click its upper or lower
/// half, to step it. Leading zeros are dim, like the C++ app.
pub fn freq_display(ui: &mut Ui, hz: &mut Hz, id: Id) -> bool {
    let digits = freq_digits(*hz);
    let first = first_significant(&digits);
    let font = FontId::monospace(30.0);
    let dw = ui.ctx().fonts_mut(|f| f.glyph_width(&font, '0'));
    let sep_w = dw * 0.45;
    let h = 40.0;
    let groups = FREQ_DIGITS / 3;
    let total = dw * FREQ_DIGITS as f32 + sep_w * (groups - 1) as f32;
    let (rect, _) = ui.allocate_exact_size(vec2(total, h), Sense::hover());
    let painter = ui.painter_at(rect);
    let strong = ui.visuals().strong_text_color();
    let dim = ui.visuals().weak_text_color().gamma_multiply(0.6);
    let mut changed = false;
    let mut x = rect.left();
    for (i, &d) in digits.iter().enumerate() {
        let r = Rect::from_min_size(pos2(x, rect.top()), vec2(dw, h));
        let resp = ui.interact(r, id.with(i), Sense::click());
        if resp.hovered() {
            painter.rect_filled(
                r,
                CornerRadius::same(3),
                ui.visuals().widgets.hovered.weak_bg_fill,
            );
            let steps: i32 = ui.input(|inp| {
                inp.events
                    .iter()
                    .map(|e| match e {
                        egui::Event::MouseWheel { delta, .. } if delta.y > 0.0 => 1,
                        egui::Event::MouseWheel { delta, .. } if delta.y < 0.0 => -1,
                        _ => 0,
                    })
                    .sum()
            });
            if steps != 0 {
                *hz = step_digit(*hz, i, steps);
                changed = true;
            }
            let up = resp.hover_pos().is_some_and(|p| p.y < r.center().y);
            let tri = if up {
                r.center_top() + vec2(0.0, 3.0)
            } else {
                r.center_bottom() - vec2(0.0, 3.0)
            };
            painter.circle_filled(tri, 2.0, ui.visuals().selection.stroke.color);
        }
        if resp.clicked()
            && let Some(p) = resp.interact_pointer_pos()
        {
            *hz = step_digit(*hz, i, if p.y < r.center().y { 1 } else { -1 });
            changed = true;
        }
        let color = if i < first { dim } else { strong };
        painter.text(
            r.center(),
            Align2::CENTER_CENTER,
            char::from(b'0' + d),
            font.clone(),
            color,
        );
        x += dw;
        if i % 3 == 2 && i + 1 < FREQ_DIGITS {
            painter.text(
                pos2(x + sep_w * 0.5, r.center().y),
                Align2::CENTER_CENTER,
                ".",
                font.clone(),
                if i < first { dim } else { strong },
            );
            x += sep_w;
        }
    }
    changed
}
