// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Source section of the left panel: the kind of source (test signal,
//! IQ file, RTL-SDR, rtl_tcp, other radio) and its fields. The lists of
//! radios come from a background thread, because a USB scan can be slow.

use crate::settings::{Settings, SourceType};
use crate::widgets::mode_picker::mode_picker;
use egui::{RichText, Ui};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

/// What the Source section asks the app to do.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct SourceOut {
    /// Send the source form to the engine (a choice changed, Enter or Apply).
    pub apply_source: bool,
    /// The user asked for the file dialog.
    pub browse_file: bool,
}

type Lists = (Vec<(u32, String)>, Vec<onair_sdr::DeviceInfo>);

/// The radios found (RTL-SDR dongles, other radios); None = not looked yet.
#[derive(Default)]
pub struct DeviceLists {
    pub rtl: Option<Vec<(u32, String)>>,
    pub sdr: Option<Vec<onair_sdr::DeviceInfo>>,
    pending: Option<Receiver<Lists>>,
    /// The user pushed Refresh: show how many radios the search found.
    asked: bool,
}

impl DeviceLists {
    /// Look for radios on a background thread.
    pub fn refresh(&mut self) {
        if self.pending.is_some() {
            return;
        }
        let (tx, rx) = channel();
        let ok = std::thread::Builder::new()
            .name("onair-radio-list".into())
            .spawn(move || {
                let _ = tx.send((onair_source::list_rtl_devices(), onair_sdr::list_devices()));
            })
            .is_ok();
        if ok {
            self.pending = Some(rx);
        } else {
            self.rtl = Some(Vec::new());
            self.sdr = Some(Vec::new());
        }
    }

    /// Take the result of the background thread, if it is there.
    pub fn poll(&mut self) {
        if let Some(rx) = &self.pending {
            match rx.try_recv() {
                Ok((r, d)) => {
                    self.rtl = Some(r);
                    self.sdr = Some(d);
                    self.pending = None;
                }
                Err(TryRecvError::Disconnected) => {
                    self.rtl.get_or_insert_with(Vec::new);
                    self.sdr.get_or_insert_with(Vec::new);
                    self.pending = None;
                }
                Err(TryRecvError::Empty) => {}
            }
        }
    }

    /// Refresh from the button: the result shows beside the button.
    pub fn refresh_asked(&mut self) {
        self.asked = true;
        self.refresh();
    }

    /// The text beside the Refresh button.
    pub fn note(&self) -> Option<String> {
        if self.busy() {
            return Some("looking…".to_owned());
        }
        let n = self.rtl.as_ref().map_or(0, Vec::len) + self.sdr.as_ref().map_or(0, Vec::len);
        (self.asked && n > 0).then(|| format!("{n} found"))
    }

    pub fn busy(&self) -> bool {
        self.pending.is_some()
    }
}

/// State of the Source section between frames.
#[derive(Default)]
pub struct SourceUi {
    test_search: String,
    pub lists: DeviceLists,
}

/// The source picker and the fields of the chosen source.
pub fn source_section(
    ui: &mut Ui,
    s: &mut Settings,
    text: &mut SourceUi,
    pending: bool,
    error: Option<&str>,
) -> SourceOut {
    let mut out = SourceOut::default();
    let before = (
        s.source.kind,
        s.source.test_mode,
        s.source.test_follows_mode,
    );
    ui.horizontal(|ui| {
        ui.weak("Radio");
        egui::ComboBox::from_id_salt("source-picker")
            .selected_text(s.source.kind.name())
            .width(ui.available_width() - 8.0)
            .show_ui(ui, |ui| {
                for k in SourceType::ALL {
                    ui.selectable_value(&mut s.source.kind, k, k.name());
                }
            });
    });
    ui.horizontal_wrapped(|ui| source_fields(ui, s, &mut out, text));
    if (
        s.source.kind,
        s.source.test_mode,
        s.source.test_follows_mode,
    ) != before
    {
        out.apply_source = true;
    }
    if text.lists.busy() {
        ui.ctx()
            .request_repaint_after(std::time::Duration::from_millis(200));
    }
    if pending
        && ui
            .button("Apply")
            .on_hover_text("Use this source now")
            .clicked()
    {
        out.apply_source = true;
    }
    if let Some(e) = error {
        ui.colored_label(ui.visuals().error_fg_color, e);
    }
    out
}

fn source_fields(ui: &mut Ui, s: &mut Settings, out: &mut SourceOut, text: &mut SourceUi) {
    let f = &mut s.source;
    let enter =
        |r: &egui::Response| r.lost_focus() && r.ctx.input(|i| i.key_pressed(egui::Key::Enter));
    match f.kind {
        SourceType::Device => {
            text.lists.poll();
            if text.lists.sdr.is_none() {
                text.lists.refresh();
            }
            let empty = Vec::new();
            let devices = text.lists.sdr.as_ref().unwrap_or(&empty);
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
                .width(ui.available_width() - 40.0)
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
                .add_enabled(!text.lists.busy(), egui::Button::new("Refresh"))
                .on_hover_text("Look for radios again")
                .clicked()
            {
                text.lists.refresh_asked();
            }
            if let Some(n) = text.lists.note() {
                ui.weak(n);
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
            text.lists.poll();
            if text.lists.rtl.is_none() {
                text.lists.refresh();
            }
            let empty = Vec::new();
            let devices = text.lists.rtl.as_ref().unwrap_or(&empty);
            let current = devices
                .iter()
                .find(|d| d.0 == f.rtl_usb_index)
                .map(|d| d.1.clone())
                .unwrap_or_else(|| format!("#{} (not found)", f.rtl_usb_index));
            let before = f.rtl_usb_index;
            egui::ComboBox::from_id_salt("rtl-usb-picker")
                .selected_text(current)
                .width(ui.available_width() - 40.0)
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
                .add_enabled(!text.lists.busy(), egui::Button::new("Refresh"))
                .on_hover_text("Look for RTL-SDR dongles on USB again")
                .clicked()
            {
                text.lists.refresh_asked();
            }
            if let Some(n) = text.lists.note() {
                ui.weak(n);
            }
            if !text.lists.busy() && text.lists.rtl.as_ref().is_some_and(Vec::is_empty) {
                ui.weak("none found").on_hover_text(if cfg!(windows) {
                    "Plug the dongle in. On Windows, install the WinUSB driver for it with Zadig."
                } else {
                    "Plug the dongle in. On Linux, install the udev rules (packaging/linux/60-onair-sdr.rules)."
                });
            }
        }
    }
}
