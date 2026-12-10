// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The microphone stream and device list: the stream closes a few seconds after the last use or when the
//! microphone row is not drawn; the device list is read once when the list opens.

use super::*;
use std::time::{Duration, Instant};

/// The stream closes after this time without push to talk or a transmission.
pub(super) const MIC_IDLE: Duration = Duration::from_secs(5);

/// The microphone state that is not saved.
pub(super) struct MicState {
    /// The microphone row was drawn since the last tick.
    pub drawn: bool,
    /// The last time the microphone was used (opened, push to talk, a transmission).
    pub used: Option<Instant>,
    /// The device list, read when the list opened (None: the list is closed).
    pub devices: Option<Vec<String>>,
    /// Reads the input devices (the sound system in the app, a fake in tests).
    pub list: fn() -> Vec<String>,
}

impl Default for MicState {
    fn default() -> Self {
        MicState {
            drawn: false,
            used: None,
            devices: None,
            list: onair_tx::mic::input_devices,
        }
    }
}

/// True when an open stream must close.
pub(super) fn mic_should_close(drawn: bool, in_use: bool, idle: Duration) -> bool {
    !in_use && (!drawn || idle >= MIC_IDLE)
}

impl TxPanel {
    /// Close the microphone when it is not used (each frame, before the panel is drawn).
    pub(super) fn mic_tick(&mut self) {
        let drawn = std::mem::take(&mut self.mic_state.drawn);
        let in_use = self.ptt_down || self.sending();
        let now = Instant::now();
        if in_use || self.mic_state.used.is_none() {
            self.mic_state.used = Some(now);
        }
        let idle = self
            .mic_state
            .used
            .map_or(Duration::ZERO, |t| now.saturating_duration_since(t));
        if self.mic.is_some() && mic_should_close(drawn, in_use, idle) {
            self.mic = None;
        }
        if !drawn {
            self.mic_state.devices = None;
        }
    }

    /// The device choice. The list is read once each time it opens.
    pub(super) fn mic_device_ui(&mut self, ui: &mut Ui) {
        self.mic_state.drawn = true;
        let shown = if self.s.mic_device.is_empty() {
            "the default".to_owned()
        } else {
            self.s.mic_device.clone()
        };
        let r = egui::ComboBox::from_id_salt("tx_mic")
            .selected_text(shown)
            .show_ui(ui, |ui| {
                if ui
                    .selectable_label(self.s.mic_device.is_empty(), "the default")
                    .clicked()
                {
                    self.s.mic_device.clear();
                    self.mic = None;
                }
                let list = self.mic_state.list;
                for d in self.mic_state.devices.get_or_insert_with(list).iter() {
                    if ui.selectable_label(self.s.mic_device == *d, d).clicked() {
                        self.s.mic_device = d.clone();
                        self.mic = None;
                    }
                }
            });
        if r.inner.is_none() {
            self.mic_state.devices = None;
        }
    }
}
