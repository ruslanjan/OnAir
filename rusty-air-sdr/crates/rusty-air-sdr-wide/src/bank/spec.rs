// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn yes() -> bool {
    true
}

impl ChannelSpec {
    pub fn new(mode: ModeId, freq_hz: Hz) -> ChannelSpec {
        ChannelSpec {
            name: String::new(),
            mode,
            freq_hz,
            params: Vec::new(),
            enabled: true,
        }
    }

    pub fn named(mut self, name: &str) -> ChannelSpec {
        self.name = name.to_owned();
        self
    }

    /// The label, or the mode and the frequency when there is none.
    pub fn label(&self) -> String {
        if self.name.trim().is_empty() {
            format!(
                "{} {:.4} MHz",
                rusty_air_sdr_modes::registry::name(self.mode),
                self.freq_hz / 1e6
            )
        } else {
            self.name.clone()
        }
    }
}

impl DecodeOut for rusty_air_sdr_engine::DecodeInjector {
    fn send(&self, d: Decode) -> bool {
        rusty_air_sdr_engine::DecodeInjector::send(self, d)
    }
    fn report(&self, s: Option<rusty_air_sdr_engine::SpanStatus>) {
        rusty_air_sdr_engine::DecodeInjector::report(self, s);
    }
}

impl DecodeOut for crossbeam_channel::Sender<Decode> {
    fn send(&self, d: Decode) -> bool {
        self.try_send(d).is_ok()
    }
}

impl ChannelState {
    pub fn text(&self) -> &'static str {
        match self {
            ChannelState::Waiting => "waiting",
            ChannelState::Running => "running",
            ChannelState::OutOfSpan => "out of span",
            ChannelState::Disabled => "off",
        }
    }
}

impl Default for Bank {
    fn default() -> Self {
        Bank::new()
    }
}
