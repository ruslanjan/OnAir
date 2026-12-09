// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Operating modes, with the Hamlib names that rigctld uses.

/// A rig's operating mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Mode {
    Lsb,
    Usb,
    Cw,
    CwR,
    Am,
    Fm,
    Rtty,
    RttyR,
    /// USB with the data input (the rig's DATA / PKT mode).
    PktUsb,
    PktLsb,
    PktFm,
}

pub const ALL: [Mode; 11] = [
    Mode::Lsb,
    Mode::Usb,
    Mode::Cw,
    Mode::CwR,
    Mode::Am,
    Mode::Fm,
    Mode::Rtty,
    Mode::RttyR,
    Mode::PktUsb,
    Mode::PktLsb,
    Mode::PktFm,
];

impl Mode {
    /// The Hamlib name ("USB", "PKTUSB").
    pub fn hamlib(self) -> &'static str {
        match self {
            Mode::Lsb => "LSB",
            Mode::Usb => "USB",
            Mode::Cw => "CW",
            Mode::CwR => "CWR",
            Mode::Am => "AM",
            Mode::Fm => "FM",
            Mode::Rtty => "RTTY",
            Mode::RttyR => "RTTYR",
            Mode::PktUsb => "PKTUSB",
            Mode::PktLsb => "PKTLSB",
            Mode::PktFm => "PKTFM",
        }
    }

    /// From a Hamlib name (case is ignored; "DATA-U" and "DIGU" also).
    pub fn parse(s: &str) -> Option<Mode> {
        let u = s.trim().to_ascii_uppercase();
        ALL.iter()
            .copied()
            .find(|m| m.hamlib() == u)
            .or(match u.as_str() {
                "CW-R" => Some(Mode::CwR),
                "RTTY-R" => Some(Mode::RttyR),
                "DATA-U" | "DIGU" | "USB-D" => Some(Mode::PktUsb),
                "DATA-L" | "DIGL" | "LSB-D" => Some(Mode::PktLsb),
                "DATA-FM" | "FM-D" => Some(Mode::PktFm),
                _ => None,
            })
    }

    /// The mode without its data flag (PKTUSB -> USB).
    pub fn voice(self) -> Mode {
        match self {
            Mode::PktUsb => Mode::Usb,
            Mode::PktLsb => Mode::Lsb,
            Mode::PktFm => Mode::Fm,
            m => m,
        }
    }

    pub fn is_data(self) -> bool {
        self != self.voice()
    }
}

impl std::fmt::Display for Mode {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.hamlib())
    }
}
