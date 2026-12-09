// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Layout, CRC, masks and message meanings follow OP25 (boatbod, GPL-3) and trunk-recorder (GPL-3),
// credited in THIRD_PARTY.md.

//! One line of text for a message.

use super::*;

pub fn describe(m: &Msg) -> String {
    let mode = if m.digital { "digital" } else { "analog" };
    let enc = if m.encrypted { " encrypted" } else { "" };
    let em = if m.emergency { " EMERGENCY" } else { "" };
    let f = m.freq_hz / 1e6;
    match m.kind {
        Kind::Idle => "Idle".into(),
        Kind::GroupGrant => {
            format!(
                "Group grant, {mode}{enc}{em}: TG {} from {} on channel 0x{:03x} ({f:.4} MHz)",
                m.tg, m.src, m.chan
            )
        }
        Kind::GroupUpdate => format!(
            "Call update{enc}{em}: TG {} on channel 0x{:03x} ({f:.4} MHz)",
            m.tg, m.chan
        ),
        Kind::PrivateGrant => {
            format!(
                "Private call, {mode}{enc}: {} to {} on channel 0x{:03x} ({f:.4} MHz)",
                m.src, m.dst, m.chan
            )
        }
        Kind::InterconnectGrant => format!(
            "Interconnect call from {} on channel 0x{:03x} ({f:.4} MHz)",
            m.src, m.chan
        ),
        Kind::ControlChannel => {
            if m.system >= 0 {
                format!(
                    "System 0x{:04X}, control channel 0x{:03x} ({f:.4} MHz)",
                    m.system, m.chan
                )
            } else {
                format!("Control channel 0x{:03x} ({f:.4} MHz)", m.chan)
            }
        }
        Kind::AltControl => format!(
            "System 0x{:04X}, alternate control channel {f:.4} MHz",
            m.system
        ),
        Kind::AdjacentControl => format!(
            "System 0x{:04X}, adjacent control channel {f:.4} MHz",
            m.system
        ),
        Kind::AdjacentSite | Kind::AltSite => format!(
            "{}: system 0x{:04X} site {}, band {}, {}, control {f:.4} MHz",
            if m.kind == Kind::AdjacentSite {
                "Adjacent site"
            } else {
                "Site"
            },
            m.system,
            m.site,
            site_band_name(m.band),
            features_text(m.features)
        ),
        Kind::SystemStatus => {
            if m.opcode == 1 {
                format!("System status: Type {}", if m.type_ii { "II" } else { "I" })
            } else {
                format!("System status opcode {}, data 0x{:04x}", m.opcode, m.data)
            }
        }
        Kind::SystemBeacon => format!("System ID 0x{:04X} (Type II)", m.system),
        Kind::GroupBusy => format!("Busy, queued: TG {}", m.tg),
        Kind::EmergencyBusy => format!("Emergency busy, queued: TG {}", m.tg),
        Kind::PrivateBusy => format!("Private call busy: {} to {}", m.src, m.dst),
        Kind::Regroup => format!("Dynamic regroup: unit {} to TG {}", m.src, m.tg),
        Kind::Patch => {
            format!(
                "{}: TG {} includes TG {}",
                if m.multiselect {
                    "Multiselect"
                } else {
                    "Patch"
                },
                m.tg,
                m.dst
            )
        }
        Kind::PatchCancel => format!("Patch cancelled: TG {}", m.tg),
        Kind::Affiliation => format!("Affiliation: unit {} to TG {}", m.src, m.tg),
        Kind::Deaffiliation => format!("Deaffiliation: unit {}", m.src),
        Kind::EmergencyPtt => format!("Emergency PTT: unit {} on TG {}", m.src, m.tg),
        Kind::StatusAck => format!("Status {} from unit {}", m.data, m.src),
        Kind::EmergencyAck => format!("Emergency acknowledged: unit {}", m.src),
        Kind::MessageAck => format!("Message {} from unit {}", m.data, m.src),
        Kind::PrivateRing => format!("Private call ring{enc}: {} to {}", m.src, m.dst),
        Kind::RingAck => format!("Ring acknowledged: {} to {}", m.src, m.dst),
        Kind::CallAlert => format!("Call alert: {} to {}", m.src, m.dst),
        Kind::CallAlertAck => format!("Call alert acknowledged: {} to {}", m.src, m.dst),
        Kind::Denial => format!("Denied: unit {}, reason 0x{:04x}", m.src, m.opcode),
        Kind::DateTime => {
            format!(
                "Date and time: {:04}-{:02}-{:02} {:02}:{:02}",
                m.year, m.month, m.day, m.hour, m.minute
            )
        }
        Kind::Amss => format!("AMSS: site {}", m.site),
        Kind::Roaming => format!("Roaming: unit {}", m.src),
        Kind::InterconnectReject => format!("Interconnect rejected: unit {}", m.src),
        Kind::AffiliationRequest => "Affiliation request".into(),
        Kind::Diagnostic => format!("Diagnostic opcode {}, data 0x{:03x}", m.opcode, m.data),
        Kind::ExtendedFunction => format!("Extended function 0x{:04x}", m.opcode),
        Kind::Unknown => format!(
            "Unknown OSW: command 0x{:03x}, address 0x{:04x}{}",
            m.opcode,
            m.data,
            if m.after_bad {
                " (after a bad word)"
            } else {
                ""
            }
        ),
        Kind::None => String::new(),
    }
}
