// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Voice grants from the decodes of the control channel modes.

use crate::trunkpool::{ChannelPlan, GrantEvent, Proto};
use rusty_air_sdr_core::Decode;

/// The trunking protocol of a mode id; `None` for a mode that has no
/// control channel.
pub fn proto_of_mode(mode: &str) -> Option<Proto> {
    Some(match mode {
        "p25" => Proto::P25p1,
        "p25_phase_2" => Proto::P25p2,
        "dmr" => Proto::DmrTier3,
        "nxdn" => Proto::Nxdn,
        "tetra" => Proto::Tetra,
        "mpt1327_trunking" => Proto::Mpt1327,
        "edacs_trunking" => Proto::Edacs,
        "ltr_trunking" => Proto::Ltr,
        "smartnet" | "motorola_type_ii" => Proto::MotorolaTypeII,
        _ => return None,
    })
}

/// True for a mode whose decodes come from a control channel.
pub fn is_trunk_mode(mode: &str) -> bool {
    proto_of_mode(mode).is_some()
}

/// The mode that decodes the voice of a call of this protocol.
pub fn voice_mode(p: Proto) -> &'static str {
    match p {
        Proto::P25p1 => "p25",
        Proto::P25p2 => "p25_phase_2",
        Proto::DmrTier3 | Proto::DmrCapPlus | Proto::DmrConnectPlus => "dmr",
        Proto::Nxdn => "nxdn",
        Proto::Tetra => "tetra",
        _ => "nfm",
    }
}

fn field<'a>(d: &'a Decode, keys: &[&str]) -> Option<&'a str> {
    keys.iter().find_map(|k| {
        d.fields
            .iter()
            .find(|(n, _)| n.eq_ignore_ascii_case(k))
            .map(|(_, v)| v.trim())
    })
}

fn flag(d: &Decode, key: &str, word: &str) -> bool {
    match field(d, &[key]).map(str::to_ascii_lowercase).as_deref() {
        Some("1" | "true" | "yes" | "on") => true,
        Some(_) => false,
        None => d.summary.to_ascii_lowercase().contains(word),
    }
}

fn int(d: &Decode, keys: &[&str]) -> Option<i64> {
    field(d, keys).and_then(|v| v.trim_start_matches("TG ").trim().parse().ok())
}

/// A voice grant from a decode of a control channel mode: the first of
/// [`grants_from_decode`].
pub fn grant_from_decode(d: &Decode, plan: &ChannelPlan) -> Option<GrantEvent> {
    grants_from_decode(d, plan).into_iter().next()
}

/// The voice grants of a decode of a control channel mode. The decode must
/// say `type` (or `kind`) "grant" and give a talkgroup. The frequency is the
/// `freq_hz` (or `freq_mhz`) field, or comes from the channel plan: a P25
/// channel "iden-number" (`channel_id` or `channel`), or a logical channel
/// number. A decode that carries a second grant (a P25 grant update) gives
/// it with the suffix "2": `tg2`, `channel_id2`, `freq_hz2`. A TETRA grant is keyed on its `call_id`: the group
/// address is never in a decode.
pub fn grants_from_decode(d: &Decode, plan: &ChannelPlan) -> Vec<GrantEvent> {
    let Some(proto) = proto_of_mode(d.mode.0) else {
        return Vec::new();
    };
    if !field(d, &["type", "kind"]).is_some_and(|t| t.to_ascii_lowercase().contains("grant")) {
        return Vec::new();
    }
    let mut out = Vec::new();
    for sfx in ["", "2"] {
        let k = |name: &str| format!("{name}{sfx}");
        let tg_keys = ["tg", "talkgroup", "destination", "dst", "gssi"].map(k);
        // TETRA: the call identifier stands for the group, whose address is never shown or logged
        let tg = if proto == Proto::Tetra {
            int(d, &[&k("call_id")])
        } else {
            int(d, &tg_keys.each_ref().map(String::as_str))
        };
        let Some(tg) = tg else {
            continue;
        };
        let first = sfx.is_empty();
        // a P25 grant on a phase 2 (TDMA) channel: the voice is phase 2, with the site's descrambler keys
        let tdma = proto == Proto::P25p1
            && field(d, &[&k("tdma")]).is_some_and(|v| v.eq_ignore_ascii_case("yes"));
        let mut g = GrantEvent {
            proto: if tdma { Proto::P25p2 } else { proto },
            tg,
            src: if first {
                int(d, &["src", "source", "ssi"]).unwrap_or(-1)
            } else {
                -1
            },
            // DMR: `channel_slot` is the voice slot; its `slot` is the slot of the control channel
            slot: int(d, &[&k("channel_slot"), &k("slot")]).map_or(-1, |s| s as i32),
            group: field(d, &["group"])
                .is_none_or(|v| !matches!(v.to_ascii_lowercase().as_str(), "false" | "0" | "no")),
            emergency: flag(d, "emergency", "emergency"),
            encrypted: flag(d, "encrypted", "encrypted"),
            ..GrantEvent::default()
        };
        let num = |keys: [String; 2]| {
            field(d, &keys.each_ref().map(String::as_str))
                .and_then(|v| v.parse::<f64>().ok())
                .filter(|f| f.is_finite() && *f > 0.0)
        };
        let hz = num(["freq_hz", "frequency_hz"].map(k));
        let mhz = num(["freq_mhz", "frequency_mhz"].map(k));
        g.freq_hz = hz.or(mhz.map(|m| m * 1e6)).unwrap_or(0.0);
        // "1-291" or "1-291 (851.01250 MHz)": the number before any text
        let ch = field(
            d,
            &["channel_id", "channel", "lcn", "carrier"]
                .map(k)
                .each_ref()
                .map(String::as_str),
        )
        .map(|c| c.split_whitespace().next().unwrap_or(""));
        if let Some(ch) = ch {
            if let Some((iden, num)) = ch.split_once('-')
                && let (Ok(i), Ok(n)) = (iden.trim().parse::<i64>(), num.trim().parse::<i64>())
            {
                g.channel = (i << 12) | n;
                if g.freq_hz <= 0.0
                    && let Some((f, slot)) = plan.p25_freq(g.channel)
                {
                    g.freq_hz = f;
                    if g.slot < 0 {
                        g.slot = slot;
                    }
                }
            } else if let Ok(n) = ch.parse::<i64>() {
                g.channel = n;
                if g.freq_hz <= 0.0 {
                    g.freq_hz = plan.channel_hz(n);
                }
            }
        }
        // TETRA: the voice receiver plays the granted timeslot; the set-up said the call is clear, which the
        // receiver on another carrier does not hear itself
        if proto == Proto::Tetra && g.slot > 0 {
            g.keys.push(("timeslot".into(), g.slot.to_string()));
            if field(d, &["encrypted"]).is_some_and(|v| v.eq_ignore_ascii_case("no")) {
                g.keys.push(("play_unknown".into(), "true".into()));
            }
        }
        if tdma || proto == Proto::P25p2 {
            for key in ["wacn", "system", "nac"] {
                if let Some(v) = field(d, &[key]).filter(|v| !v.is_empty()) {
                    g.keys.push((key.to_string(), v.to_string()));
                }
            }
        }
        out.push(g);
    }
    out
}
