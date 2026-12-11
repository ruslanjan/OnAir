// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Messages, the table and the status.

use super::*;

impl DmrReceiver {
    pub(super) fn finish_message(&mut self, slot: usize, m: Msg) {
        let total = m.bytes.len();
        if total < 4 {
            return;
        }
        let body = total - 4;
        let rx = u32::from_le_bytes([
            m.bytes[body],
            m.bytes[body + 1],
            m.bytes[body + 2],
            m.bytes[body + 3],
        ]);
        let crc_ok = m.crc_ok && crc32_msg(&m.bytes[..body]) == rx;
        let h = m.hdr;
        let pad = if h.dpf == DPF_SHORT_DEFINED || h.dpf == DPF_SHORT_RAW {
            (h.pad / 8) as usize
        } else {
            h.pad as usize
        };
        let data = &m.bytes[..body - pad.min(body)];
        if !crc_ok {
            // a message whose CRC fails is not shown
            self.bursts_bad += 1;
            return;
        }
        self.confirm_polarity();
        let dst = if h.group {
            format!("TG {}", id_text(h.dst))
        } else {
            id_text(h.dst)
        };
        let base = |what: &str| {
            Decode::new(super::super::ID, what.to_string())
                .field("slot", slot + 1)
                .field("source", h.src)
                .field("destination", id_text(h.dst))
                .field("group", h.group)
                // a message, not a call: the Calls tab leaves it out
                .field("kind", "data")
        };
        if let Some(loc) = lrrp::parse(data) {
            let d = match loc.fix {
                Some((lat, lon)) => {
                    let mut d = base(&format!(
                        "{}: position {} -> {dst}: {lat:.5}, {lon:.5}",
                        Self::slot_name(slot),
                        h.src
                    ))
                    .field("format", "LRRP")
                    .field("latitude", format!("{lat:.5}"))
                    .field("longitude", format!("{lon:.5}"))
                    .at(lat, lon);
                    if let Some(r) = loc.radius_m {
                        d = d.field("radius_m", format!("{r:.1}"));
                    }
                    if let Some(s) = loc.speed_ms {
                        d = d.field("speed_kmh", format!("{:.1}", s * 3.6));
                    }
                    if let Some(hd) = loc.heading_deg {
                        d = d.field("heading_deg", hd);
                    }
                    d
                }
                None => base(&format!(
                    "{}: position {} -> {dst}: no fix",
                    Self::slot_name(slot),
                    h.src
                ))
                .field("format", "LRRP"),
            };
            self.emit(d);
            return;
        }
        let (format, text) = match h.dpf {
            DPF_SHORT_DEFINED => {
                let mut b = [0u8; 2048];
                let mut buf = Buf::new(&mut b);
                text_from_bytes(data, h.dd, false, &mut buf);
                let n = buf.n;
                (
                    format!("short data, {}", cstr(dd_name(h.dd))),
                    buf_text(&b[..n]),
                )
            }
            _ => {
                let printable =
                    !data.is_empty() && data.iter().all(|&c| (0x20..=0x7E).contains(&c));
                let t = if printable {
                    String::from_utf8_lossy(data).into_owned()
                } else {
                    let hex: String = data.iter().take(32).map(|b| format!("{b:02X}")).collect();
                    format!(
                        "{} bytes, hex {hex}{}",
                        data.len(),
                        if data.len() > 32 { "..." } else { "" }
                    )
                };
                (
                    format!("{}, {}", cstr(dpf_name(h.dpf)), cstr(sap_name(h.sap))),
                    t,
                )
            }
        };
        let d = base(&format!(
            "{}: message {} -> {dst}: {text}",
            Self::slot_name(slot),
            h.src
        ))
        .field("format", format)
        .field("text", &text);
        self.emit(d);
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "dmr_calls".into(),
            title: "DMR calls".into(),
            columns: [
                "Slot",
                "Call",
                "From",
                "To",
                "Alias",
                "Encrypted",
                "Start (s)",
                "Duration (s)",
                "Voice frames",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    vec![
                        (r.slot + 1).to_string(),
                        r.what.clone(),
                        r.src.clone(),
                        r.dst.clone(),
                        r.alias.clone(),
                        if r.enc { "yes" } else { "no" }.into(),
                        format!("{:.1}", r.start),
                        format!("{:.1}", r.dur),
                        r.frames.to_string(),
                    ]
                })
                .collect(),
        }
    }

    /// True while a voice call runs on a time slot: voice bursts in the last 0.5 s of a call that has its IDs or two
    /// good embedded signalling bursts (one false voice sync in noise is not a call).
    pub fn voice_active(&self) -> bool {
        self.slots.iter().filter_map(|s| s.call.as_ref()).any(|c| {
            (c.ids || c.emb_ok >= 2)
                && c.voice_bursts >= 2
                && self.ring.n.saturating_sub(c.last_voice) < 24_000
        })
    }

    pub fn status(&self) -> RxStatus {
        let locked = self.ring.n.saturating_sub(self.last_good) < 24_000 && self.last_good > 0;
        let mut text = String::new();
        if locked {
            let fam = match self.family {
                Some(0) => "base station",
                Some(1) => "mobile",
                Some(_) => "direct mode",
                None => "?",
            };
            text = format!(
                "{fam}, CC {}",
                self.cc.map_or("?".into(), |c| c.to_string())
            );
            for s in 0..2 {
                let st = &self.slots[s];
                let what = match &st.call {
                    Some(c) if c.ids => Self::call_text(c),
                    Some(_) => "voice".into(),
                    None => st.last_burst.clone(),
                };
                text.push_str(&format!(" | TS{}: {what}", s + 1));
            }
            if !self.slc_text.is_empty() {
                text.push_str(&format!(" | {}", self.slc_text));
            }
            if let Some(m) = self.voice.iter().find_map(CallVoice::status) {
                text.push_str(&format!(" | {m}"));
            }
        } else {
            text.push_str("searching");
        }
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: if locked { self.snr_db } else { None },
            text,
            decodes: self.decodes,
        }
    }

    /// How far the carrier tracking has moved the receiver from the centre of the channel (Hz).
    pub fn carrier_offset_hz(&self) -> f64 {
        self.front.offset()
    }

    /// Bursts decoded and failed (for the tests and the status).
    pub fn counts(&self) -> (u64, u64, u64) {
        (self.bursts_ok, self.bursts_bad, self.fec_fixed)
    }

    /// AMBE+2 frames given to the codec plug-in.
    pub fn voice_frames_decoded(&self) -> u64 {
        self.voice.iter().map(CallVoice::frames).sum()
    }

    /// Seconds of signal seen.
    pub fn seconds(&self) -> f64 {
        self.now()
    }
}
