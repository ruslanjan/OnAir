// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Motorola Type II control channel receiver: FM front end at 36 kHz (10 samples per bit), frame sync on the 8 sync
//! bits (either polarity) with the 84-bit OSW period, the parity repair and the CRC, then the message layer. Calls are
//! followed from the grants and updates; there is no call end message, so a call ends when its updates stop.

use super::ID;
use super::proto::*;
use crate::fsk::{Cal, FmFront, Ring, Tracker, fit_levels};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::HashMap;

const RATE: f64 = 36_000.0;
const SPS: f64 = RATE / BAUD;
const CALL_HOLD_S: f64 = 1.5;
/// A call's grant decode is given again after this long while its updates go on (the trunking follower holds the call).
const GRANT_REPEAT_S: f64 = 3.0;

#[derive(Clone)]
struct Call {
    tg: i32,
    src: i32,
    chan: i32,
    freq_hz: f64,
    group: bool,
    digital: bool,
    encrypted: bool,
    emergency: bool,
    start_s: f64,
    last_s: f64,
    grant_s: f64,
}

pub struct SmartnetRx {
    front: FmFront,
    ring: Ring,
    tr: Tracker,
    parser: Parser,
    n: u64,
    bad: u32,
    good: u64,
    repaired: u64,
    last_good_s: f64,
    calls: Vec<Call>,
    tg_digital: HashMap<i32, bool>,
    system: Option<i32>,
    control: Option<(i32, i32)>,
    sites: Vec<(i32, i32, bool)>,
    type_ii: Option<bool>,
    recent: HashMap<String, f64>,
    talkgroups: HashMap<i32, (u32, i32, i32)>,
    level_db: f32,
    decodes: u64,
    last_table_s: f64,
    out: Vec<Decode>,
}

impl Default for SmartnetRx {
    fn default() -> Self {
        Self::new()
    }
}

fn sync_pattern() -> Vec<f32> {
    (0..SYNC_BITS)
        .map(|i| {
            if (SYNC >> (SYNC_BITS - 1 - i)) & 1 == 1 {
                1.0
            } else {
                -1.0
            }
        })
        .collect()
}

fn band_key(b: Band) -> &'static str {
    match b {
        Band::Domestic800 => "800_domestic",
        Band::Rebanded800 => "800_rebanded",
        Band::Splinter800 => "800_splinter",
        Band::International800 => "800_international",
        Band::InternationalSplinter800 => "800_international_splinter",
        Band::Us900 => "900",
    }
}

const BAND_KEYS: [&str; 6] = [
    "800_domestic",
    "800_rebanded",
    "800_splinter",
    "800_international",
    "800_international_splinter",
    "900",
];

impl SmartnetRx {
    pub fn new() -> SmartnetRx {
        let mut tr = Tracker::new(
            vec![sync_pattern()],
            SPS,
            0.9,
            FRAME_BITS as f64,
            PAYLOAD_BITS as f64,
        );
        tr.max_bad = 0;
        tr.max_miss = 3;
        SmartnetRx {
            front: FmFront::new(RATE, 5000.0, 3600.0, 3000.0),
            ring: Ring::new(12),
            tr,
            parser: Parser::default(),
            n: 0,
            bad: 0,
            good: 0,
            repaired: 0,
            last_good_s: -10.0,
            calls: Vec::new(),
            tg_digital: HashMap::new(),
            system: None,
            control: None,
            sites: Vec::new(),
            type_ii: None,
            recent: HashMap::new(),
            talkgroups: HashMap::new(),
            level_db: -200.0,
            decodes: 0,
            last_table_s: -1.0,
            out: Vec::new(),
        }
    }
    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }
    fn emit(&mut self, d: Decode) {
        self.decodes += 1;
        self.out.push(d);
    }

    fn end_call(&mut self, i: usize) {
        let c = self.calls.remove(i);
        let dur = (c.last_s - c.start_s).max(0.0);
        let who = if c.group {
            format!("TG {}", c.tg)
        } else {
            format!("unit {}", c.tg)
        };
        let d = Decode::new(
            ID,
            format!(
                "Motorola Type II {} call, {}{}{}: {}{} on channel 0x{:03x} ({:.4} MHz), {:.1} s",
                if c.group { "group" } else { "private" },
                if c.digital { "digital" } else { "analog" },
                if c.encrypted { ", encrypted" } else { "" },
                if c.emergency { ", EMERGENCY" } else { "" },
                who,
                if c.src >= 0 {
                    format!(" from unit {}", c.src)
                } else {
                    String::new()
                },
                c.chan,
                c.freq_hz / 1e6,
                dur
            ),
        )
        .field("type", "call")
        .field("group", c.group)
        .field("tg", c.tg)
        .field("src", c.src)
        .field("chan", format!("0x{:03x}", c.chan))
        .field("freq_hz", format!("{:.0}", c.freq_hz))
        .field("digital", c.digital)
        .field("encrypted", c.encrypted)
        .field("emergency", c.emergency)
        .field("duration_s", format!("{dur:.2}"));
        self.emit(d);
    }

    /// The voice grant of a call, for the trunking follower (Scan > Trunking).
    fn grant_decode(&mut self, i: usize) {
        let now = self.now();
        let c = &mut self.calls[i];
        c.grant_s = now;
        let c = c.clone();
        let who = if c.group {
            format!("TG {}", c.tg)
        } else {
            format!("unit {}", c.tg)
        };
        let d = Decode::new(
            ID,
            format!(
                "Motorola Type II grant, {}{}: {}{} to channel 0x{:03x} ({:.4} MHz)",
                if c.digital { "digital" } else { "analog" },
                if c.encrypted { ", encrypted" } else { "" },
                who,
                if c.src >= 0 {
                    format!(" from unit {}", c.src)
                } else {
                    String::new()
                },
                c.chan,
                c.freq_hz / 1e6
            ),
        )
        .field("type", "grant")
        .field("group", c.group)
        .field("tg", c.tg)
        .field("src", c.src)
        .field("chan", format!("0x{:03x}", c.chan))
        .field("channel", c.chan)
        .field("freq_hz", format!("{:.0}", c.freq_hz))
        .field("digital", c.digital)
        .field("encrypted", c.encrypted)
        .field("emergency", c.emergency);
        self.emit(d);
    }

    fn grant(&mut self, m: &Msg) {
        let now = self.now();
        let (tg, group) = if m.kind == Kind::PrivateGrant {
            (m.dst, false)
        } else {
            (m.tg, true)
        };
        if m.kind == Kind::GroupGrant {
            self.tg_digital.insert(m.tg, m.digital);
        }
        let digital = if m.kind == Kind::GroupUpdate {
            self.tg_digital.get(&m.tg).copied().unwrap_or(false)
        } else {
            m.digital
        };
        if let Some(i) = self.calls.iter().position(|c| c.chan == m.chan) {
            let c = &mut self.calls[i];
            if c.tg == tg && c.group == group {
                c.last_s = now;
                c.emergency |= m.emergency;
                c.encrypted |= m.encrypted;
                if c.src < 0 && m.src >= 0 {
                    c.src = m.src;
                }
                if now - c.grant_s >= GRANT_REPEAT_S {
                    self.grant_decode(i);
                }
                return;
            }
            self.end_call(i);
        }
        if group {
            let t = self.talkgroups.entry(tg).or_insert((0, -1, -1));
            t.0 += 1;
            if m.src >= 0 {
                t.1 = m.src;
            }
            t.2 = m.chan;
        }
        if self.calls.len() < 64 {
            self.calls.push(Call {
                tg,
                src: m.src,
                chan: m.chan,
                freq_hz: m.freq_hz,
                group,
                digital,
                encrypted: m.encrypted,
                emergency: m.emergency,
                start_s: now,
                last_s: now,
                grant_s: now,
            });
            self.grant_decode(self.calls.len() - 1);
        }
    }

    fn handle(&mut self, m: Msg) {
        let text = describe(&m);
        match m.kind {
            Kind::GroupGrant | Kind::GroupUpdate | Kind::PrivateGrant => self.grant(&m),
            Kind::ControlChannel => {
                if m.system >= 0 {
                    self.system = Some(m.system);
                }
                let k = (self.system.unwrap_or(-1), m.chan);
                if m.system >= 0 && self.control != Some(k) {
                    self.control = Some(k);
                    let d = Decode::new(ID, format!("Motorola Type II {text}"))
                        .field("type", "system")
                        .field("system", format!("{:04X}", m.system))
                        .field("control_chan", format!("0x{:03x}", m.chan))
                        .field("control_hz", format!("{:.0}", m.freq_hz));
                    self.emit(d);
                }
            }
            Kind::AdjacentSite | Kind::AltSite => {
                let adj = m.kind == Kind::AdjacentSite;
                let k = (m.system, m.site, adj);
                if !self.sites.contains(&k) && self.sites.len() < 64 {
                    self.sites.push(k);
                    let d = Decode::new(ID, format!("Motorola Type II {text}"))
                        .field("type", if adj { "adjacent_site" } else { "site" })
                        .field("system", format!("{:04X}", m.system))
                        .field("site", m.site)
                        .field("band", site_band_name(m.band))
                        .field("features", features_text(m.features))
                        .field("control_hz", format!("{:.0}", m.freq_hz));
                    self.emit(d);
                }
            }
            Kind::SystemStatus if m.opcode == 1 => {
                if self.type_ii != Some(m.type_ii) {
                    self.type_ii = Some(m.type_ii);
                    let d = Decode::new(ID, format!("Motorola Type II {text}"))
                        .field("type", "system_status")
                        .field("type_ii", m.type_ii);
                    self.emit(d);
                }
            }
            Kind::Idle | Kind::Unknown | Kind::None => {}
            _ => {
                let now = self.now();
                self.recent.retain(|_, t| now - *t < 2.0);
                if self.recent.len() < 256 && self.recent.insert(text.clone(), now).is_none() {
                    let d = Decode::new(ID, format!("Motorola Type II {text}"))
                        .field("type", kind_name(m.kind));
                    self.emit(d);
                }
            }
        }
    }

    fn frame(&mut self, fs: f64, cal: Cal) -> bool {
        let sign = self.tr.sign();
        let mut v = [0f32; PAYLOAD_BITS];
        for (i, x) in v.iter_mut().enumerate() {
            *x = self.ring.interp(fs + (i + 1) as f64 * SPS);
        }
        let mut bits = [0u8; PAYLOAD_BITS];
        for (b, &y) in bits.iter_mut().zip(v.iter()) {
            *b = u8::from(cal.level(y) * sign > 0.0);
        }
        match decode_payload(&bits) {
            Some((o, fixed)) => {
                // refine the level fit on the decided payload
                let lv: Vec<f32> = bits
                    .iter()
                    .map(|&b| if b == 1 { sign } else { -sign })
                    .collect();
                self.tr.set_cal(fit_levels(&v, &lv));
                self.good += 1;
                self.repaired += u64::from(fixed);
                self.last_good_s = self.now();
                self.parser.feed(o);
                while let Some(m) = self.parser.next_msg() {
                    self.handle(m);
                }
                true
            }
            None => false,
        }
    }

    fn table(&self) -> TableOut {
        let mut rows: Vec<(i32, Vec<String>)> = self
            .talkgroups
            .iter()
            .map(|(g, t)| {
                let active = self.calls.iter().any(|c| c.group && c.tg == *g);
                (
                    *g,
                    vec![
                        g.to_string(),
                        t.0.to_string(),
                        t.1.to_string(),
                        format!("0x{:03x}", t.2),
                        if active {
                            "active".into()
                        } else {
                            String::new()
                        },
                    ],
                )
            })
            .collect();
        rows.sort_by_key(|r| r.0);
        TableOut {
            key: "talkgroups".into(),
            title: "Motorola Type II talkgroups".into(),
            columns: ["Talkgroup", "Grants", "Last unit", "Last channel", "State"]
                .map(String::from)
                .to_vec(),
            rows: rows.into_iter().map(|r| r.1).collect(),
        }
    }
}

fn kind_name(k: Kind) -> String {
    let s = format!("{k:?}");
    let mut o = String::new();
    for (i, ch) in s.chars().enumerate() {
        if ch.is_ascii_uppercase() && i > 0 {
            o.push('_');
        }
        o.push(ch.to_ascii_lowercase());
    }
    o
}

impl Receiver for SmartnetRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let y = self.front.push(x);
            self.ring.push(y);
            self.n += 1;
            if let Some(f) = self.tr.step(&self.ring) {
                let ok = self.frame(f.fs, f.cal);
                if f.first && !ok {
                    self.tr.unlock();
                } else if !ok {
                    self.parser.bad();
                    self.bad += 1;
                    if self.bad >= 4 {
                        self.tr.unlock();
                        self.parser.clear();
                        self.bad = 0;
                    }
                } else {
                    self.bad = 0;
                }
            }
            if self.n.is_multiple_of(3600) {
                if let Some(l) = self.front.take_level_db() {
                    self.level_db = l;
                }
                let now = self.now();
                while let Some(i) = self.calls.iter().position(|c| now - c.last_s > CALL_HOLD_S) {
                    self.end_call(i);
                }
            }
        }
        out.decodes.append(&mut self.out);
        if self.now() - self.last_table_s >= 1.0 && !self.talkgroups.is_empty() {
            self.last_table_s = self.now();
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let locked = self.now() - self.last_good_s < 2.0;
        let mut text = if locked {
            "control channel".to_string()
        } else {
            "searching".to_string()
        };
        if let Some(s) = self.system {
            text += &format!(", system {s:04X}");
        }
        text += &format!(", {} calls active, {} OSWs", self.calls.len(), self.good);
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let b = self.parser.band;
        *self = SmartnetRx::new();
        self.parser.band = b;
    }
    fn params(&self) -> Vec<Param> {
        vec![Param::choice(
            "band",
            "Band plan",
            band_key(self.parser.band),
            &BAND_KEYS,
        )]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "band" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let b = BANDS.iter().map(|b| b.0).find(|b| band_key(*b) == value);
        match b {
            Some(b) => {
                self.parser.band = b;
                Ok(())
            }
            None => Err(Error::Format(format!(
                "\"{value}\": not one of the choices"
            ))),
        }
    }
}
