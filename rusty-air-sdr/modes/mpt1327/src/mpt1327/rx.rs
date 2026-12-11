// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The MPT 1327 control channel receiver (a port of `mpt1327_engine.cpp`, the control channel part): complex baseband at
//! 24 kHz, a 5 kHz channel filter, the FM discriminator, then the codeword decoder. One decode per address codeword,
//! the channel table, the system identity. GTC channels get their frequency when the channel plan is set.

use super::ID;
use super::decoder::{Decoder, SyncMode};
use super::proto::Message;
use crate::common::{CLp, Disc, clean};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::BTreeMap;

pub const RATE: f64 = 24_000.0;
const MAX_CHANNELS: usize = 1024;

#[derive(Clone, Debug, Default)]
struct ChanRow {
    control: bool,
    count: u64,
    last_t: f64,
    called: String,
    caller: String,
}

pub struct MptRx {
    lp: CLp,
    disc: Disc,
    dec: Decoder,
    chans: BTreeMap<i32, ChanRow>,
    level_db: f32,
    decodes: u64,
    n: u64,
    last_table_n: u64,
    table_dirty: bool,
    plan_cc: i64,
    spacing: f64,
    center: Hz,
    offset: Hz,
}

impl Default for MptRx {
    fn default() -> Self {
        Self::new()
    }
}

fn mode_key(m: SyncMode) -> &'static str {
    match m {
        SyncMode::Standard => "standard",
        SyncMode::Tolerant => "tolerant",
        SyncMode::Auto => "auto",
    }
}

impl MptRx {
    pub fn new() -> MptRx {
        MptRx {
            lp: CLp::new(5000.0, RATE),
            disc: Disc::new(RATE),
            dec: Decoder::new(),
            chans: BTreeMap::new(),
            level_db: -200.0,
            decodes: 0,
            n: 0,
            last_table_n: 0,
            table_dirty: false,
            plan_cc: -1,
            spacing: 12_500.0,
            center: 0.0,
            offset: 0.0,
        }
    }

    /// The frequency of a channel number from the plan (control channel number and spacing), None when unknown.
    fn chan_freq(&self, ch: i32) -> Option<f64> {
        let cc = self.center + self.offset;
        if self.plan_cc < 0
            || ch < 0
            || self.center.is_nan()
            || self.center <= 0.0
            || self.spacing.is_nan()
            || self.spacing <= 0.0
        {
            return None;
        }
        let f = cc + (i64::from(ch) - self.plan_cc) as f64 * self.spacing;
        (f > 0.0).then_some(f)
    }

    fn message(&mut self, t: f64, m: &Message, out: &mut RxOutput) {
        let called = m.called.text();
        let caller = if m.caller.ident >= 0 {
            m.caller.text()
        } else {
            "-".to_string()
        };
        let mut s = format!("MPT1327 {}", m.kind);
        if m.called.ident >= 0 {
            s += &format!(" {called}");
        }
        if m.caller.ident >= 0 {
            s += &format!(" from {caller}");
        }
        s += &format!(": {}", m.detail);
        let mut d = Decode::new(ID, s)
            .field("type", &m.kind)
            .field("called", &called)
            .field("caller", &caller)
            .field("channel", m.channel)
            .field("detail", &m.detail)
            .field("codeword", format!("{:016X}", m.cw))
            .field("t", format!("{t:.3}"));
        if m.sys >= 0 {
            d = d.field("sys", m.sys);
        }
        if m.kind == "GTC" {
            // the trunking follower takes a speech GTC as a voice grant
            d = d.field("data", if m.data { "yes" } else { "no" });
            if let Some(f) = self.chan_freq(m.channel) {
                d = d.field("freq_hz", format!("{f:.0}"));
            }
        }
        out.decodes.push(d);
        self.decodes += 1;
        if m.channel >= 0
            && (self.chans.len() < MAX_CHANNELS || self.chans.contains_key(&m.channel))
        {
            let c = self.chans.entry(m.channel).or_default();
            c.count += 1;
            c.last_t = t;
            if m.kind == "GTC" {
                c.called = called;
                c.caller = caller;
            } else {
                c.control = true;
            }
            self.table_dirty = true;
        }
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "channels".into(),
            title: "MPT1327 channels".into(),
            columns: [
                "Channel", "Use", "Seen", "Last (s)", "Called", "Caller", "MHz",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .chans
                .iter()
                .map(|(ch, c)| {
                    vec![
                        ch.to_string(),
                        if c.control { "control" } else { "traffic" }.to_string(),
                        c.count.to_string(),
                        format!("{:.1}", c.last_t),
                        c.called.clone(),
                        c.caller.clone(),
                        self.chan_freq(*ch)
                            .map(|f| format!("{:.5}", f / 1e6))
                            .unwrap_or_default(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for MptRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let z = self.lp.run(clean(x));
            let hz = self.disc.push(z);
            self.dec.push(hz * (1.0 / 3000.0));
            self.n += 1;
            if self.n.is_multiple_of(4800) {
                if let Some(l) = self.disc.take_level_db() {
                    self.level_db = l;
                }
                for e in self.dec.take_events() {
                    self.message(e.t, &e.msg, out);
                }
            }
        }
        for e in self.dec.take_events() {
            self.message(e.t, &e.msg, out);
        }
        if self.table_dirty && self.n - self.last_table_n >= 24_000 {
            self.last_table_n = self.n;
            self.table_dirty = false;
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let st = &self.dec.st;
        let mut text = if st.locked {
            match st.sys {
                Some(s) => format!("system {s}"),
                None => "control channel".into(),
            }
        } else {
            "searching for a control channel".into()
        };
        text += &format!(
            ", {} messages, codewords {} good / {} bad",
            st.messages, st.good, st.bad
        );
        if st.tolerant {
            text += ", tolerant framing";
        }
        RxStatus {
            locked: st.locked,
            level_db: self.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        let mode = self.dec.mode();
        let (cc, sp, c, o) = (self.plan_cc, self.spacing, self.center, self.offset);
        *self = MptRx::new();
        self.dec.set_mode(mode);
        self.dec.reset();
        self.plan_cc = cc;
        self.spacing = sp;
        self.center = c;
        self.offset = o;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "sync",
                "Codeword framing",
                mode_key(self.dec.mode()),
                &["standard", "tolerant", "auto"],
            ),
            Param::int(
                "control_channel",
                "Control channel number (-1: plan unknown)",
                self.plan_cc,
                -1,
                1023,
            ),
            Param::float(
                "spacing_hz",
                "Channel spacing (Hz)",
                self.spacing,
                1000.0,
                100_000.0,
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let v = value.trim();
        match key {
            "sync" => {
                let m = match v {
                    "standard" => SyncMode::Standard,
                    "tolerant" => SyncMode::Tolerant,
                    _ => SyncMode::Auto,
                };
                self.dec.set_mode(m);
            }
            "control_channel" => self.plan_cc = v.parse().unwrap_or(-1),
            _ => self.spacing = v.parse().unwrap_or(12_500.0),
        }
        Ok(())
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.center = if center.is_finite() { center } else { 0.0 };
        self.offset = if offset.is_finite() { offset } else { 0.0 };
    }
}
