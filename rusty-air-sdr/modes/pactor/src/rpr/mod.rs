// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Robust Packet (RPR, SCS), receive only, physical layer (port of core/src/rpr). Complex baseband at 12 kHz (the dial
//! at 0 Hz) becomes 8 kHz upper sideband audio; the last 30 s are analysed every 4 s (`dsp::analyse`), and each new
//! burst gives one decode with its speed level and the first demodulated (still coded and scrambled) bits.

pub mod dsp;
pub mod txgen;

use dsp::{CARRIERS, FS};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_mode_fldigi::common::UsbFront;
use rusty_air_sdr_mode_hfutil::common::{clean, level_db};
use txgen::{RprGen, RprGenCfg};

pub const ID: ModeId = ModeId("rpr");
pub const RATE: f64 = 12_000.0;

const BUF_SEC: f64 = 30.0;
const EVERY_SEC: f64 = 4.0;
const BURSTS_MAX: usize = 60;
const EVENTS_MAX: usize = 60;
const ROW_SYMS: usize = 200;

#[derive(Clone, Debug)]
struct BurstRow {
    time_sec: f64,
    len_sec: f64,
    snr_db: f64,
    level: u32,
    n_syms: usize,
    ppm: f64,
    bits: String,
}

pub struct RprReceiver {
    usb: UsbFront,
    aud: Vec<f32>,
    buf: Vec<f32>,
    wr: usize,
    na: u64,
    next_analysis: u64,
    level: f32,
    last: Option<dsp::Analysis>,
    analyses: u64,
    bursts_total: u64,
    last_burst_abs: f64,
    saw_comb: bool,
    last_sig_time: f64,
    bursts: Vec<BurstRow>,
    events: Vec<(f64, String)>,
    out_decodes: Vec<Decode>,
    changed: bool,
}

impl Default for RprReceiver {
    fn default() -> Self {
        Self::new()
    }
}

/// The first demodulated bits (symbol by symbol over the carriers) as hex.
pub fn burst_bits(bu: &dsp::Burst) -> String {
    const DIG: &[u8] = b"0123456789abcdef";
    let bps = dsp::bits_of(bu.order);
    let (mut acc, mut nb) = (0u32, 0);
    let mut s = String::new();
    for m in 0..bu.sym.first().map_or(0, |v| v.len()).min(24) {
        for k in 0..CARRIERS {
            for q in (0..bps).rev() {
                acc = (acc << 1) | ((bu.sym[k][m] as u32 >> q) & 1);
                nb += 1;
                if nb == 4 {
                    s.push(DIG[(acc & 15) as usize] as char);
                    acc = 0;
                    nb = 0;
                }
            }
        }
    }
    s
}

impl RprReceiver {
    pub fn new() -> Self {
        RprReceiver {
            usb: UsbFront::new(),
            aud: Vec::new(),
            buf: vec![0.0; (BUF_SEC * FS) as usize],
            wr: 0,
            na: 0,
            next_analysis: (EVERY_SEC * FS) as u64,
            level: -200.0,
            last: None,
            analyses: 0,
            bursts_total: 0,
            last_burst_abs: -1e9,
            saw_comb: false,
            last_sig_time: -1e9,
            bursts: Vec::new(),
            events: Vec::new(),
            out_decodes: Vec::new(),
            changed: true,
        }
    }

    fn event(&mut self, t: f64, s: String) {
        self.events.insert(0, (t, s));
        self.events.truncate(EVENTS_MAX);
        self.changed = true;
    }

    fn analyse_now(&mut self) {
        let have = (self.na as usize).min(self.buf.len());
        if have < (3.0 * FS) as usize {
            return;
        }
        let n = self.buf.len();
        let a: Vec<f32> = (0..have)
            .map(|i| self.buf[(self.wr + n - have + i) % n])
            .collect();
        let tt = self.na as f64 / FS;
        let r = dsp::analyse(&a);
        self.analyses += 1;
        if r.found {
            let t00 = tt - have as f64 / FS;
            for bu in &r.bursts {
                // a burst that runs into the end of the audio is still going on: the next analysis has all of it
                if bu.start_sec + bu.len_sec > have as f64 / FS - 0.1 {
                    continue;
                }
                let abs = t00 + bu.start_sec;
                if abs <= self.last_burst_abs + 0.3 {
                    continue;
                }
                self.last_burst_abs = abs;
                let bits = burst_bits(bu);
                let kind = if bu.level == 1 { "D-BPSK" } else { "D-QPSK" };
                let line = format!(
                    "burst {:.2} s, speed level {} ({kind}), {} symbols per carrier, {:.0} dB",
                    bu.len_sec, bu.level, bu.n_syms, bu.snr_db
                );
                let rows: Vec<String> = bu
                    .sym
                    .iter()
                    .map(|v| {
                        v.iter()
                            .take(ROW_SYMS)
                            .map(|&s| (b'0' + s) as char)
                            .collect()
                    })
                    .collect();
                self.out_decodes.push(
                    Decode::new(ID, line.clone())
                        .field("time_s", format!("{abs:.2}"))
                        .field("length_s", format!("{:.2}", bu.len_sec))
                        .field("speed_level", bu.level)
                        .field("modulation", kind)
                        .field("symbols_per_carrier", bu.n_syms)
                        .field("carriers", bu.carriers)
                        .field("snr_db", format!("{:.1}", bu.snr_db))
                        .field("clock_ppm", format!("{:.0}", bu.clock_ppm))
                        .field("centre_hz", format!("{:.0}", r.centre_hz))
                        .field("bits_hex", &bits)
                        .field("symbols", rows.join(" ")),
                );
                self.bursts.insert(
                    0,
                    BurstRow {
                        time_sec: abs,
                        len_sec: bu.len_sec,
                        snr_db: bu.snr_db,
                        level: bu.level,
                        n_syms: bu.n_syms,
                        ppm: bu.clock_ppm,
                        bits,
                    },
                );
                self.bursts.truncate(BURSTS_MAX);
                self.bursts_total += 1;
                self.event(abs, line);
            }
            if !self.saw_comb {
                self.event(
                    tt,
                    format!(
                        "Robust Packet comb found: centre {:.0} Hz ({:+.0} Hz from 1500)",
                        r.centre_hz,
                        r.centre_hz - 1500.0
                    ),
                );
                self.saw_comb = true;
            }
            self.last_sig_time = tt;
        } else if self.saw_comb && tt - self.last_sig_time > 20.0 {
            self.event(tt, "signal gone".into());
            self.saw_comb = false;
        }
        self.last = Some(r);
        self.changed = true;
    }

    fn audio(&mut self, x: &[f32]) {
        let n = self.buf.len();
        for &v in x {
            self.buf[self.wr] = v;
            self.wr = (self.wr + 1) % n;
            self.na += 1;
            if self.na >= self.next_analysis {
                self.next_analysis = self.na + (EVERY_SEC * FS) as u64;
                self.analyse_now();
            }
        }
    }

    fn comb(&self) -> Option<&dsp::Analysis> {
        self.last
            .as_ref()
            .filter(|l| !l.carrier_hz.is_empty() && l.comb_db > 0.0)
    }

    fn tables(&self, out: &mut RxOutput) {
        let s = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "bursts".into(),
            title: "Robust Packet bursts (newest first; the bits are still coded and scrambled)"
                .into(),
            columns: s(&[
                "time s",
                "length s",
                "level",
                "symbols",
                "SNR dB",
                "clock ppm",
                "first bits",
            ]),
            rows: self
                .bursts
                .iter()
                .map(|b| {
                    vec![
                        format!("{:.2}", b.time_sec),
                        format!("{:.2}", b.len_sec),
                        format!(
                            "{} ({})",
                            b.level,
                            if b.level == 1 { "D-BPSK" } else { "D-QPSK" }
                        ),
                        b.n_syms.to_string(),
                        format!("{:.0}", b.snr_db),
                        format!("{:.0}", b.ppm),
                        b.bits.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "events".into(),
            title: "Events (newest first)".into(),
            columns: s(&["time s", "event"]),
            rows: self
                .events
                .iter()
                .map(|(t, e)| vec![format!("{t:.2}"), e.clone()])
                .collect(),
        });
        if let Some(l) = self.comb() {
            out.tables.push(TableOut {
                key: "comb".into(),
                title: "Carrier comb".into(),
                columns: s(&["carrier", "Hz"]),
                rows: l
                    .carrier_hz
                    .iter()
                    .enumerate()
                    .map(|(k, f)| vec![(k + 1).to_string(), format!("{f:.1}")])
                    .collect(),
            });
        }
    }
}

impl Receiver for RprReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        let mut aud = std::mem::take(&mut self.aud);
        for chunk in iq.chunks(4096) {
            let c: Vec<Complex32> = chunk.iter().map(|v| clean(*v)).collect();
            aud.clear();
            self.usb.process(&c, &mut aud);
            self.audio(&aud);
        }
        self.aud = aud;
        out.decodes.append(&mut self.out_decodes);
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let (text, snr) = match self.comb() {
            None => ("Robust Packet: no signal".to_string(), None),
            Some(l) => {
                let lv = l.bursts.last().map_or(0, |b| b.level);
                let t = if lv > 0 {
                    format!(
                        "Robust Packet: 8 carriers at {:.0} Hz, speed level {lv} ({}), {} bursts (frames not decoded)",
                        l.centre_hz,
                        if lv == 1 { "D-BPSK" } else { "D-QPSK" },
                        self.bursts_total
                    )
                } else {
                    format!(
                        "Robust Packet: 8 carrier comb at {:.0} Hz, waiting for a burst",
                        l.centre_hz
                    )
                };
                (t, (!l.bursts.is_empty()).then_some(l.snr_db as f32))
            }
        };
        RxStatus {
            locked: self.comb().is_some(),
            level_db: self.level,
            snr_db: snr,
            text,
            decodes: self.bursts_total,
        }
    }

    fn reset(&mut self) {
        let bursts = std::mem::take(&mut self.bursts);
        let events = std::mem::take(&mut self.events);
        let total = self.bursts_total;
        *self = RprReceiver {
            bursts,
            events,
            bursts_total: total,
            ..RprReceiver::new()
        };
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(RprReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(RprGen::new(ID, RprGenCfg::default()))
}

#[cfg(test)]
mod tests;
