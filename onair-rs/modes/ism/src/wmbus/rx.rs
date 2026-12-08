// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Wireless M-Bus receiver: every channel of the plan that fits in the input is mixed down and integrated to its working rate
//! (400 kHz for S1 and T1 / C1, 48 kHz for R2 and N), filtered by two biquads, and FM-demodulated; each mode of a channel has
//! its own chip clock (a zero-crossing loop), sync search, symbol decoder (Manchester, 3-of-6 or NRZ) and byte assembly up to
//! the length of the L field; then the block CRCs and the records. Port of core/src/wmbus/wmbus_live.cpp without the AES
//! decryption (it needs the key store) and the frame log / trace views.

use super::proto::{self, ChannelDef, Coding, Phy};
use crate::util::{Ddc, lowpass};
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::f64::consts::PI;

const DEV_MAX: usize = 64;
const MAX_FRAME: usize = 300;

#[derive(Clone, Copy, Debug, Default)]
struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
}

impl Biquad {
    fn lowpass(fc: f64, fs: f64, q: f64) -> Biquad {
        let w = 2.0 * PI * fc / fs;
        let (c, al) = (w.cos(), w.sin() / (2.0 * q));
        let a0 = 1.0 + al;
        Biquad {
            b0: (1.0 - c) / 2.0 / a0,
            b1: (1.0 - c) / a0,
            b2: (1.0 - c) / 2.0 / a0,
            a1: -2.0 * c / a0,
            a2: (1.0 - al) / a0,
        }
    }
    fn run(&self, s: &mut [f64; 2], x: f64) -> f64 {
        let y = self.b0 * x + s[0];
        s[0] = self.b1 * x - self.a1 * y + s[1];
        s[1] = self.b2 * x - self.a2 * y;
        y
    }
}

/// One chip demodulator: clock recovery, sync search and byte assembly for one mode of one channel.
#[derive(Clone, Debug)]
struct Chip {
    phy: Phy,
    /// T1 and C1 share the sync word: the format marker tells them apart.
    tc: bool,
    sps: f64,
    phase: f64,
    acc_sum: f64,
    acc_n: u32,
    prev_slice: bool,
    sh: u64,
    seen: u32,
    collecting: bool,
    invert: bool,
    coding: Coding,
    format_b: bool,
    pend: Vec<(u8, f32)>,
    decided: bool,
    chip_idx: u32,
    sym_acc: u32,
    nib: Option<u8>,
    man_prev: Option<(u8, f32)>,
    sym_soft: [f32; 6],
    sym_n: u32,
    bad_sym: u32,
    bytes: Vec<u8>,
    need: usize,
    rssi: f32,
    cfo_hz: f64,
}

/// A complete frame, waiting for the check.
struct Done {
    chan: usize,
    phy: Phy,
    format_b: bool,
    bytes: Vec<u8>,
    rssi: f32,
    snr: f32,
    cfo_hz: f64,
}

#[derive(Clone, Debug)]
struct Chan {
    def: ChannelDef,
    ddc: Ddc,
    tmp: Vec<Complex32>,
    k: u64,
    bq: [Biquad; 2],
    si: [[f64; 2]; 2],
    sq: [[f64; 2]; 2],
    prev: Option<(f64, f64)>,
    dc: f64,
    dc_alpha: f64,
    p_slow: f64,
    p_fast: f64,
    fast_alpha: f64,
    noise: f64,
    n_coll: i32,
    chips: Vec<Chip>,
    frames: u64,
    bad: u64,
    norm: f64,
}

#[derive(Clone, Debug)]
struct Meter {
    mfr: String,
    id: String,
    typ: &'static str,
    version: u8,
    phy: Phy,
    count: u64,
    last_sec: f64,
    rssi: f32,
    encrypted: bool,
    status: String,
    last: String,
}

fn pop(x: u64) -> u32 {
    x.count_ones()
}

fn to_db(p: f64) -> f32 {
    if p > 1e-20 {
        (10.0 * p.log10()) as f32
    } else {
        -200.0
    }
}

pub struct WmbusReceiver {
    mode: ModeId,
    rate: f64,
    centre: f64,
    chans: Vec<Chan>,
    n_in: u64,
    done: Vec<Done>,
    meters: Vec<Meter>,
    ok: u64,
    bad: u64,
    enc: u64,
    syncs: u64,
    false_syncs: u64,
    last_good: f64,
    level_db: f32,
    snr_db: Option<f32>,
    changed: bool,
}

impl WmbusReceiver {
    pub fn new(mode: ModeId, rate: f64) -> WmbusReceiver {
        let mut r = WmbusReceiver {
            mode,
            rate,
            centre: super::DEFAULT_HZ,
            chans: Vec::new(),
            n_in: 0,
            done: Vec::new(),
            meters: Vec::new(),
            ok: 0,
            bad: 0,
            enc: 0,
            syncs: 0,
            false_syncs: 0,
            last_good: -1e9,
            level_db: -200.0,
            snr_db: None,
            changed: true,
        };
        r.rebuild();
        r
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    fn rebuild(&mut self) {
        self.chans.clear();
        self.n_in = 0;
        self.done.clear();
        self.changed = true;
        if !(self.rate >= super::MIN_RATE - 1.0) {
            return;
        }
        for mut d in proto::channel_plan(self.centre, self.rate) {
            // a FIR decimator (the C++ integrates and dumps, which lets the R2 channels 60 kHz apart alias onto each other)
            let dec = (self.rate / d.fs_out).round().max(1.0) as usize;
            d.fs_out = self.rate / dec as f64;
            let taps = if d.wide {
                lowpass(16 * dec + 1, (0.3 * d.fs_out / self.rate).min(0.45))
            } else {
                lowpass(8 * dec + 1, (0.42 * d.fs_out / self.rate).min(0.45))
            };
            let ddc = Ddc::new(self.rate, d.freq_hz - self.centre, dec, taps);
            let slowest = d
                .phys
                .iter()
                .map(|&p| proto::phy_spec(p).chip_rate)
                .fold(1e9, f64::min);
            let mut chips = Vec::new();
            let mut tc_done = false;
            for &p in &d.phys {
                let tc = p == Phy::T1 || p == Phy::C1A;
                if tc && tc_done {
                    continue;
                }
                tc_done |= tc;
                chips.push(Chip {
                    phy: if p == Phy::C1A { Phy::T1 } else { p },
                    tc,
                    sps: d.fs_out / proto::phy_spec(p).chip_rate,
                    phase: 0.0,
                    acc_sum: 0.0,
                    acc_n: 0,
                    prev_slice: false,
                    sh: 0,
                    seen: 0,
                    collecting: false,
                    invert: false,
                    coding: Coding::Nrz,
                    format_b: false,
                    pend: Vec::new(),
                    decided: false,
                    chip_idx: 0,
                    sym_acc: 0,
                    nib: None,
                    man_prev: None,
                    sym_soft: [0.0; 6],
                    sym_n: 0,
                    bad_sym: 0,
                    bytes: Vec::new(),
                    need: 0,
                    rssi: -200.0,
                    cfo_hz: 0.0,
                });
            }
            let q = [0.5412, 1.3066];
            self.chans.push(Chan {
                ddc,
                tmp: Vec::with_capacity(2),
                k: 0,
                bq: [
                    Biquad::lowpass(d.lpf_hz, d.fs_out, q[0]),
                    Biquad::lowpass(d.lpf_hz, d.fs_out, q[1]),
                ],
                si: [[0.0; 2]; 2],
                sq: [[0.0; 2]; 2],
                prev: None,
                dc: 0.0,
                dc_alpha: 1.0 / (4.0 * d.fs_out / slowest),
                p_slow: 0.0,
                p_fast: 0.0,
                fast_alpha: 1.0 / (16.0 * d.fs_out / slowest),
                noise: 0.0,
                n_coll: 0,
                chips,
                frames: 0,
                bad: 0,
                norm: 1.0 / (2.0 * PI * proto::phy_spec(d.phys[0]).dev_hz / d.fs_out),
                def: d,
            });
        }
    }

    fn finish(&mut self, out: &mut RxOutput) {
        let done = std::mem::take(&mut self.done);
        for d in done {
            let (f, ok) = proto::parse_frame(&d.bytes, d.format_b);
            let now = self.now();
            let mhz = self.chans.get(d.chan).map_or(0.0, |c| c.def.freq_hz / 1e6);
            if !ok {
                self.bad += 1;
                if let Some(c) = self.chans.get_mut(d.chan) {
                    c.bad += 1;
                }
                continue;
            }
            self.ok += 1;
            if let Some(c) = self.chans.get_mut(d.chan) {
                c.frames += 1;
            }
            self.last_good = now;
            self.level_db = d.rssi;
            self.snr_db = Some(match self.snr_db {
                None => d.snr,
                Some(s) => 0.8 * s + 0.2 * d.snr,
            });
            let summary_data = if let Some(w) = &f.wize {
                format!(
                    "Wize v{} net {} app {} msg {}, time stamp {}, {}",
                    w.vers,
                    w.netw_id,
                    w.app,
                    w.cpt,
                    w.tstamp,
                    if w.key_sel != 0 {
                        "L7 encrypted"
                    } else {
                        "L7 in clear"
                    }
                )
            } else if f.encrypted {
                "encrypted payload".to_string()
            } else if f.records.is_empty() {
                if f.payload.is_empty() {
                    "no data".to_string()
                } else if f.has_mfr_data {
                    "manufacturer data".to_string()
                } else {
                    f.ci_name.to_string()
                }
            } else {
                f.records
                    .iter()
                    .take(4)
                    .map(|r| format!("{} {}", r.quantity, r.value))
                    .collect::<Vec<_>>()
                    .join("; ")
            };
            if f.encrypted {
                self.enc += 1;
            }
            let mut dec = Decode::new(
                self.mode,
                format!(
                    "{} {} {} ({}): {}",
                    proto::phy_name(d.phy),
                    f.mfr,
                    f.id,
                    f.type_name,
                    summary_data
                ),
            )
            .field("mode", proto::phy_name(d.phy))
            .field("manufacturer", &f.mfr)
            .field("id", &f.id)
            .field("type", f.type_name)
            .field("version", f.version)
            .field("c", format!("{:02X} {}", f.c, f.c_name))
            .field("ci", format!("{:02X} {}", f.ci, f.ci_name))
            .field("encrypted", f.encrypted);
            if f.short_header || f.long_header {
                dec = dec
                    .field("access", f.acc)
                    .field("status", &f.status_text);
            }
            if let Some(w) = &f.wize {
                dec = dec
                    .field("wize_version", w.vers)
                    .field("wize_network", w.netw_id)
                    .field("wize_app", w.app)
                    .field("wize_counter", w.cpt)
                    .field("wize_key_selector", w.key_sel)
                    .field("wize_timestamp", w.tstamp);
            }
            for (i, r) in f.records.iter().enumerate().take(40) {
                let key = if r.note.is_empty() {
                    format!("{}. {}", i + 1, r.quantity)
                } else {
                    format!("{}. {} ({})", i + 1, r.quantity, r.note)
                };
                dec = dec.field(&key, &r.value);
            }
            if f.has_mfr_data {
                dec = dec.field("manufacturer_data", true);
            }
            dec = dec
                .field("frequency_mhz", format!("{mhz:.4}"))
                .field("rssi_db", format!("{:.1}", d.rssi))
                .field("snr_db", format!("{:.1}", d.snr))
                .field("cfo_khz", format!("{:.1}", d.cfo_hz / 1e3))
                .field("time_s", format!("{now:.3}"))
                .field("hex", f.hex());
            out.decodes.push(dec);
            let pos = self
                .meters
                .iter()
                .position(|m| m.id == f.id && m.mfr == f.mfr && m.typ == f.type_name);
            let m = match pos {
                Some(p) => &mut self.meters[p],
                None => {
                    if self.meters.len() >= DEV_MAX {
                        // drop the one heard longest ago
                        if let Some((p, _)) = self
                            .meters
                            .iter()
                            .enumerate()
                            .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                        {
                            self.meters.remove(p);
                        }
                    }
                    self.meters.push(Meter {
                        mfr: f.mfr.clone(),
                        id: f.id.clone(),
                        typ: f.type_name,
                        version: 0,
                        phy: d.phy,
                        count: 0,
                        last_sec: now,
                        rssi: d.rssi,
                        encrypted: false,
                        status: String::new(),
                        last: String::new(),
                    });
                    self.meters.last_mut().expect("just pushed")
                }
            };
            m.version = f.version;
            m.phy = d.phy;
            m.count += 1;
            m.last_sec = now;
            m.rssi = d.rssi;
            m.encrypted = f.encrypted;
            m.status = f.status_text.clone();
            m.last = summary_data;
            self.changed = true;
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let now = self.now();
        let col = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let mut ms: Vec<&Meter> = self.meters.iter().collect();
        ms.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        out.tables.push(TableOut {
            key: "meters".into(),
            title: "Wireless M-Bus meters".into(),
            columns: col(&[
                "Manufacturer",
                "ID",
                "Type",
                "Version",
                "Mode",
                "Frames",
                "RSSI dB",
                "Encrypted",
                "Status",
                "Last reading",
                "Age s",
            ]),
            rows: ms
                .iter()
                .map(|m| {
                    vec![
                        m.mfr.clone(),
                        m.id.clone(),
                        m.typ.to_string(),
                        m.version.to_string(),
                        proto::phy_name(m.phy).to_string(),
                        m.count.to_string(),
                        format!("{:.1}", m.rssi),
                        if m.encrypted { "yes" } else { "no" }.into(),
                        m.status.clone(),
                        m.last.clone(),
                        format!("{:.0}", now - m.last_sec),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "channels".into(),
            title: "Channels".into(),
            columns: col(&["Frequency MHz", "Modes", "Level dB", "Frames", "CRC failed"]),
            rows: self
                .chans
                .iter()
                .map(|c| {
                    let mut modes = Vec::new();
                    for &p in &c.def.phys {
                        modes.push(match p {
                            Phy::T1 => "T1",
                            Phy::C1A => "C1",
                            _ => proto::phy_name(p),
                        });
                    }
                    vec![
                        format!("{:.4}", c.def.freq_hz / 1e6),
                        modes.join(" "),
                        format!("{:.1}", to_db(c.p_slow)),
                        c.frames.to_string(),
                        c.bad.to_string(),
                    ]
                })
                .collect(),
        });
    }
}

/// Everything a chip demodulator needs from the receiver besides its channel.
struct Ctx<'a> {
    done: &'a mut Vec<Done>,
    syncs: &'a mut u64,
    false_syncs: &'a mut u64,
    chan: usize,
    /// The strongest narrow neighbour within 15 kHz (12.5 kHz channels overlap).
    neighbour_p: f64,
}

fn abort(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx, false_sync: bool) {
    if ch.collecting {
        c.n_coll -= 1;
    }
    ch.collecting = false;
    ch.seen = 0;
    if false_sync {
        *ctx.false_syncs += 1;
    }
}

fn add_byte(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx, b: u8) {
    ch.bytes.push(b);
    if ch.bytes.len() == 1 {
        if b < 9 {
            abort(c, ch, ctx, true);
            return;
        }
        ch.need = proto::air_length(b, ch.format_b);
        if ch.need > MAX_FRAME {
            abort(c, ch, ctx, true);
            return;
        }
    }
    if ch.need > 0 && ch.bytes.len() >= ch.need {
        let phy = if ch.tc {
            if ch.format_b {
                Phy::C1B
            } else if ch.coding == Coding::ThreeOfSix {
                Phy::T1
            } else {
                Phy::C1A
            }
        } else {
            ch.phy
        };
        ctx.done.push(Done {
            chan: ctx.chan,
            phy,
            format_b: ch.format_b,
            bytes: std::mem::take(&mut ch.bytes),
            rssi: ch.rssi,
            snr: ch.rssi - to_db(c.noise.max(1e-20)),
            cfo_hz: ch.cfo_hz,
        });
        abort(c, ch, ctx, false);
    }
}

/// A coded symbol that was not a code word, decided by the soft values; a frame with too many of them is noise.
fn soft_symbol(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx) -> bool {
    ch.bad_sym += 1;
    if ch.bad_sym * 4 > ch.sym_n + 8 {
        abort(c, ch, ctx, true);
        return false;
    }
    true
}

fn symbol_chip(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx, bit: u8, soft: f32) {
    match ch.coding {
        Coding::Nrz => {
            ch.sym_acc = (ch.sym_acc << 1) | bit as u32;
            ch.chip_idx += 1;
            if ch.chip_idx == 8 {
                let b = ch.sym_acc as u8;
                ch.chip_idx = 0;
                ch.sym_acc = 0;
                add_byte(c, ch, ctx, b);
            }
        }
        Coding::Manchester => {
            let Some((pb, ps)) = ch.man_prev else {
                ch.man_prev = Some((bit, soft));
                return;
            };
            ch.sym_n += 1;
            let mut b = pb;
            if pb == bit {
                // 00 or 11: the chip pair says which of 10 / 01 is nearer
                if !soft_symbol(c, ch, ctx) {
                    return;
                }
                b = u8::from(ps - soft > 0.0);
            }
            ch.sym_acc = (ch.sym_acc << 1) | b as u32;
            ch.man_prev = None;
            ch.chip_idx += 1;
            if ch.chip_idx == 8 {
                let v = ch.sym_acc as u8;
                ch.chip_idx = 0;
                ch.sym_acc = 0;
                add_byte(c, ch, ctx, v);
            }
        }
        Coding::ThreeOfSix => {
            ch.sym_soft[(ch.chip_idx as usize).min(5)] = soft;
            ch.sym_acc = (ch.sym_acc << 1) | bit as u32;
            ch.chip_idx += 1;
            if ch.chip_idx == 6 {
                let word = ch.sym_acc;
                ch.chip_idx = 0;
                ch.sym_acc = 0;
                ch.sym_n += 1;
                let n = match proto::decode36(word) {
                    Some(n) => n,
                    None => {
                        // the code word nearest to the soft chips
                        if !soft_symbol(c, ch, ctx) {
                            return;
                        }
                        let mut best = (f32::MIN, 0u8);
                        for k in 0..16u8 {
                            let w = proto::encode36(k);
                            let m: f32 = (0..6)
                                .map(|i| {
                                    if (w >> (5 - i)) & 1 != 0 {
                                        ch.sym_soft[i]
                                    } else {
                                        -ch.sym_soft[i]
                                    }
                                })
                                .sum();
                            if m > best.0 {
                                best = (m, k);
                            }
                        }
                        best.1
                    }
                };
                match ch.nib.take() {
                    None => ch.nib = Some(n),
                    Some(h) => add_byte(c, ch, ctx, (h << 4) | n),
                }
            }
        }
    }
}

fn on_chip(c: &mut Chan, ch: &mut Chip, ctx: &mut Ctx, bit: u8, soft: f64) {
    ch.sh = (ch.sh << 1) | bit as u64;
    if ch.seen < 64 {
        ch.seen += 1;
    }
    if !ch.collecting {
        if ch.seen < 48 {
            return;
        }
        let sp = proto::phy_spec(if ch.tc { Phy::T1 } else { ch.phy });
        let w = ch.sh & 0xFFFF;
        let mut e = pop(w ^ sp.sync as u64);
        let mut ei = pop((!w & 0xFFFF) ^ sp.sync as u64);
        let is_n = ch.phy == Phy::N1 || ch.phy == Phy::N24;
        let mut n_b = false;
        if !ch.tc && is_n && e > 1 && ei > 1 {
            e = pop(w ^ proto::SYNC_N_FORMAT_B as u64);
            ei = pop((!w & 0xFFFF) ^ proto::SYNC_N_FORMAT_B as u64);
            n_b = true;
        }
        if e > 1 && ei > 1 {
            return;
        }
        let inv = ei < e;
        let mut pre = (ch.sh >> 16) & 0xFFFF_FFFF;
        if inv {
            pre = !pre & 0xFFFF_FFFF;
        }
        // the 32 chips before the sync word must be (nearly) the alternating preamble
        if pop((pre ^ (pre >> 1)) & 0x7FFF_FFFF) < 26 {
            return;
        }
        if !c.def.wide && ctx.neighbour_p > 1.5 * c.p_fast {
            return;
        }
        ch.collecting = true;
        ch.invert = inv;
        c.n_coll += 1;
        *ctx.syncs += 1;
        ch.format_b = false;
        ch.decided = !ch.tc;
        ch.coding = if ch.tc { Coding::Nrz } else { sp.coding };
        if is_n {
            ch.coding = Coding::Nrz;
            ch.format_b = n_b;
        }
        ch.pend.clear();
        ch.bytes.clear();
        ch.need = 0;
        ch.chip_idx = 0;
        ch.sym_acc = 0;
        ch.nib = None;
        ch.man_prev = None;
        ch.sym_n = 0;
        ch.bad_sym = 0;
        ch.rssi = to_db(c.p_fast);
        ch.cfo_hz = c.dc * c.def.fs_out / (2.0 * PI);
        return;
    }
    let b = if ch.invert { bit ^ 1 } else { bit };
    let sv = (if ch.invert { -soft } else { soft }) as f32;
    if ch.tc && !ch.decided {
        ch.pend.push((b, sv));
        if ch.pend.len() < 8 {
            return;
        }
        let v = ch.pend.iter().fold(0u32, |a, &(x, _)| (a << 1) | x as u32);
        // mode C: 0x54 then 0xCD (format A) or 0x3D (format B); 010101 is not a 3-of-6 word, so T1 never starts with 0x54
        if ch.pend.len() == 8 && v == 0x54 {
            return;
        }
        if ch.pend.len() > 8 && ch.pend.len() < 16 {
            return;
        }
        ch.decided = true;
        if ch.pend.len() == 16 && (v & 0xFF == 0xCD || v & 0xFF == 0x3D) {
            ch.coding = Coding::Nrz;
            ch.format_b = v & 0xFF == 0x3D;
        } else {
            ch.coding = Coding::ThreeOfSix;
            let pend = std::mem::take(&mut ch.pend);
            for &(x, s) in &pend {
                if !ch.collecting {
                    break;
                }
                symbol_chip(c, ch, ctx, x, s);
            }
            ch.pend = pend;
            ch.pend.clear();
        }
        return;
    }
    symbol_chip(c, ch, ctx, b, sv);
}

/// One working-rate sample of a channel.
fn sample_out(c: &mut Chan, ctx: &mut Ctx, re: f64, im: f64) {
    c.k += 1;
    let (mut ar, mut ai) = (re, im);
    for i in 0..2 {
        ar = c.bq[i].run(&mut c.si[i], ar);
        ai = c.bq[i].run(&mut c.sq[i], ai);
    }
    let p = ar * ar + ai * ai;
    c.p_slow += (p - c.p_slow) / 2000.0;
    c.p_fast += (p - c.p_fast) * c.fast_alpha;
    let d = match c.prev {
        Some((pr, pi)) => (ai * pr - ar * pi).atan2(ar * pr + ai * pi),
        None => 0.0,
    };
    c.prev = Some((ar, ai));
    if c.n_coll == 0 {
        c.dc += (d - c.dc) * c.dc_alpha;
    }
    if c.k & 255 == 0 && c.k > 8000 {
        // noise floor: the lowest slow power, creeping up
        c.noise = if c.noise <= 0.0 {
            c.p_slow
        } else {
            (c.noise * 1.0003).min(c.p_slow)
        };
        c.noise = c.noise.max(1e-20);
    }
    let dn = d - c.dc;
    let s = dn > 0.0;
    let mut chips = std::mem::take(&mut c.chips);
    for ch in chips.iter_mut() {
        if s != ch.prev_slice {
            let err = if ch.phase < 0.5 {
                ch.phase
            } else {
                ch.phase - 1.0
            };
            ch.phase -= 0.12 * err;
            ch.prev_slice = s;
        }
        ch.phase += 1.0 / ch.sps;
        // the chip value: the discriminator averaged over 80 % of the chip
        if (0.1..0.9).contains(&ch.phase) {
            ch.acc_sum += dn;
            ch.acc_n += 1;
        }
        if ch.phase >= 1.0 {
            ch.phase -= 1.0;
            let avg = if ch.acc_n > 0 {
                ch.acc_sum / ch.acc_n as f64
            } else {
                dn
            };
            ch.acc_sum = 0.0;
            ch.acc_n = 0;
            on_chip(c, ch, ctx, u8::from(avg > 0.0), avg * c.norm);
        }
    }
    c.chips = chips;
}

impl Receiver for WmbusReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() || self.chans.is_empty() {
            return;
        }
        let nch = self.chans.len();
        for &x in iq {
            self.n_in += 1;
            for ci in 0..nch {
                let (before, rest) = self.chans.split_at_mut(ci);
                let Some((c, after)) = rest.split_first_mut() else {
                    continue;
                };
                c.tmp.clear();
                c.ddc.process(&[x], &mut c.tmp);
                if let Some(&y) = c.tmp.first() {
                    let neighbour_p = if c.def.wide {
                        0.0
                    } else {
                        before
                            .iter()
                            .chain(after.iter())
                            .filter(|o| {
                                !o.def.wide && (o.def.freq_hz - c.def.freq_hz).abs() < 15e3
                            })
                            .map(|o| o.p_fast)
                            .fold(0.0, f64::max)
                    };
                    let mut ctx = Ctx {
                        done: &mut self.done,
                        syncs: &mut self.syncs,
                        false_syncs: &mut self.false_syncs,
                        chan: ci,
                        neighbour_p,
                    };
                    sample_out(c, &mut ctx, y.re as f64, y.im as f64);
                }
            }
            if !self.done.is_empty() {
                self.finish(out);
            }
        }
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let best = self
            .chans
            .iter()
            .max_by(|a, b| a.p_slow.total_cmp(&b.p_slow));
        let level = best.map_or(-200.0, |c| to_db(c.p_slow));
        let chans = self
            .chans
            .iter()
            .map(|c| format!("{:.3}", c.def.freq_hz / 1e6))
            .collect::<Vec<_>>()
            .join(", ");
        RxStatus {
            locked: self.now() - self.last_good < 10.0,
            level_db: if self.ok > 0 { self.level_db } else { level },
            snr_db: self.snr_db,
            text: format!(
                "{} MHz; {} frames, {} CRC failed, {} encrypted, {} syncs, {} meters",
                if chans.is_empty() {
                    "no channel in the band".to_owned()
                } else {
                    chans
                },
                self.ok,
                self.bad,
                self.enc,
                self.syncs,
                self.meters.len()
            ),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool("clear", "Clear the meter list", false)]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "clear" => match value {
                "true" => {
                    self.meters.clear();
                    self.ok = 0;
                    self.bad = 0;
                    self.enc = 0;
                    self.syncs = 0;
                    self.false_syncs = 0;
                    self.changed = true;
                    Ok(())
                }
                "false" => Ok(()),
                _ => Err(Error::Format(format!("\"{value}\": not true or false"))),
            },
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        let c = if c.is_finite() && c > 0.0 {
            c
        } else {
            super::DEFAULT_HZ
        };
        if c != self.centre {
            self.centre = c;
            self.rebuild();
        }
    }
}
