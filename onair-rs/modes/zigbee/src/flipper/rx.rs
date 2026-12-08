// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Flipper Zero Sub-GHz chat receiver. Port of core/src/esubghz/esubghz_rx.cpp: the channel (at 0 Hz in the input) is
//! low-passed and decimated to about 200 ksps; an energy detector marks each packet's burst, which is FM demodulated, corrected
//! for the carrier offset (the middle of the two FSK frequencies), sampled at the bit timing found on the preamble and searched
//! for the sync word (both polarities), the length and the CRC. Packets within 0.5 s of each other are joined into one message,
//! which is decrypted with the key when one is set (AES-256-GCM, replay guard) or read as plain text. Sending is not ported.

use super::proto::{self, BAUD, Key, MAX_MESSAGE, MESSAGE_GAP_SEC, ReplayGuard};
use crate::util::hex;
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

const CHAN_RATE: f64 = 200e3;
const CHAN_CUT_HZ: f64 = 65e3;
const MAX_BURST_SEC: f64 = 0.25;
const MIN_PREAMBLE_BITS: usize = 8;
const CHAT_MAX: usize = 300;

#[derive(Clone, Debug)]
pub struct Found {
    pub payload: Vec<u8>,
    pub crc_ok: bool,
    pub inverted: bool,
    pub end_bit: usize,
}

/// Packets in a stream of bit decisions: the sync word after alternating preamble bits, a length that fits, the CRC.
pub fn find_packets(bits: &[u8]) -> Vec<Found> {
    let mut out = Vec::new();
    let sync = u16::from_be_bytes(proto::SYNC);
    let mut p = MIN_PREAMBLE_BITS;
    while p + 16 + 24 <= bits.len() {
        let v = bits[p..p + 16].iter().fold(0u16, |v, &b| v << 1 | b as u16);
        let inv = v == !sync;
        if v != sync && !inv {
            p += 1;
            continue;
        }
        let flaws = (p - MIN_PREAMBLE_BITS + 1..p)
            .filter(|&i| bits[i] == bits[i - 1])
            .count();
        if flaws > 1 {
            p += 1;
            continue;
        }
        let q = p + 16;
        let octet = |k: usize| (0..8).fold(0u8, |b, i| b << 1 | (bits[q + k * 8 + i] ^ inv as u8));
        let len = octet(0) as usize;
        if len == 0 || len > 61 || q + (len + 3) * 8 > bits.len() {
            p += 1;
            continue;
        }
        let body: Vec<u8> = (0..=len).map(octet).collect();
        let crc = u16::from_be_bytes([octet(len + 1), octet(len + 2)]);
        let f = Found {
            crc_ok: proto::crc16(&body) == crc,
            inverted: inv,
            payload: body[1..].to_vec(),
            end_bit: q + (len + 3) * 8,
        };
        let ok = f.crc_ok;
        let end = f.end_bit;
        out.push(f);
        p = if ok { end } else { p + 1 };
    }
    out
}

#[derive(Clone, Debug)]
struct ChatLine {
    sec: f64,
    kind: u8,
    text: String,
    hex: String,
    packets: usize,
    level: f32,
    snr: f32,
    cfo: f64,
    run_id: u64,
    counter: u32,
}

pub struct FlipperReceiver {
    id: ModeId,
    rate: f64,
    // front end
    d: usize,
    chan_rate: f64,
    taps: Vec<f32>,
    ring: Vec<Complex32>,
    rpos: usize,
    dcount: usize,
    pe: f32,
    nz: f32,
    nz_init: u32,
    above: u32,
    below: u32,
    nz_min: f32,
    init_rise: u32,
    in_burst: bool,
    hist: Vec<Complex32>,
    hpos: usize,
    hfill: usize,
    cur: Vec<Complex32>,
    s0: usize,
    nz_at_start: f32,
    n_chan: u64,
    // the message being joined
    pending: Vec<u8>,
    pending_packets: usize,
    last_packet: f64,
    pend_level: f32,
    pend_snr: f32,
    pend_cfo: f64,
    // results
    ok: u64,
    bad: u64,
    bursts: u64,
    messages: u64,
    decrypted: u64,
    unreadable: u64,
    replays: u64,
    last_good: f64,
    snr_ema: f32,
    snr_init: bool,
    level: f32,
    cfo: f64,
    chat: VecDeque<ChatLine>,
    key: Option<Key>,
    key_text: String,
    password: String,
    guard: ReplayGuard,
    new_lines: Vec<usize>,
}

impl FlipperReceiver {
    pub fn new(id: ModeId, rate: f64) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            CHAN_RATE
        };
        let mut r = FlipperReceiver {
            id,
            rate,
            d: 1,
            chan_rate: CHAN_RATE,
            taps: Vec::new(),
            ring: Vec::new(),
            rpos: 0,
            dcount: 0,
            pe: 0.0,
            nz: 0.0,
            nz_init: 0,
            above: 0,
            below: 0,
            nz_min: 0.0,
            init_rise: 0,
            in_burst: false,
            hist: Vec::new(),
            hpos: 0,
            hfill: 0,
            cur: Vec::new(),
            s0: 0,
            nz_at_start: 0.0,
            n_chan: 0,
            pending: Vec::new(),
            pending_packets: 0,
            last_packet: -1e9,
            pend_level: -200.0,
            pend_snr: 0.0,
            pend_cfo: 0.0,
            ok: 0,
            bad: 0,
            bursts: 0,
            messages: 0,
            decrypted: 0,
            unreadable: 0,
            replays: 0,
            last_good: -1e9,
            snr_ema: 0.0,
            snr_init: false,
            level: -200.0,
            cfo: 0.0,
            chat: VecDeque::new(),
            key: None,
            key_text: String::new(),
            password: String::new(),
            guard: ReplayGuard::default(),
            new_lines: Vec::new(),
        };
        r.rebuild();
        r
    }

    fn rebuild(&mut self) {
        let fs = self.rate;
        self.d = ((fs / CHAN_RATE).round() as usize).max(1);
        self.chan_rate = fs / self.d as f64;
        let n = 12 * self.d + 1;
        let fc = CHAN_CUT_HZ.min(0.45 * self.chan_rate) / fs;
        let mut taps = vec![0f32; n];
        let mut sum = 0.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let x = i as f64 - (n - 1) as f64 / 2.0;
            let s = if x == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * x).sin() / (PI * x)
            };
            let w = 0.54 - 0.46 * (2.0 * PI * i as f64 / (n - 1) as f64).cos();
            *t = (s * w) as f32;
            sum += s * w;
        }
        taps.iter_mut().for_each(|t| *t = (*t as f64 / sum) as f32);
        self.taps = taps;
        self.ring = vec![Complex32::new(0.0, 0.0); n];
        self.rpos = 0;
        self.dcount = 0;
        self.pe = 0.0;
        self.nz = 0.0;
        self.nz_min = 0.0;
        self.init_rise = 0;
        self.nz_init = 0;
        self.above = 0;
        self.below = 0;
        self.in_burst = false;
        self.hist = vec![Complex32::new(0.0, 0.0); 256];
        self.hpos = 0;
        self.hfill = 0;
        self.cur.clear();
        self.n_chan = 0;
    }

    fn now(&self) -> f64 {
        self.n_chan as f64 / self.chan_rate
    }

    fn burst_done(&mut self) {
        let fs = self.chan_rate;
        let cur = std::mem::take(&mut self.cur);
        let l = cur.len();
        let sps = fs / BAUD;
        if l < (40.0 * sps) as usize {
            return;
        }
        let mut d = vec![0f32; l];
        for i in 1..l {
            d[i] = ((cur[i] * cur[i - 1].conj()).arg() as f64 * fs / (2.0 * PI)) as f32;
        }
        let a = self.s0 + (0.0004 * fs) as usize;
        let e = if l > 80 { l - 60 } else { l };
        if e <= a + (30.0 * sps) as usize {
            return;
        }
        let mut srt: Vec<f32> = d[a..e].to_vec();
        let i10 = srt.len() / 10;
        let i90 = srt.len() * 9 / 10;
        srt.select_nth_unstable_by(i10, |x, y| x.total_cmp(y));
        let lo = srt[i10];
        srt.select_nth_unstable_by(i90, |x, y| x.total_cmp(y));
        let hi = srt[i90];
        let cfo = 0.5 * (lo as f64 + hi as f64);
        d.iter_mut().for_each(|v| *v = (*v as f64 - cfo) as f32);
        let pw: f64 = cur[a..e].iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / (e - a) as f64;
        let level = (10.0 * (pw + 1e-20).log10()) as f32;
        let snr = (10.0
            * (pw / (self.nz_at_start as f64).max(1e-20) - 1.0)
                .max(1e-3)
                .log10()) as f32;
        let mut ps = vec![0f64; l + 1];
        for i in 0..l {
            ps[i + 1] = ps[i] + d[i] as f64;
        }
        let w = (sps * 0.8).floor().max(1.0) as usize;
        let m = |pos: f64| {
            let i = pos.round() as i64;
            if i < w as i64 || i >= l as i64 {
                return 0.0;
            }
            let i = i as usize;
            (ps[i] - ps[i - w]) / w as f64
        };
        let (mut best, mut bphi) = (-1.0, 0.0);
        let mut phi = 0.0;
        while phi < sps {
            let s: f64 = (1..=24)
                .map(|k| m(a as f64 + phi + k as f64 * sps).abs())
                .sum();
            if s > best {
                best = s;
                bphi = phi;
            }
            phi += 0.5;
        }
        let mut bits = Vec::new();
        let mut k = 0usize;
        loop {
            let pos = a as f64 + bphi + k as f64 * sps;
            if pos >= l as f64 - 1.0 {
                break;
            }
            bits.push((m(pos) > 0.0) as u8);
            k += 1;
        }
        let t = self.now();
        for f in find_packets(&bits) {
            if !f.crc_ok {
                self.bad += 1;
                continue;
            }
            self.ok += 1;
            self.last_good = t;
            self.cfo = cfo;
            self.level = level;
            self.snr_ema = if self.snr_init {
                0.8 * self.snr_ema + 0.2 * snr
            } else {
                snr
            };
            self.snr_init = true;
            if self.pending.is_empty() {
                self.pend_level = level;
                self.pend_snr = snr;
                self.pend_cfo = cfo;
            }
            self.pending.extend_from_slice(&f.payload);
            self.pending_packets += 1;
            self.last_packet = t;
            if self.pending.len() >= MAX_MESSAGE {
                self.finish_message();
            }
        }
    }

    fn finish_message(&mut self) {
        if self.pending.is_empty() {
            return;
        }
        let m = proto::decode_message(self.key.as_ref(), &self.pending);
        let mut c = ChatLine {
            sec: self.now(),
            kind: 4,
            text: String::new(),
            hex: hex(&self.pending, " "),
            packets: self.pending_packets,
            level: self.pend_level,
            snr: self.pend_snr,
            cfo: self.pend_cfo,
            run_id: 0,
            counter: 0,
        };
        if m.ok && m.encrypted {
            c.run_id = m.run_id;
            c.counter = m.counter;
            if self.guard.accept(m.run_id, m.counter) {
                c.kind = 1;
                self.decrypted += 1;
            } else {
                c.kind = 3;
                self.replays += 1;
            }
            c.text = m.text;
        } else if m.ok {
            c.kind = 0;
            c.text = m.text;
        } else if m.looks_encrypted {
            c.kind = 2;
            self.unreadable += 1;
        }
        self.messages += 1;
        if self.chat.len() >= CHAT_MAX {
            self.chat.pop_front();
            self.new_lines
                .iter_mut()
                .for_each(|i| *i = i.saturating_sub(1));
        }
        self.chat.push_back(c);
        self.new_lines.push(self.chat.len() - 1);
        self.pending.clear();
        self.pending_packets = 0;
    }

    fn push(&mut self, x: Complex32) {
        let n = self.taps.len();
        let x = if x.re.is_finite() && x.im.is_finite() {
            x
        } else {
            Complex32::new(0.0, 0.0)
        };
        self.ring[self.rpos] = x;
        self.rpos = if self.rpos + 1 == n { 0 } else { self.rpos + 1 };
        self.dcount += 1;
        if self.dcount < self.d {
            return;
        }
        self.dcount = 0;
        let (mut re, mut im) = (0f32, 0f32);
        let mut k = self.rpos;
        for t in &self.taps {
            let v = self.ring[k];
            re += v.re * t;
            im += v.im * t;
            k = if k + 1 == n { 0 } else { k + 1 };
        }
        let y = Complex32::new(re, im);
        self.n_chan += 1;
        let p = re * re + im * im;
        let p = if p.is_finite() { p.min(1e30) } else { 0.0 };
        self.pe += 0.2 * (p - self.pe);
        if self.nz_init < 2000 {
            self.nz_min = if self.nz_init == 0 {
                self.pe
            } else {
                self.nz_min.min(self.pe)
            };
            self.init_rise = if self.nz_init > 20 && self.pe > 30.0 * self.nz_min + 1e-9 {
                self.init_rise + 1
            } else {
                0
            };
            if self.init_rise >= 6 {
                self.nz_init = 2000;
            } else if self.init_rise == 0 {
                self.nz_init += 1;
                self.nz += (self.pe - self.nz) / self.nz_init as f32;
            } else {
                self.nz_init += 1;
            }
        }
        self.nz = self.nz.max(1e-10);
        if !self.in_burst {
            if self.pe < 3.0 * self.nz {
                self.nz += 0.002 * (self.pe - self.nz);
            }
            let hl = self.hist.len();
            self.hist[self.hpos] = y;
            self.hpos = (self.hpos + 1) % hl;
            self.hfill = (self.hfill + 1).min(hl);
            if self.nz_init >= 2000 && self.pe > 6.0 * self.nz {
                self.above += 1;
            } else {
                self.above = 0;
            }
            if self.above >= 6 {
                self.in_burst = true;
                self.below = 0;
                self.nz_at_start = self.nz;
                let pre = self.hfill.min(100);
                self.cur.clear();
                for j in 0..pre {
                    self.cur.push(self.hist[(self.hpos + hl - pre + j) % hl]);
                }
                self.s0 = pre.saturating_sub(12);
            }
        } else {
            self.cur.push(y);
            if self.pe < 2.5 * self.nz_at_start {
                self.below += 1;
            } else {
                self.below = 0;
            }
            if self.below >= 80 || self.cur.len() as f64 > MAX_BURST_SEC * self.chan_rate {
                self.in_burst = false;
                self.above = 0;
                self.hfill = 0;
                self.bursts += 1;
                self.burst_done();
                self.cur.clear();
            }
        }
        if !self.pending.is_empty() && self.now() - self.last_packet > MESSAGE_GAP_SEC {
            self.finish_message();
        }
    }

    fn kind_name(k: u8) -> &'static str {
        match k {
            0 => "plain",
            1 => "decrypted",
            2 => "encrypted (no key or another key)",
            3 => "replay dropped",
            _ => "not text",
        }
    }

    fn line_text(c: &ChatLine) -> String {
        match c.kind {
            0 | 1 => proto::display_text(&c.text),
            2 => "(an encrypted message that this key does not open)".into(),
            3 => format!(
                "(a repeated encrypted message: {})",
                proto::display_text(&c.text)
            ),
            _ => format!("(not text: {})", c.hex),
        }
    }
}

impl Receiver for FlipperReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.push(x);
        }
        if self.new_lines.is_empty() {
            return;
        }
        let mut text = String::new();
        for i in std::mem::take(&mut self.new_lines) {
            let Some(c) = self.chat.get(i) else { continue };
            let t = Self::line_text(c);
            text.push_str(&t);
            text.push('\n');
            let mut d = Decode::new(self.id, t)
                .field("kind", Self::kind_name(c.kind))
                .field("packets", c.packets)
                .field("level_dbfs", format!("{:.1}", c.level))
                .field("snr_db", format!("{:.1}", c.snr))
                .field("cfo_hz", format!("{:.0}", c.cfo))
                .field("octets", c.hex.len().div_ceil(3));
            if c.kind == 1 || c.kind == 3 {
                d = d
                    .field("run_id", format!("{:016X}", c.run_id))
                    .field("counter", c.counter);
            }
            if c.kind >= 2 {
                d = d.field("hex", &c.hex);
            }
            out.decodes.push(d);
        }
        out.text.push(TextOut {
            channel: "chat".into(),
            text,
        });
        out.tables.push(TableOut {
            key: "chat".into(),
            title: "Chat".into(),
            columns: [
                "Time s",
                "Line",
                "Kind",
                "Packets",
                "Level dBFS",
                "SNR dB",
                "Offset Hz",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .chat
                .iter()
                .rev()
                .map(|c| {
                    vec![
                        format!("{:.1}", c.sec),
                        Self::line_text(c),
                        Self::kind_name(c.kind).into(),
                        c.packets.to_string(),
                        format!("{:.1}", c.level),
                        format!("{:.1}", c.snr),
                        format!("{:.0}", c.cfo),
                    ]
                })
                .collect(),
        });
    }

    fn status(&self) -> RxStatus {
        let text = if self.ok == 0 {
            format!("listening, {} bursts", self.bursts)
        } else {
            format!(
                "{} messages ({} decrypted, {} not readable, {} replays), {} packets ({} CRC failed), {}",
                self.messages,
                self.decrypted,
                self.unreadable,
                self.replays,
                self.ok,
                self.bad,
                if self.key.is_some() {
                    "key set"
                } else {
                    "no key"
                }
            )
        };
        RxStatus {
            locked: self.now() - self.last_good < 5.0,
            level_db: self.level,
            snr_db: self.snr_init.then_some(self.snr_ema),
            text,
            decodes: self.messages,
        }
    }

    fn reset(&mut self) {
        self.finish_message();
        self.rebuild();
        self.last_good = -1e9;
        self.last_packet = -1e9;
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::text(
                "password",
                "Chat password (the key is its SHA-256)",
                &self.password,
            ),
            Param::text("key", "Chat key (64 hex digits)", &self.key_text),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "password" => {
                self.password = value.to_string();
                self.key_text.clear();
                self.key = (!value.is_empty()).then(|| proto::key_from_password(value));
                Ok(())
            }
            "key" => {
                if value.trim().is_empty() {
                    self.key = None;
                    self.key_text.clear();
                    return Ok(());
                }
                let k = proto::key_from_hex(value)
                    .ok_or_else(|| Error::Format("the key is 64 hex digits".into()))?;
                self.key = Some(k);
                self.key_text = value.to_string();
                self.password.clear();
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
