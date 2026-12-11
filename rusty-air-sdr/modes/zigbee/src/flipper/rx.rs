// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Flipper Zero Sub-GHz chat receiver. Port of core/src/esubghz/esubghz_rx.cpp: the channel (at 0 Hz in the input) is
//! low-passed and decimated to about 200 ksps; an energy detector marks each packet's burst, which is FM demodulated, corrected
//! for the carrier offset (the middle of the two FSK frequencies), sampled at the bit timing found on the preamble and searched
//! for the sync word (both polarities), the length and the CRC. Packets within 0.5 s of each other are joined into one message,
//! which is decrypted with the key when one is set (AES-256-GCM, replay guard) or read as plain text. Sending is not ported.

use super::proto::{self, BAUD, Key, MAX_MESSAGE, MESSAGE_GAP_SEC, ReplayGuard};
use crate::util::hex;
use rusty_air_sdr_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
    TextOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

mod demod;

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
