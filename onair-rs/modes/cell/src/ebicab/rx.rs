// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EBICab / Eurobalise up-link receiver: the channel centred on 4.234 MHz, a 900 kHz low-pass, an FM discriminator,
//! a burst detector on the power, a slicer with a tracked mid level and a bit clock that nudges on transitions, then
//! the streaming telegram search of `proto`. Bursts without a telegram are listed with their length and first bits.

use super::EBICAB;
use super::proto::{BIT_RATE, FREQ_ONE_HZ, FREQ_ZERO_HZ, Stream, Telegram};
use crate::util::{clean, db};
use onair_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::f64::consts::PI;

const LOWPASS_HZ: f64 = 900e3;
const DEV_HZ: f32 = (0.5 * (FREQ_ONE_HZ - FREQ_ZERO_HZ)) as f32;
const TELEGRAMS_MAX: usize = 200;
const BURSTS_MAX: usize = 100;
const BALISES_MAX: usize = 100;

#[derive(Clone, Debug)]
struct TelegramRow {
    time: f64,
    t: Telegram,
    repeats: u32,
    snr: f32,
}

#[derive(Clone, Debug)]
struct BurstRow {
    time: f64,
    dur_us: f64,
    bits: usize,
    head: String,
    hint: &'static str,
}

#[derive(Clone, Debug, Default)]
struct Balise {
    nid_c: i32,
    nid_bg: i32,
    n_pig: i32,
    n_total: i32,
    m_version: i32,
    count: u64,
}

pub struct EbicabReceiver {
    r2: f64,
    sps: f64,
    taps: Vec<f32>,
    hist: Vec<Complex32>,
    hpos: usize,
    prev: Complex32,
    n_out: u64,
    box_: Vec<f32>,
    bpos: usize,
    bsum: f64,
    hi: f32,
    lo: f32,
    ph: f32,
    prev_lev: bool,
    pe: f32,
    nf: f32,
    nf_init: bool,
    in_burst: bool,
    below: i32,
    burst_start: u64,
    burst_id: u64,
    burst_bits: Vec<u8>,
    tel_in_burst: u32,
    mid_sum: f64,
    mid_n: u64,
    burst_snr: f32,
    stream: Stream,
    telegrams: Vec<TelegramRow>,
    bursts: Vec<BurstRow>,
    balises: Vec<Balise>,
    last_burst_for_tel: u64,
    ok: u64,
    bad: u64,
    n_bursts: u64,
    n_long: u64,
    n_short: u64,
    last_rate: f64,
    last_cfo: f64,
    pow_acc: f64,
    pow_n: u64,
    level: f32,
    last_tel_sec: f64,
    dirty: bool,
}

fn bits_hex(b: &[u8], max_bits: usize) -> String {
    b[..b.len().min(max_bits)]
        .chunks(4)
        .map(|c| {
            let v = (0..4).fold(0u8, |v, j| (v << 1) | c.get(j).copied().unwrap_or(0));
            char::from_digit(v as u32, 16)
                .unwrap_or('0')
                .to_ascii_uppercase()
        })
        .collect()
}

impl EbicabReceiver {
    pub fn new(rate: f64) -> EbicabReceiver {
        let rate = if rate.is_finite() && rate >= 2e6 {
            rate
        } else {
            4e6
        };
        let n = ((3.5 * rate / 700e3) as usize) | 1;
        let fc = LOWPASS_HZ / rate;
        let mut taps: Vec<f64> = (0..n)
            .map(|i| {
                let x = i as f64 - (n - 1) as f64 / 2.0;
                let s = if x == 0.0 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * x).sin() / (PI * x)
                };
                s * (0.54 - 0.46 * (2.0 * PI * i as f64 / (n - 1) as f64).cos())
            })
            .collect();
        let sum: f64 = taps.iter().sum();
        taps.iter_mut().for_each(|t| *t /= sum);
        let sps = rate / BIT_RATE;
        EbicabReceiver {
            r2: rate,
            sps,
            taps: taps.iter().map(|&t| t as f32).collect(),
            hist: vec![Complex32::new(0.0, 0.0); 2 * n],
            hpos: 0,
            prev: Complex32::new(1.0, 0.0),
            n_out: 0,
            box_: vec![0.0; (sps * 0.5).round().max(1.0) as usize],
            bpos: 0,
            bsum: 0.0,
            hi: DEV_HZ,
            lo: -DEV_HZ,
            ph: -0.5,
            prev_lev: false,
            pe: 0.0,
            nf: 0.0,
            nf_init: false,
            in_burst: false,
            below: 0,
            burst_start: 0,
            burst_id: 0,
            burst_bits: Vec::new(),
            tel_in_burst: 0,
            mid_sum: 0.0,
            mid_n: 0,
            burst_snr: 0.0,
            stream: Stream::new(),
            telegrams: Vec::new(),
            bursts: Vec::new(),
            balises: Vec::new(),
            last_burst_for_tel: u64::MAX,
            ok: 0,
            bad: 0,
            n_bursts: 0,
            n_long: 0,
            n_short: 0,
            last_rate: 0.0,
            last_cfo: 0.0,
            pow_acc: 0.0,
            pow_n: 0,
            level: -200.0,
            last_tel_sec: -1e9,
            dirty: false,
        }
    }

    fn now(&self) -> f64 {
        self.n_out as f64 / self.r2
    }

    fn end_burst(&mut self) {
        self.in_burst = false;
        let trim = (self.below as f64 / self.sps).round() as usize;
        let keep = self.burst_bits.len().saturating_sub(trim);
        self.burst_bits.truncate(keep);
        let dur =
            (self.n_out - self.burst_start).saturating_sub(self.below as u64) as f64 / self.r2;
        let bits = self.burst_bits.len();
        if self.tel_in_burst == 0 && bits >= 24 {
            self.bad += 1;
            let hint = match bits {
                26..=40 => "about the length of an EBICab 700 telegram (32 bits)",
                235..=275 => "about the length of an EBICab 900 telegram (255 bits)",
                300..=360 => "short Eurobalise telegram length, but no valid telegram (errors?)",
                900.. => "long Eurobalise telegram length, but no valid telegram (errors?)",
                _ => "",
            };
            if self.bursts.len() >= BURSTS_MAX {
                self.bursts.remove(0);
            }
            self.bursts.push(BurstRow {
                time: self.now(),
                dur_us: dur * 1e6,
                bits,
                head: bits_hex(&self.burst_bits, 256),
                hint,
            });
            self.dirty = true;
        }
        if bits >= 24 && dur > 0.0 {
            self.last_rate = bits as f64 / dur;
        }
        if self.mid_n > 0 {
            self.last_cfo = self.mid_sum / self.mid_n as f64;
        }
    }

    fn on_telegram(&mut self, out: &mut RxOutput) {
        let t = self.stream.last.clone();
        self.ok += 1;
        if t.long_fmt {
            self.n_long += 1;
        } else {
            self.n_short += 1;
        }
        self.tel_in_burst += 1;
        self.last_tel_sec = self.now();
        self.dirty = true;
        if self.last_burst_for_tel == self.burst_id
            && let Some(last) = self.telegrams.last_mut()
            && last.t.hex == t.hex
            && last.t.long_fmt == t.long_fmt
        {
            last.repeats += 1;
            return;
        }
        self.last_burst_for_tel = self.burst_id;
        let h = t.header;
        let mut d = Decode::new(
            EBICAB,
            format!(
                "Eurobalise {} telegram NID_C {} NID_BG {} N_PIG {}",
                if t.long_fmt { "long" } else { "short" },
                h.nid_c,
                h.nid_bg,
                h.n_pig
            ),
        )
        .field("format", if t.long_fmt { "long" } else { "short" })
        .field("inverted", t.inverted)
        .field("nid_c", h.nid_c)
        .field("nid_bg", h.nid_bg)
        .field("n_pig", h.n_pig)
        .field("n_total", h.n_total)
        .field("m_version", h.m_version)
        .field("q_updown", h.q_updown)
        .field("q_link", h.q_link)
        .field("m_dup", h.m_dup)
        .field("m_mcount", h.m_mcount)
        .field("scrambling", t.scrambling);
        for (i, p) in t.packets.iter().enumerate() {
            d = d.field(format!("packet{i}"), &p.text);
        }
        d = d
            .field("user_bits", &t.hex)
            .field("snr_db", format!("{:.1}", self.burst_snr));
        out.decodes.push(d);
        if h.valid {
            let idx = self
                .balises
                .iter()
                .position(|b| b.nid_c == h.nid_c && b.nid_bg == h.nid_bg && b.n_pig == h.n_pig);
            let i = match idx {
                Some(i) => i,
                None => {
                    if self.balises.len() >= BALISES_MAX {
                        self.balises.remove(0);
                    }
                    self.balises.push(Balise {
                        nid_c: h.nid_c,
                        nid_bg: h.nid_bg,
                        n_pig: h.n_pig,
                        ..Balise::default()
                    });
                    self.balises.len() - 1
                }
            };
            let b = &mut self.balises[i];
            b.n_total = h.n_total;
            b.m_version = h.m_version;
            b.count += 1;
        }
        if self.telegrams.len() >= TELEGRAMS_MAX {
            self.telegrams.remove(0);
        }
        self.telegrams.push(TelegramRow {
            time: self.now(),
            t,
            repeats: 1,
            snr: self.burst_snr,
        });
    }

    fn snr_of(&self) -> f32 {
        10.0 * (self.pe / self.nf.max(1e-20) - 1.0).max(1e-3).log10()
    }

    fn sample(&mut self, y: Complex32, out: &mut RxOutput) {
        let d = ((y * self.prev.conj()).arg() as f64 * self.r2 / (2.0 * PI)) as f32;
        self.prev = y;
        let p = y.norm_sqr();
        self.pow_acc += p as f64;
        self.pow_n += 1;
        self.pe += (p - self.pe) * 0.05;
        if !self.nf_init {
            self.nf = self.pe;
            if self.n_out > 2000 {
                self.nf_init = true;
            }
        } else if self.pe < self.nf {
            self.nf += (self.pe - self.nf) * 0.01;
        } else {
            self.nf += (self.pe - self.nf) * 1e-5;
        }
        let on = 8.0 * self.nf + 1e-12;
        let off = 4.0 * self.nf + 1e-12;
        if !self.in_burst {
            if self.nf_init && self.pe > on {
                self.in_burst = true;
                self.below = 0;
                self.burst_start = self.n_out;
                self.burst_id += 1;
                self.tel_in_burst = 0;
                self.burst_bits.clear();
                self.mid_sum = 0.0;
                self.mid_n = 0;
                self.stream.reset();
                self.hi = DEV_HZ;
                self.lo = -DEV_HZ;
                self.ph = -0.5;
                self.prev_lev = false;
                self.box_.iter_mut().for_each(|b| *b = 0.0);
                self.bsum = 0.0;
                self.burst_snr = self.snr_of();
                self.n_bursts += 1;
            }
            return;
        }
        if self.pe < off {
            self.below += 1;
            if self.below >= (30e-6 * self.r2) as i32 {
                self.end_burst();
                return;
            }
        } else {
            self.below = 0;
        }
        self.burst_snr = 0.98 * self.burst_snr + 0.02 * self.snr_of();
        self.bsum += (d - self.box_[self.bpos]) as f64;
        self.box_[self.bpos] = d;
        self.bpos = (self.bpos + 1) % self.box_.len();
        let v = (self.bsum / self.box_.len() as f64) as f32;
        let dec = (1.0 / (self.sps * 40.0)) as f32;
        if v > self.hi {
            self.hi = v;
        } else {
            self.hi += (v - self.hi) * dec;
        }
        if v < self.lo {
            self.lo = v;
        } else {
            self.lo += (v - self.lo) * dec;
        }
        self.hi = self.hi.min(3.0 * DEV_HZ);
        self.lo = self.lo.max(-3.0 * DEV_HZ);
        let mid = 0.5 * (self.hi + self.lo);
        self.mid_sum += mid as f64;
        self.mid_n += 1;
        let lev = v > mid;
        if lev != self.prev_lev {
            self.ph *= 0.75;
        }
        self.prev_lev = lev;
        self.ph += (1.0 / self.sps) as f32;
        if self.ph >= 0.5 {
            self.ph -= 1.0;
            let b = u8::from(lev);
            if self.burst_bits.len() < 1 << 20 {
                self.burst_bits.push(b);
            }
            if self.stream.bit(b) {
                self.on_telegram(out);
            }
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        out.tables.push(TableOut {
            key: "balises".into(),
            title: "Balises".into(),
            columns: [
                "NID_C",
                "NID_BG",
                "N_PIG",
                "N_TOTAL",
                "M_VERSION",
                "Telegrams",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .balises
                .iter()
                .rev()
                .map(|b| {
                    vec![
                        b.nid_c.to_string(),
                        b.nid_bg.to_string(),
                        b.n_pig.to_string(),
                        b.n_total.to_string(),
                        b.m_version.to_string(),
                        b.count.to_string(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "telegrams".into(),
            title: "Telegrams".into(),
            columns: [
                "Time s",
                "Format",
                "NID_C",
                "NID_BG",
                "N_PIG",
                "Repeats",
                "SNR dB",
                "Packets",
                "User bits",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .telegrams
                .iter()
                .rev()
                .map(|r| {
                    vec![
                        format!("{:.3}", r.time),
                        if r.t.long_fmt { "long" } else { "short" }.into(),
                        r.t.header.nid_c.to_string(),
                        r.t.header.nid_bg.to_string(),
                        r.t.header.n_pig.to_string(),
                        r.repeats.to_string(),
                        format!("{:.1}", r.snr),
                        r.t.packets
                            .iter()
                            .map(|p| p.text.as_str())
                            .collect::<Vec<_>>()
                            .join("; "),
                        r.t.hex.clone(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "bursts".into(),
            title: "Bursts without a telegram".into(),
            columns: ["Time s", "Length us", "Bits", "Hint", "First bits"]
                .map(String::from)
                .to_vec(),
            rows: self
                .bursts
                .iter()
                .rev()
                .map(|b| {
                    vec![
                        format!("{:.3}", b.time),
                        format!("{:.0}", b.dur_us),
                        b.bits.to_string(),
                        b.hint.to_string(),
                        b.head.clone(),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for EbicabReceiver {
    fn mode(&self) -> ModeId {
        EBICAB
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let n = self.taps.len();
        for &x in iq {
            let m = clean(x);
            self.hist[self.hpos] = m;
            self.hist[self.hpos + n] = m;
            self.hpos = (self.hpos + 1) % n;
            let w = &self.hist[self.hpos..self.hpos + n];
            let mut acc = Complex32::new(0.0, 0.0);
            for (t, s) in self.taps.iter().zip(w) {
                acc += s * *t;
            }
            self.n_out += 1;
            self.sample(acc, out);
        }
        if self.pow_n > 100_000 {
            self.level = db(self.pow_acc / self.pow_n as f64) as f32;
            self.pow_acc = 0.0;
            self.pow_n = 0;
        }
        if self.dirty {
            self.dirty = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.now() - self.last_tel_sec < 30.0,
            level_db: self.level,
            snr_db: Some(self.burst_snr),
            text: format!(
                "{} bursts, {} telegrams ({} long, {} short), {} bursts without one, rate {:.0} bit/s, offset {:.0} Hz",
                self.n_bursts,
                self.ok,
                self.n_long,
                self.n_short,
                self.bad,
                self.last_rate,
                self.last_cfo
            ),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        let (t, b, bl) = (
            std::mem::take(&mut self.telegrams),
            std::mem::take(&mut self.bursts),
            std::mem::take(&mut self.balises),
        );
        *self = EbicabReceiver::new(self.r2);
        (self.telegrams, self.bursts, self.balises) = (t, b, bl);
    }
}
