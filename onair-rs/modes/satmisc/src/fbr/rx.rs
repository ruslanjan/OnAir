// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Fleet Broadcast monitor (port of `core/src/fbr/fbr_rx.cpp`); see [`super`] for what is public and what is not.
//!
//! Chain: mix by the tracked carrier offset, integrate-and-dump by D = round(rate / 19200) to about 19.2 kHz (16 samples
//! per symbol); acquisition: square the baseband (BPSK loses its phase, the carrier shows as a line at twice its
//! offset), a Hann FFT of 8192 samples finds the line; symbol clock: the energy of a BPSK signal with transitions has a
//! line at the symbol rate, its phase gives the symbol centre and a first-order loop pulls the sampling instants to it;
//! bits: a box integral over one symbol, differential detection (a bit 1 is a phase change), a frequency loop on the
//! decisions; frames: every 1024 bits the last 4096 are cut into 16 columns and each is classified. The one column
//! that repeats (period 3 .. 64 frames, 80% agreement) is taken for channel 0.

use super::*;
use crate::common::{FwdFft, clean, db};
use num_complex::Complex64;
use onair_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, RxOutput, RxStatus, TableOut, TextOut,
};
use std::collections::VecDeque;
use std::f64::consts::PI;

const ID: ModeId = ModeId("fleet_broadcast_uhf_satcom");
const FS_TARGET: f64 = 19200.0;
const ACQ_N: usize = 8192;
const BIT_WINDOW: usize = 4096;
const BIT_MIN: usize = 2048;
const ANALYSE_EVERY: u64 = 1024;
const TIMING_THRESH: f64 = 0.015;
const FRAMES_SHOWN: usize = 24;
const PUB_SEC: f64 = 0.5;
const RS: usize = 64;

/// What one of the 16 time-division channels looks like. Only the bit pattern is classified.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FbrChannel {
    /// 'S' repeating pattern (the sync channel), 'r' reversals, 'i' idle, 'e' random-looking, '-' not enough data.
    pub cls: char,
    pub activity: f32,
    pub period: usize,
    pub ones: f32,
    /// The last 64 bits as hex, oldest first.
    pub hex: String,
}

fn hex64(col: &[u8]) -> String {
    let n = col.len();
    let k = n.min(64);
    let pad = (4 - k % 4) % 4;
    let mut s = String::new();
    let (mut v, mut nb) = (0u32, pad);
    for &b in &col[n - k..] {
        v = (v << 1) | u32::from(b);
        nb += 1;
        if nb == 4 {
            s.push(char::from_digit(v & 15, 16).unwrap_or('0'));
            v = 0;
            nb = 0;
        }
    }
    s
}

pub struct FbrRx {
    rate: f64,
    center: f64,
    invert: bool,
    d: usize,
    fs: f64,
    sps: f64,
    box_count: usize,
    box_acc: Complex64,
    mix_ph: Complex64,
    mix_rot: Complex64,
    mix_n: u32,
    cfo: f64,
    level: f64,
    acq: Vec<Complex32>,
    fft: FwdFft,
    bring: [Complex64; RS],
    yring: [Complex64; RS],
    n_cur: u64,
    x_acc: Complex64,
    x_ph: Complex64,
    x_rot: Complex64,
    s0: f64,
    x_decay: f64,
    t_strobe: f64,
    strobe_on: bool,
    ppm_acc: f64,
    prev_s: Complex64,
    have_prev: bool,
    abs_re: f64,
    im_sq: f64,
    since_acq: u64,
    bad_timing: u64,
    bits: VecDeque<u8>,
    bit_count: u64,
    since_analysis: u64,
    frame_base: u64,
    sync_col: Option<usize>,
    lost_count: u32,
    n_in: u64,
    next_pub: u64,
    // shown
    pub state: u8,
    tone_db: f32,
    symbols: u64,
    framed: bool,
    ambiguous: bool,
    sync_period: usize,
    sync_quality: u32,
    frames: u64,
    blocks_bad: u64,
    status: String,
    ch: Vec<FbrChannel>,
    frame_log: Vec<String>,
    events: String,
    decodes: Vec<Decode>,
}

impl Default for FbrRx {
    fn default() -> Self {
        Self::new(76_800.0)
    }
}

impl FbrRx {
    pub fn new(rate: f64) -> FbrRx {
        let rate = if rate.is_finite() && rate >= 38_400.0 {
            rate
        } else {
            76_800.0
        };
        let d = ((rate / FS_TARGET).round() as usize).max(1);
        let fs = rate / d as f64;
        let sps = fs / BAUD;
        FbrRx {
            rate,
            center: 250.45e6,
            invert: false,
            d,
            fs,
            sps,
            box_count: 0,
            box_acc: Complex64::new(0.0, 0.0),
            mix_ph: Complex64::new(1.0, 0.0),
            mix_rot: Complex64::new(1.0, 0.0),
            mix_n: 0,
            cfo: 0.0,
            level: 0.0,
            acq: Vec::with_capacity(ACQ_N),
            fft: FwdFft::new(ACQ_N),
            bring: [Complex64::new(0.0, 0.0); RS],
            yring: [Complex64::new(0.0, 0.0); RS],
            n_cur: 0,
            x_acc: Complex64::new(0.0, 0.0),
            x_ph: Complex64::new(1.0, 0.0),
            x_rot: Complex64::from_polar(1.0, -2.0 * PI / sps),
            s0: 0.0,
            x_decay: 1.0 - 1.0 / (0.5 * fs),
            t_strobe: -1.0,
            strobe_on: false,
            ppm_acc: 0.0,
            prev_s: Complex64::new(0.0, 0.0),
            have_prev: false,
            abs_re: 0.0,
            im_sq: 0.0,
            since_acq: 0,
            bad_timing: 0,
            bits: VecDeque::new(),
            bit_count: 0,
            since_analysis: 0,
            frame_base: 0,
            sync_col: None,
            lost_count: 0,
            n_in: 0,
            next_pub: 0,
            state: 0,
            tone_db: 0.0,
            symbols: 0,
            framed: false,
            ambiguous: false,
            sync_period: 0,
            sync_quality: 0,
            frames: 0,
            blocks_bad: 0,
            status: String::new(),
            ch: vec![
                FbrChannel {
                    cls: '-',
                    ..FbrChannel::default()
                };
                CHANNELS
            ],
            frame_log: Vec::new(),
            events: String::new(),
            decodes: Vec::new(),
        }
    }

    pub fn channels(&self) -> &[FbrChannel] {
        &self.ch
    }
    pub fn framed(&self) -> bool {
        self.framed
    }
    pub fn sync_period(&self) -> usize {
        self.sync_period
    }
    pub fn offset_hz(&self) -> f64 {
        self.cfo
    }
    pub fn clock_ppm(&self) -> f64 {
        -self.ppm_acc
    }
    pub fn status_line(&self) -> String {
        self.status.clone()
    }
    pub fn snr_db(&self) -> f32 {
        if self.state >= 2 && self.im_sq > 0.0 {
            db(self.abs_re * self.abs_re / self.im_sq) as f32
        } else {
            0.0
        }
    }

    fn time(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    fn say(&mut self, s: &str) {
        if self.events.len() < 32 * 1024 {
            self.events += &format!("{:8.1} s  {s}\n", self.time());
        }
    }

    fn set_mix(&mut self, f: f64) {
        self.mix_rot = Complex64::from_polar(1.0, -2.0 * PI * f / self.rate);
    }

    fn clear_bits(&mut self) {
        self.bits.clear();
        self.bit_count = 0;
        self.since_analysis = 0;
    }

    fn drop_to_acquire(&mut self, why: &str) {
        if self.state > 0 {
            self.say(why);
        }
        if self.framed {
            self.blocks_bad += 1;
        }
        self.state = 0;
        self.framed = false;
        self.ambiguous = false;
        self.sync_period = 0;
        self.sync_quality = 0;
        self.status.clear();
        self.ch = vec![
            FbrChannel {
                cls: '-',
                ..FbrChannel::default()
            };
            CHANNELS
        ];
        self.cfo = 0.0;
        self.set_mix(0.0);
        self.acq.clear();
        self.strobe_on = false;
        self.t_strobe = -1.0;
        self.x_acc = Complex64::new(0.0, 0.0);
        self.s0 = 0.0;
        self.have_prev = false;
        self.ppm_acc = 0.0;
        self.since_acq = 0;
        self.bad_timing = 0;
        self.clear_bits();
        self.sync_col = None;
        self.lost_count = 0;
    }

    fn acquire(&mut self) {
        let mut a: Vec<Complex32> = (0..ACQ_N)
            .map(|i| {
                self.acq[i]
                    * (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / ACQ_N as f64).cos()) as f32
            })
            .collect();
        self.acq.clear();
        self.fft.run(&mut a);
        let pw: Vec<f64> = a.iter().map(|v| f64::from(v.norm_sqr())).collect();
        let bin = self.fs / ACQ_N as f64;
        let n = ACQ_N as i64;
        let mut best: Option<usize> = None;
        let mut best_p = 0.0;
        for (i, &p) in pw.iter().enumerate() {
            let k = if (i as i64) < n / 2 {
                i as i64
            } else {
                i as i64 - n
            };
            if (k as f64 * bin / 2.0).abs() > MAX_CARRIER_HZ {
                continue;
            }
            if p > best_p {
                best_p = p;
                best = Some(i);
            }
        }
        let Some(best) = best else { return };
        let mut sorted = pw.clone();
        let mid = sorted.len() / 2;
        let (_, med, _) = sorted.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let med = med.max(1e-30);
        let ratio = db(best_p / (med * 1.443));
        if ratio < 17.0 {
            return;
        }
        let pm = pw[(best + ACQ_N - 1) % ACQ_N];
        let p0 = pw[best];
        let pp = pw[(best + 1) % ACQ_N];
        let den = pm - 2.0 * p0 + pp;
        let delta = if den < 0.0 {
            0.5 * (pm - pp) / den
        } else {
            0.0
        };
        let k = if (best as i64) < n / 2 {
            best as i64
        } else {
            best as i64 - n
        };
        self.cfo = (k as f64 + delta) * bin / 2.0;
        self.set_mix(self.cfo);
        self.tone_db = ratio as f32;
        self.state = 1;
        let msg = format!(
            "BPSK carrier at {:+.1} Hz, {ratio:.0} dB over the floor",
            self.cfo
        );
        self.say(&msg);
        self.since_acq = 0;
        self.bad_timing = 0;
        self.x_acc = Complex64::new(0.0, 0.0);
        self.s0 = 0.0;
        self.strobe_on = false;
        self.t_strobe = -1.0;
        self.have_prev = false;
        self.ppm_acc = 0.0;
        self.clear_bits();
    }

    fn on_base(&mut self, b: Complex64) {
        self.step(b);
        self.n_cur += 1;
        self.x_ph *= self.x_rot;
        self.x_ph *= 1.5 - 0.5 * self.x_ph.norm_sqr();
    }

    fn step(&mut self, b: Complex64) {
        let n_cur = self.n_cur;
        let idx = (n_cur % RS as u64) as usize;
        self.bring[idx] = b;
        let sps = self.sps;
        let l = sps.floor() as usize;
        let frac = sps - l as f64;
        let mut y = Complex64::new(0.0, 0.0);
        for k in 0..l.min(RS - 1) {
            y += self.bring[((n_cur + RS as u64 - k as u64) % RS as u64) as usize];
        }
        y += self.bring[((n_cur + RS as u64 - l.min(RS - 1) as u64) % RS as u64) as usize] * frac;
        self.yring[idx] = y / sps;

        if self.state == 0 {
            let s = b * b;
            self.acq.push(Complex32::new(s.re as f32, s.im as f32));
            if self.acq.len() >= ACQ_N {
                self.acquire();
                if self.state == 0 {
                    self.acq.clear();
                }
            }
            return;
        }
        self.since_acq += 1;
        let e2 = b.norm_sqr();
        self.x_acc = self.x_acc * self.x_decay + self.x_ph * e2;
        self.s0 = self.s0 * self.x_decay + e2;
        let ratio = if self.s0 > 0.0 {
            self.x_acc.norm() / self.s0
        } else {
            0.0
        };
        let nmax = -self.x_acc.arg() * sps / (2.0 * PI);
        let wrap = |v: f64| {
            let mut v = v % sps;
            if v > sps / 2.0 {
                v -= sps;
            }
            if v < -sps / 2.0 {
                v += sps;
            }
            v
        };
        let nc = n_cur as f64;
        if !self.strobe_on {
            if self.since_acq > (0.4 * self.fs) as u64 && ratio > TIMING_THRESH {
                let target = nmax + (sps - 1.0) / 2.0;
                let dt = (target - nc).rem_euclid(sps);
                self.t_strobe = nc + dt + sps;
                self.strobe_on = true;
                self.have_prev = false;
            } else if self.since_acq > (6.0 * self.fs) as u64 {
                self.drop_to_acquire(
                    "no 1200 Bd clock found: not a Fleet Broadcast signal, or too weak",
                );
            }
            return;
        }
        let mut guard = 0;
        while self.strobe_on && self.t_strobe <= nc && guard < 4 {
            guard += 1;
            let ft = self.t_strobe.floor();
            let w = self.t_strobe - ft;
            let fi = ft.max(0.0) as u64;
            let y0 = self.yring[(fi % RS as u64) as usize];
            let y1 = self.yring[((fi + 1) % RS as u64) as usize];
            let s_now = y0 * (1.0 - w) + if ft + 1.0 <= nc { y1 } else { y0 } * w;
            if ratio > TIMING_THRESH {
                let err = wrap(nmax + (sps - 1.0) / 2.0 - self.t_strobe);
                self.t_strobe += sps + 0.05 * err;
                self.ppm_acc = self.ppm_acc * 0.999 + 0.001 * (0.05 * err) / sps * 1e6;
                self.bad_timing = 0;
            } else {
                self.t_strobe += sps;
                self.bad_timing += 1;
            }
            if self.t_strobe < nc - (RS / 2) as f64 {
                self.t_strobe = nc + 1.0;
            }
            if self.have_prev {
                let d = s_now * self.prev_s.conj();
                let mut bit = u8::from(d.re < 0.0);
                if self.invert {
                    bit ^= 1;
                }
                if d.norm() > 0.0 {
                    let th = (d * d).arg() / 2.0;
                    self.cfo = (self.cfo + 0.01 * th * BAUD / (2.0 * PI))
                        .clamp(-MAX_CARRIER_HZ, MAX_CARRIER_HZ);
                    self.set_mix(self.cfo);
                }
                self.abs_re = self.abs_re * 0.995 + 0.005 * d.re.abs();
                self.im_sq = self.im_sq * 0.995 + 0.005 * d.im * d.im;
                self.on_bit(bit);
            }
            self.prev_s = s_now;
            self.have_prev = true;
        }
        if self.bad_timing > (3.0 * BAUD) as u64 {
            self.drop_to_acquire("lost the 1200 Bd clock");
        }
    }

    fn on_bit(&mut self, bit: u8) {
        self.symbols += 1;
        self.bit_count += 1;
        self.bits.push_back(bit);
        if self.bits.len() > BIT_WINDOW + 64 {
            self.bits.pop_front();
        }
        if self.state == 1 {
            self.state = 2;
            self.say("1200 Bd clock locked, bits flowing");
            self.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "Fleet Broadcast: 1200 Bd BPSK carrier at {:+.0} Hz, clock locked",
                        self.cfo
                    ),
                )
                .field("offset_hz", format!("{:.1}", self.cfo))
                .field("tone_db", format!("{:.0}", self.tone_db)),
            );
        }
        self.since_analysis += 1;
        if self.since_analysis >= ANALYSE_EVERY {
            self.since_analysis = 0;
            self.analyse();
        }
    }

    fn analyse(&mut self) {
        let n = self.bits.len();
        if n < BIT_MIN {
            return;
        }
        let g0 = self.bit_count - n as u64;
        let mut col: Vec<Vec<u8>> = (0..16).map(|_| Vec::with_capacity(n / 16 + 1)).collect();
        for (i, &b) in self.bits.iter().enumerate() {
            col[((g0 + i as u64) % 16) as usize].push(b);
        }
        let mut res: Vec<FbrChannel> = Vec::with_capacity(16);
        let (mut s_cols, mut s_col) = (0, 0usize);
        let mut quality = self.sync_quality;
        for (c, v) in col.iter().enumerate() {
            let m = v.len();
            let mut r = FbrChannel {
                cls: '-',
                hex: hex64(v),
                ..FbrChannel::default()
            };
            let ones = v.iter().filter(|&&b| b != 0).count();
            let trans = v.windows(2).filter(|w| w[0] != w[1]).count();
            r.ones = ones as f32 / m.max(1) as f32;
            r.activity = if m > 1 {
                trans as f32 / (m - 1) as f32
            } else {
                0.0
            };
            if r.ones >= 0.9 || r.ones <= 0.1 {
                r.cls = 'i';
            } else if r.activity >= 0.9 {
                r.cls = 'r';
            } else {
                let mut found = None;
                for p in 3..=64usize {
                    if m < p + 64 {
                        break;
                    }
                    let agree = (0..m - p).filter(|&i| v[i] == v[i + p]).count();
                    let a = agree as f64 / (m - p) as f64;
                    if a >= 0.8 {
                        found = Some((p, a));
                        break;
                    }
                }
                if let Some((p, a)) = found {
                    r.cls = 'S';
                    r.period = p;
                    s_cols += 1;
                    s_col = c;
                    quality = (a * 100.0).round() as u32;
                } else if r.ones > 0.3 && r.ones < 0.7 && r.activity > 0.3 && r.activity < 0.7 {
                    r.cls = 'e';
                }
            }
            res.push(r);
        }
        let was = self.framed;
        if s_cols == 1 {
            self.sync_quality = quality;
            if was && self.sync_col != Some(s_col) {
                self.blocks_bad += 1;
                self.say("the sync channel moved: frame alignment redone");
            }
            let new = !was || self.sync_col != Some(s_col);
            if new {
                self.frame_base = self.bit_count;
                self.frames = 0;
            }
            self.sync_col = Some(s_col);
            self.lost_count = 0;
            self.framed = true;
            self.ambiguous = false;
            self.state = 3;
            self.sync_period = res[s_col].period;
            self.ch = (0..16).map(|k| res[(s_col + k) % 16].clone()).collect();
            self.status = format!("[{}]", self.ch.iter().map(|c| c.cls).collect::<String>());
            self.frames = (self.bit_count - self.frame_base) / 16;
            if new {
                let msg = format!(
                    "sync channel found, repeats every {} frames: {}",
                    self.sync_period, self.status
                );
                self.say(&msg);
                self.decodes.push(
                    Decode::new(
                        ID,
                        format!(
                            "Fleet Broadcast framed {}, sync repeat {} frames",
                            self.status, self.sync_period
                        ),
                    )
                    .field("channels", &self.status)
                    .field("sync_period", self.sync_period)
                    .field("sync_quality", self.sync_quality),
                );
            }
            // the last frames: 16 bits starting at a sync column bit
            self.frame_log.clear();
            let mut end = self.bit_count as i64 - 1;
            while end.rem_euclid(16) != ((s_col + 15) % 16) as i64 {
                end -= 1;
            }
            for f in (0..FRAMES_SHOWN as i64).rev() {
                let last = end - 16 * f;
                let first = last - 15;
                if first < g0 as i64 {
                    continue;
                }
                let mut w = 0u32;
                for i in first..=last {
                    w = (w << 1) | u32::from(self.bits[(i - g0 as i64) as usize]);
                }
                self.frame_log.push(format!("{w:04X}"));
            }
        } else {
            if s_cols > 1 {
                if !self.ambiguous {
                    self.say("several columns repeat: the frame start cannot be told");
                }
                self.ambiguous = true;
            } else {
                self.ambiguous = false;
            }
            if was {
                self.lost_count += 1;
                if self.lost_count >= 3 {
                    self.framed = false;
                    self.state = 2;
                    self.blocks_bad += 1;
                    self.sync_col = None;
                    self.sync_period = 0;
                    self.frame_log.clear();
                    self.ch = res;
                    self.status =
                        format!("[{}]", self.ch.iter().map(|c| c.cls).collect::<String>());
                    self.say("the sync channel is gone: frame alignment lost");
                } else if let Some(sc) = self.sync_col {
                    self.ch = (0..16).map(|k| res[(sc + k) % 16].clone()).collect();
                }
            } else {
                self.ch = res;
                self.sync_period = 0;
                self.status = format!("[{}]", self.ch.iter().map(|c| c.cls).collect::<String>());
            }
        }
    }

    fn publish(&self, out: &mut RxOutput) {
        let name = |c: char| match c {
            'S' => "sync (repeating)",
            'r' => "reversals",
            'i' => "idle",
            'e' => "random-looking (not decoded)",
            _ => "-",
        };
        out.tables.push(TableOut {
            key: "channels".into(),
            title: if self.framed {
                "Fleet Broadcast channels".into()
            } else {
                "Fleet Broadcast columns (frame start not known)".into()
            },
            columns: [
                "Channel",
                "Class",
                "Activity %",
                "Ones %",
                "Period",
                "Last 64 bits",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .ch
                .iter()
                .enumerate()
                .map(|(k, c)| {
                    vec![
                        k.to_string(),
                        name(c.cls).into(),
                        format!("{:.0}", c.activity * 100.0),
                        format!("{:.0}", c.ones * 100.0),
                        if c.period > 0 {
                            c.period.to_string()
                        } else {
                            String::new()
                        },
                        c.hex.clone(),
                    ]
                })
                .collect(),
        });
        let freq = if self.center > 0.0 {
            (self.center + self.cfo) / 1e6
        } else {
            0.0
        };
        let carrier = if self.state > 0 && freq > 0.0 {
            carrier_near(freq, 5.0).unwrap_or("")
        } else {
            ""
        };
        let st = ["listening", "carrier found", "bits", "framed"][usize::from(self.state.min(3))];
        out.tables.push(TableOut {
            key: "modem".into(),
            title: "Fleet Broadcast modem".into(),
            columns: vec!["Item".into(), "Value".into()],
            rows: vec![
                vec!["State".into(), st.into()],
                vec!["Carrier offset Hz".into(), format!("{:+.1}", self.cfo)],
                vec![
                    "Frequency MHz".into(),
                    if freq > 0.0 {
                        format!("{freq:.5}")
                    } else {
                        String::new()
                    },
                ],
                vec!["Listed carrier".into(), carrier.into()],
                vec!["Tone over floor dB".into(), format!("{:.0}", self.tone_db)],
                vec!["Clock ppm".into(), format!("{:+.0}", self.clock_ppm())],
                vec!["SNR dB (1.2 kHz)".into(), format!("{:.1}", self.snr_db())],
                vec!["Symbols".into(), self.symbols.to_string()],
                vec!["Inverted".into(), self.invert.to_string()],
                vec!["Channels".into(), self.status.clone()],
                vec!["Sync repeat (frames)".into(), self.sync_period.to_string()],
                vec!["Sync agreement %".into(), self.sync_quality.to_string()],
                vec!["Frames".into(), self.frames.to_string()],
            ],
        });
        if !self.frame_log.is_empty() {
            out.tables.push(TableOut {
                key: "frames".into(),
                title: "Last frames (channel 0 is the top bit)".into(),
                columns: vec!["Frame".into()],
                rows: self.frame_log.iter().map(|f| vec![f.clone()]).collect(),
            });
        }
    }
}

impl Receiver for FbrRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let pub_n = (PUB_SEC * self.rate) as u64;
        for &x in iq {
            let x = clean(x);
            let z = Complex64::new(f64::from(x.re), f64::from(x.im));
            self.level = self.level * 0.9999 + 0.0001 * z.norm_sqr();
            self.mix_ph *= self.mix_rot;
            self.mix_n += 1;
            if self.mix_n >= 1024 {
                self.mix_n = 0;
                let m = self.mix_ph.norm();
                if m > 0.0 {
                    self.mix_ph /= m;
                } else {
                    self.mix_ph = Complex64::new(1.0, 0.0);
                }
            }
            self.box_acc += z * self.mix_ph;
            self.box_count += 1;
            if self.box_count >= self.d {
                self.box_count = 0;
                let b = self.box_acc / self.d as f64;
                self.box_acc = Complex64::new(0.0, 0.0);
                self.on_base(b);
            }
            self.n_in += 1;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + pub_n;
                self.publish(out);
            }
        }
        out.decodes.append(&mut self.decodes);
        if !self.events.is_empty() {
            out.text.push(TextOut {
                channel: "events".into(),
                text: std::mem::take(&mut self.events),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let text = match self.state {
            0 => "listening for a Fleet Broadcast carrier".to_owned(),
            1 => format!(
                "BPSK carrier at {:+.0} Hz, {:.0} dB over the floor, looking for the 1200 Bd clock",
                self.cfo, self.tone_db
            ),
            2 => format!(
                "1200 Bd bits, {}",
                if self.ambiguous {
                    "several repeating columns: frame start not known"
                } else {
                    "looking for the sync channel"
                }
            ),
            _ => format!(
                "framed {}, sync repeat {} frames, {} frames",
                self.status, self.sync_period, self.frames
            ),
        };
        RxStatus {
            locked: self.framed,
            level_db: db(self.level) as f32,
            snr_db: (self.state >= 2).then(|| self.snr_db()),
            text,
            decodes: self.frames,
        }
    }

    fn reset(&mut self) {
        let (c, inv) = (self.center, self.invert);
        *self = FbrRx::new(self.rate);
        self.center = c;
        self.invert = inv;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "invert",
            "Invert bit polarity (not published)",
            self.invert,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> onair_core::Result<()> {
        match (key, value) {
            ("invert", "true" | "false") => {
                let on = value == "true";
                if on != self.invert {
                    self.invert = on;
                    self.clear_bits();
                    if self.framed {
                        self.framed = false;
                        self.state = 2;
                        self.sync_col = None;
                        self.status.clear();
                        self.frame_log.clear();
                    }
                }
                Ok(())
            }
            ("invert", _) => Err(onair_core::Error::Format(format!(
                "invert: \"{value}\" is not true or false"
            ))),
            _ => Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        self.center = if c.is_finite() && center > 0.0 {
            c
        } else {
            0.0
        };
    }
}
