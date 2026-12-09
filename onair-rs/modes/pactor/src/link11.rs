// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Link 11 CLEW (the conventional parallel-tone waveform): message detector and frame-structure reader, and a test
//! generator (port of core/src/hfutil/hfu_link11.cpp).
//!
//! The normative document (MIL-STD-188-203-1A) is not public, so this follows the published summaries (Wavecom's
//! Link 11 notes, sigidwiki): a 605 Hz Doppler tone that is never modulated, 14 data tones from 935 Hz spaced 110 Hz
//! and a data / sync tone at 2915 Hz (15 data tones, 2 bits each by differential QPSK), fast frames of 13.33 ms and
//! slow frames of 22 ms, a preamble of the Doppler and sync tones alone, then a phase reference frame and the data
//! frames. What is read: the start and end of each message, its frame rate, the Doppler offset, the number of frames,
//! and each frame's 15 phase changes as raw quarter turns (0..3). The bit mapping, the error code and the addresses
//! are not public: no bits, words or addresses are shown. SLEW is not covered. Input: complex baseband at 24 kHz,
//! the dial at 0 Hz, the tones at positive frequencies.

use num_complex::Complex64 as Cd;
use onair_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use onair_mode_hfutil::common::{LoopGen, LoopOpt, RATE24, level_db, push_text};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("link_11_clew");
pub const DOPPLER: f64 = 605.0;
pub const SYNC: f64 = 2915.0;

const FS: f64 = RATE24;
const FAST_F: i64 = 320;
const SLOW_F: i64 = 528;
const FAST_W: i64 = 218;
const SLOW_W: i64 = 436;
const HOP: i64 = 40;
const TONES: usize = 15;
const NOISE_HZ: [f64; 4] = [1430.0, 1650.0, 1870.0, 2090.0];
const EVENTS_MAX: usize = 200;

/// Data tone k (0..14): 935 + 110 k, the last one the sync tone.
pub fn data_tone(k: usize) -> f64 {
    if k < 14 {
        935.0 + 110.0 * k as f64
    } else {
        SYNC
    }
}

#[derive(Clone, Debug, Default)]
pub struct Link11Msg {
    /// 75 frames/s (13.33 ms) or 45.45 (22 ms).
    pub fast: bool,
    pub doppler_hz: f64,
    pub preamble_frames: i32,
    pub frames: usize,
    pub start_sec: f64,
    pub duration_sec: f64,
    pub snr_db: f64,
    /// Where the phase changes sit (0 or 45 degrees off the axes).
    pub offset_deg: f64,
    /// Per frame and tone: the phase change in quarter turns (0..3), raw.
    pub phases: Vec<[u8; TONES]>,
}

#[derive(Clone, Debug)]
pub struct Link11GenCfg {
    pub fast: bool,
    pub preamble_frames: usize,
    pub offset_deg: f64,
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl Default for Link11GenCfg {
    fn default() -> Self {
        Link11GenCfg {
            fast: true,
            preamble_frames: 5,
            offset_deg: 45.0,
            lead_sec: 0.1,
            tail_sec: 0.1,
        }
    }
}

/// A message of the given phase changes (each 0..3) at 24 kHz, no noise.
pub fn gen_link11(c: &Link11GenCfg, frames: &[[u8; TONES]]) -> Vec<Complex32> {
    let f = if c.fast { FAST_F } else { SLOW_F } as usize;
    let lead = (c.lead_sec * FS) as usize;
    let tail = (c.tail_sec * FS) as usize;
    let n_pre = c.preamble_frames;
    let n_all = n_pre + 1 + frames.len();
    let mut out = vec![Complex32::default(); lead + n_all * f + tail];
    let mut ph: [f64; TONES] = std::array::from_fn(|k| 0.7 * k as f64);
    let off = c.offset_deg * PI / 180.0;
    for fr in 0..n_all {
        if fr > n_pre {
            for k in 0..TONES {
                ph[k] += off + PI / 2.0 * frames[fr - n_pre - 1][k] as f64;
            }
        }
        for i in 0..f {
            let n = lead + fr * f + i;
            let t = n as f64 / FS;
            let mut v = Cd::from_polar(1.4, 2.0 * PI * DOPPLER * t);
            if fr < n_pre {
                let a = 2.0 * PI * SYNC * t + if fr & 1 == 1 { PI } else { 0.0 };
                v += Cd::from_polar(1.4, a);
            } else {
                for k in 0..TONES {
                    v += Cd::from_polar(1.0, 2.0 * PI * data_tone(k) * t + ph[k]);
                }
            }
            out[n] = Complex32::new(v.re as f32 * 0.1, v.im as f32 * 0.1);
        }
    }
    out
}

/// The message detector and frame reader.
pub struct Link11Rx {
    x: Vec<Complex32>,
    x0: i64,
    nx: i64,
    pos: i64,
    state: u8,
    pre_hops: i32,
    sync_seen: i32,
    dop_sum: f64,
    dop_n: i32,
    dop: f64,
    last_dop: Cd,
    have_last_dop: bool,
    pre_start: i64,
    fast: bool,
    b0: i64,
    frame: i64,
    prev_x: [Cd; TONES + 1],
    ref_em: f64,
    low_run: i32,
    msg: Link11Msg,
    dph: Vec<[f32; TONES]>,
    sig_acc: f64,
    noise_acc: f64,
    n_msg: u64,
    pub events: Vec<String>,
    pub msgs: Vec<Link11Msg>,
}

impl Default for Link11Rx {
    fn default() -> Self {
        Self::new()
    }
}

impl Link11Rx {
    pub fn new() -> Self {
        Link11Rx {
            x: Vec::new(),
            x0: 0,
            nx: 0,
            pos: 0,
            state: 0,
            pre_hops: 0,
            sync_seen: 0,
            dop_sum: 0.0,
            dop_n: 0,
            dop: 0.0,
            last_dop: Cd::default(),
            have_last_dop: false,
            pre_start: 0,
            fast: true,
            b0: 0,
            frame: 0,
            prev_x: [Cd::default(); TONES + 1],
            ref_em: 0.0,
            low_run: 0,
            msg: Link11Msg::default(),
            dph: Vec::new(),
            sig_acc: 0.0,
            noise_acc: 0.0,
            n_msg: 0,
            events: Vec::new(),
            msgs: Vec::new(),
        }
    }

    /// 0 searching, 1 preamble, 2 frames.
    pub fn state(&self) -> u8 {
        self.state
    }
    pub fn messages(&self) -> u64 {
        self.n_msg
    }
    pub fn doppler(&self) -> f64 {
        self.dop
    }

    /// DFT of [start, start + len) at f, referred to absolute time (a steady tone keeps its phase between windows).
    fn dft(&self, f: f64, start: i64, len: i64) -> Cd {
        let a = start - self.x0;
        if a < 0 || a + len > self.x.len() as i64 {
            return Cd::default();
        }
        let w = -2.0 * PI * f / FS;
        let p0 = (w * start as f64) % (2.0 * PI);
        let mut r = Cd::from_polar(1.0, p0);
        let step = Cd::from_polar(1.0, w);
        let mut acc = Cd::default();
        for v in &self.x[a as usize..(a + len) as usize] {
            acc += Cd::new(v.re as f64, v.im as f64) * r;
            r *= step;
        }
        acc
    }

    pub fn push(&mut self, inp: &[Complex32]) {
        self.x.extend(inp.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                *v
            } else {
                Complex32::default()
            }
        }));
        self.nx += inp.len() as i64;
        loop {
            if self.state < 2 {
                let look = if self.state == 1 {
                    9 * SLOW_F + 2 * SLOW_W + FAST_W + 100
                } else {
                    FAST_W + 2
                };
                if self.pos + look >= self.nx {
                    break;
                }
                self.hop();
                if self.state < 2 {
                    self.pos += HOP;
                }
            } else {
                let (f, w) = if self.fast {
                    (FAST_F, FAST_W)
                } else {
                    (SLOW_F, SLOW_W)
                };
                let ws = self.b0 + self.frame * f + (f - w) / 2;
                if ws + w + 2 >= self.nx {
                    break;
                }
                self.frame_step(ws, w);
            }
        }
        // keep what the next step reads (the C++ kept a whole message from its reference frame on)
        let need = if self.state == 2 {
            let f = if self.fast { FAST_F } else { SLOW_F };
            self.b0 + self.frame * f
        } else {
            self.pos
        };
        let keep_from = (self.nx - 30_000).min(need - 2000);
        if keep_from > self.x0 + 30_000 {
            self.x.drain(..(keep_from - self.x0) as usize);
            self.x0 = keep_from;
        }
    }

    fn event(&mut self, s: String) {
        self.events.push(s);
        if self.events.len() > EVENTS_MAX {
            self.events.remove(0);
        }
    }

    fn energies(&self, t: i64, w: i64, shift: f64) -> (f64, f64, f64, f64) {
        let ed = self.dft(DOPPLER + shift, t, w).norm_sqr();
        let es = self.dft(SYNC + shift, t, w).norm_sqr();
        let em = (0..14)
            .map(|k| self.dft(data_tone(k) + shift, t, w).norm_sqr())
            .sum::<f64>()
            / 14.0;
        let en = NOISE_HZ
            .iter()
            .map(|&f| self.dft(f + shift, t, w).norm_sqr())
            .sum::<f64>()
            / 4.0;
        (ed, es, em, en)
    }

    fn hop(&mut self) {
        let (ed, es, em, en) = self.energies(
            self.pos,
            FAST_W,
            if self.state == 1 { self.dop } else { 0.0 },
        );
        let floor = en.max(1e-12);
        if self.state == 0 {
            // the Doppler tone alone decides each hop: a window across a turn-over of the sync tone holds little of it
            let pre = ed > 8.0 * floor && em < 0.2 * ed;
            if pre {
                if self.pre_hops == 0 {
                    self.pre_start = self.pos;
                    self.dop_sum = 0.0;
                    self.dop_n = 0;
                    self.have_last_dop = false;
                    self.sync_seen = 0;
                }
                self.pre_hops += 1;
                if es > 8.0 * floor && em < 0.2 * es {
                    self.sync_seen += 1;
                }
                let d = self.dft(DOPPLER, self.pos, FAST_W);
                if self.have_last_dop {
                    self.dop_sum += (d * self.last_dop.conj()).arg();
                    self.dop_n += 1;
                }
                self.last_dop = d;
                self.have_last_dop = true;
                if self.pre_hops >= 12 && self.sync_seen >= 3 {
                    self.dop = if self.dop_n > 0 {
                        self.dop_sum / self.dop_n as f64 * FS / (2.0 * PI * HOP as f64)
                    } else {
                        0.0
                    };
                    self.state = 1;
                    self.event("preamble (Doppler and sync tones)".into());
                }
            } else {
                self.pre_hops = 0;
            }
            return;
        }
        // state 1: the preamble goes on until the data tones start
        if em > 0.25 * ed {
            self.start_frames(self.pos);
            return;
        }
        if ed < 4.0 * floor {
            self.state = 0;
            self.pre_hops = 0;
        } else if self.pre_hops < 1000 {
            let d = self.dft(DOPPLER, self.pos, FAST_W);
            if self.have_last_dop {
                self.dop_sum += (d * self.last_dop.conj()).arg();
                self.dop_n += 1;
                self.dop = self.dop_sum / self.dop_n as f64 * FS / (2.0 * PI * HOP as f64);
            }
            self.last_dop = d;
            self.have_last_dop = true;
            self.pre_hops += 1;
        }
    }

    /// The first and the last 1/110 s of each frame agree in phase when the rate and the alignment are right.
    fn score(&self, b: i64, fast: bool) -> f64 {
        let f = if fast { FAST_F } else { SLOW_F };
        let (mut num, mut den) = (0.0, 0.0);
        for i in 0..8 {
            let w1 = b + i * f + 4;
            let w2 = b + (i + 1) * f - FAST_W - 4;
            if w2 + FAST_W >= self.nx {
                break;
            }
            for k in 0..TONES {
                let x1 = self.dft(data_tone(k) + self.dop, w1, FAST_W);
                let x2 = self.dft(data_tone(k) + self.dop, w2, FAST_W);
                num += (x1 * x2.conj()).re;
                den += x1.norm() * x2.norm();
            }
        }
        if den > 0.0 { num / den } else { 0.0 }
    }

    fn start_frames(&mut self, t: i64) {
        let mut best = -1.0;
        let mut best_of = [-1.0f64; 2];
        let (mut bb, mut bf) = (t, true);
        for fast in [true, false] {
            let mut b = t - 40;
            while b <= t + FAST_W + 40 {
                let s = self.score(b, fast);
                let i = if fast { 0 } else { 1 };
                best_of[i] = best_of[i].max(s);
                if s > best {
                    best = s;
                    bb = b;
                    bf = fast;
                }
                b += 4;
            }
        }
        self.event(format!(
            "data tones start (phase hold: fast {:.2}, slow {:.2})",
            best_of[0], best_of[1]
        ));
        self.fast = bf;
        self.b0 = bb;
        self.frame = 0;
        self.prev_x = [Cd::default(); TONES + 1];
        self.dph.clear();
        self.ref_em = 0.0;
        self.low_run = 0;
        self.sig_acc = 0.0;
        self.noise_acc = 0.0;
        let f = if bf { FAST_F } else { SLOW_F };
        self.msg = Link11Msg {
            fast: bf,
            doppler_hz: self.dop,
            start_sec: self.pre_start as f64 / FS,
            preamble_frames: ((self.b0 - self.pre_start) as f64 / f as f64).round() as i32,
            ..Link11Msg::default()
        };
        self.state = 2;
    }

    fn frame_step(&mut self, ws: i64, w: i64) {
        let mut xs = [Cd::default(); TONES + 1];
        let mut em = 0.0;
        for k in 0..TONES {
            xs[k] = self.dft(data_tone(k) + self.dop, ws, w);
            em += xs[k].norm_sqr();
        }
        xs[TONES] = self.dft(DOPPLER + self.dop, ws, w);
        em /= TONES as f64;
        let en = NOISE_HZ
            .iter()
            .map(|&f| self.dft(f + self.dop, ws, w).norm_sqr())
            .sum::<f64>()
            / 4.0;
        if self.frame == 0 {
            self.ref_em = em;
        }
        let low = em < 0.15 * self.ref_em;
        self.low_run = if low { self.low_run + 1 } else { 0 };
        if self.low_run >= 2 || self.frame > 20_000 {
            self.finish();
            return;
        }
        if self.frame > 0 && !low {
            // the Doppler tone's turn is common to all tones
            let dd = (xs[TONES] * self.prev_x[TONES].conj()).arg();
            let d: [f32; TONES] = std::array::from_fn(|k| {
                let a = (xs[k] * self.prev_x[k].conj()).arg() - dd;
                (a - 2.0 * PI * (a / (2.0 * PI)).round()) as f32
            });
            self.dph.push(d);
            self.sig_acc += em;
            self.noise_acc += en;
        }
        if !low {
            self.prev_x = xs;
        }
        self.frame += 1;
    }

    fn finish(&mut self) {
        let f = if self.fast { FAST_F } else { SLOW_F };
        // the constellation offset from the fourth power of all phase changes
        let mut acc = Cd::default();
        for d in &self.dph {
            for &v in d {
                acc += Cd::from_polar(1.0, 4.0 * v as f64);
            }
        }
        // in [-22.5, 67.5) degrees, so that both 0 and 45 are inside: the C++ took arg / 4 as it came, so a 45 degree constellation read as -45 half of the time and
        // every quarter-turn number came out one too high
        let off = (acc.arg() / 4.0 + PI / 8.0).rem_euclid(PI / 2.0) - PI / 8.0;
        let mut msg = std::mem::take(&mut self.msg);
        msg.offset_deg = off * 180.0 / PI;
        msg.phases = self
            .dph
            .iter()
            .map(|d| {
                std::array::from_fn(|k| {
                    (((d[k] as f64 - off) / (PI / 2.0)).round() as i64).rem_euclid(4) as u8
                })
            })
            .collect();
        msg.frames = self.dph.len();
        msg.duration_sec =
            (self.b0 + (self.frame - self.low_run as i64) * f - self.pre_start) as f64 / FS;
        msg.snr_db = if self.noise_acc > 0.0 {
            10.0 * (self.sig_acc / self.noise_acc).log10()
        } else {
            0.0
        };
        self.n_msg += 1;
        self.state = 0;
        self.pre_hops = 0;
        self.pos = self.b0 + self.frame * f;
        self.dph.clear();
        self.msgs.push(msg);
    }
}

/// The `Receiver`: a decode per message, the raw phase changes as text, the messages in a table.
pub struct Link11Receiver {
    rx: Link11Rx,
    level: f32,
    log: Vec<Vec<String>>,
}

impl Default for Link11Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Link11Receiver {
    pub fn new() -> Self {
        Link11Receiver {
            rx: Link11Rx::new(),
            level: -200.0,
            log: Vec::new(),
        }
    }
}

fn msg_line(m: &Link11Msg) -> String {
    format!(
        "Link 11 message: {} frames, {} data frames, {:.2} s, Doppler tone {:+.1} Hz, phase changes at {:.0} deg",
        if m.fast {
            "fast (13.33 ms)"
        } else {
            "slow (22 ms)"
        },
        m.frames,
        m.duration_sec,
        m.doppler_hz,
        m.offset_deg
    )
}

fn phase_row(p: &[u8; TONES]) -> String {
    p.iter().map(|&q| (b'0' + q) as char).collect()
}

impl Receiver for Link11Receiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        for c in iq.chunks(8192) {
            self.rx.push(c);
        }
        let mut changed = false;
        for e in std::mem::take(&mut self.rx.events) {
            self.log.insert(0, vec![String::new(), e]);
            changed = true;
        }
        for m in std::mem::take(&mut self.rx.msgs) {
            let line = msg_line(&m);
            let mut s = format!("{line}\n");
            for p in m.phases.iter().take(8) {
                s.push_str(&format!("  {}\n", phase_row(p)));
            }
            if m.phases.len() > 8 {
                s.push_str("  ...\n");
            }
            push_text(out, "rx", &s);
            let all: Vec<String> = m.phases.iter().map(phase_row).collect();
            out.decodes.push(
                Decode::new(ID, line.clone())
                    .field(
                        "frame_rate",
                        if m.fast {
                            "fast 13.33 ms"
                        } else {
                            "slow 22 ms"
                        },
                    )
                    .field("data_frames", m.frames)
                    .field("preamble_frames", m.preamble_frames)
                    .field("start_s", format!("{:.3}", m.start_sec))
                    .field("duration_s", format!("{:.3}", m.duration_sec))
                    .field("doppler_hz", format!("{:+.1}", m.doppler_hz))
                    .field("phase_offset_deg", format!("{:.0}", m.offset_deg))
                    .field("snr_db", format!("{:.1}", m.snr_db))
                    .field("phases", all.join(" ")),
            );
            self.log
                .insert(0, vec![format!("{:.2}", m.start_sec), line]);
            changed = true;
        }
        self.log.truncate(EVENTS_MAX);
        if changed {
            out.tables.push(TableOut {
                key: "events".into(),
                title: "Link 11 events (newest first)".into(),
                columns: vec!["start s".into(), "event".into()],
                rows: self.log.clone(),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let r = &self.rx;
        let st = match r.state() {
            2 => "frames",
            1 => "preamble",
            _ => "waiting",
        };
        RxStatus {
            locked: r.state() > 0,
            level_db: self.level,
            snr_db: None,
            text: format!(
                "Link 11: {st}, {} messages, Doppler {:+.1} Hz",
                r.messages(),
                r.doppler()
            ),
            decodes: r.messages(),
        }
    }

    fn reset(&mut self) {
        self.rx = Link11Rx::new();
    }
}

/// The C++ test signal: two messages of the same 60 frames of random phase changes.
pub fn test_frames() -> Vec<[u8; TONES]> {
    let mut rng = onair_mode_hfutil::common::Rng::new(11);
    (0..60)
        .map(|_| std::array::from_fn(|_| (rng.next_u64() & 3) as u8))
        .collect()
}

pub struct Link11Gen(LoopGen);

impl Link11Gen {
    pub fn new(cfg: &Link11GenCfg, opt: &LoopOpt) -> Self {
        let fr = test_frames();
        let mut x = gen_link11(cfg, &fr);
        x.extend(gen_link11(cfg, &fr));
        Link11Gen(LoopGen::new(x, opt))
    }
}

impl Generator for Link11Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

pub fn default_opt() -> LoopOpt {
    LoopOpt {
        rate: RATE24,
        snr_db: Some(20.0),
        gap_sec: 0.5,
        ..LoopOpt::default()
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(Link11Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(Link11Gen::new(&Link11GenCfg::default(), &default_opt()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testutil::{abuse, feed, samples};

    fn sig(fast: bool, snr: f64, cfo: f64, ppm: f64) -> Vec<Complex32> {
        let opt = LoopOpt {
            snr_db: Some(snr),
            cfo_hz: cfo,
            ppm,
            ..default_opt()
        };
        let cfg = Link11GenCfg {
            fast,
            ..Link11GenCfg::default()
        };
        let mut g = Link11Gen::new(&cfg, &opt);
        let f = if fast { FAST_F } else { SLOW_F } as usize;
        let one = (0.2 * FS) as usize + 66 * f;
        samples(&mut g, 2 * one + (0.5 * FS) as usize)
    }

    fn check(x: &[Complex32], fast: bool, cfo: f64, max_bad: usize, what: &str) -> Vec<String> {
        let mut rx = Link11Receiver::new();
        let r = feed(&mut rx, x, 4096);
        assert_eq!(r.decodes.len(), 2, "{what}: {:?}", r.decodes);
        let want: Vec<String> = test_frames().iter().map(phase_row).collect();
        for d in &r.decodes {
            let get = |k: &str| d.fields.iter().find(|(a, _)| a == k).unwrap().1.clone();
            assert_eq!(get("data_frames"), "60", "{what}");
            assert_eq!(get("frame_rate").starts_with("fast"), fast, "{what}");
            let dop: f64 = get("doppler_hz").parse().unwrap();
            assert!((dop - cfo).abs() < 3.0, "{what}: Doppler {dop}");
            let off: f64 = get("phase_offset_deg").parse().unwrap();
            assert!((off - 45.0).abs() <= 3.0, "{what}: offset {off}");
            let got = get("phases");
            let bad = got
                .split(' ')
                .zip(&want)
                .flat_map(|(a, b)| a.bytes().zip(b.bytes()))
                .filter(|(a, b)| a != b)
                .count();
            assert!(bad <= max_bad, "{what}: {bad} wrong phase changes");
        }
        r.decodes.iter().map(|d| d.summary.clone()).collect()
    }

    #[test]
    fn messages_with_noise_and_offsets() {
        // SNR in 3 kHz; the phase changes of 2 x 60 x 15 symbols
        check(&sig(true, 99.0, 0.0, 0.0), true, 0.0, 0, "fast clean");
        check(&sig(true, 10.0, 0.0, 0.0), true, 0.0, 40, "fast 10 dB");
        check(
            &sig(true, 10.0, 30.0, 50.0),
            true,
            30.0,
            40,
            "fast 10 dB +30 Hz",
        );
        check(
            &sig(false, 9.0, -40.0, -50.0),
            false,
            -40.0,
            60,
            "slow 9 dB -40 Hz",
        );
        check(
            &sig(true, 9.0, 40.0, -50.0),
            true,
            40.0,
            60,
            "fast 9 dB +40 Hz",
        );
    }

    #[test]
    fn block_sizes_give_the_same_decodes() {
        let x = sig(true, 15.0, 10.0, 0.0);
        let mut want = None;
        for b in [1usize, 37, 4096] {
            let mut rx = Link11Receiver::new();
            let l: Vec<String> = feed(&mut rx, &x, b)
                .decodes
                .iter()
                .map(|d| format!("{} {:?}", d.summary, d.fields))
                .collect();
            assert_eq!(l.len(), 2);
            match &want {
                None => want = Some(l),
                Some(w) => assert_eq!(w, &l, "block {b}"),
            }
        }
    }

    #[test]
    fn noise_and_garbage_do_not_panic() {
        abuse(&mut Link11Receiver::new(), FS);
        let mut rng = onair_mode_hfutil::common::Rng::new(3);
        let noise: Vec<Complex32> = (0..(FS * 5.0) as usize)
            .map(|_| Complex32::new(rng.gauss() as f32, rng.gauss() as f32))
            .collect();
        assert!(
            feed(&mut Link11Receiver::new(), &noise, 4096)
                .decodes
                .is_empty()
        );
    }
}
