// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NDB, the non-directional beacon of the long-wave band (port of `core/src/ndb/ndb_rx.cpp` and `ndb_gen.cpp`): the Morse
//! ident, about 7 WPM, sent as a keyed 400 Hz or 1020 Hz tone on the AM carrier or as the carrier itself keyed (A1A).
//!
//! At 8 kHz: a carrier more than 400 Hz off is brought to 0 Hz by the lag-1 phase of the stream, the band is limited to
//! +-1.5 kHz, a frequency loop holds the carrier at 0 Hz and a 3 Hz carrier estimate gives the synchronous component. Each of
//! the three paths (400 Hz, 1020 Hz, keyed carrier) gives a keying depth; the path with the largest on / off contrast over
//! the last 2 s is read by the Morse reader. A mark longer than 0.9 s is the long dash between idents and is dropped.
//! A word read twice in a row is the ident.

use crate::common::*;
use crate::ident::{IdentEvent, IdentReader};
use onair_core::{
    AudioBlock, Decode, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::VecDeque;

pub const ID: ModeId = ModeId("ndb");
pub const RATE: f64 = 8000.0;
const PATH_NAMES: [&str; 3] = ["400 Hz tone", "1020 Hz tone", "keyed carrier"];
const READ_RATE: f64 = 200.0;

pub struct NdbRx {
    tone_mode: u8,
    listen: bool,
    dial: f64,
    bp: [Bq; 2],
    env_a: f64,
    env_lp: [f64; 2],
    c_slow: f64,
    pre_i: [Bq; 2],
    pre_q: [Bq; 2],
    cf_r: C64,
    cf_prev: C64,
    cf_p: f64,
    cf_n: u32,
    cf_est: f64,
    cf_ph: f64,
    f_ph: f64,
    f_est: f64,
    f_lp: C64,
    f_prev: C64,
    carrier_lp: C64,
    cmag: f64,
    carr_pwr: f64,
    pwr: f64,
    peak: f64,
    hist: [VecDeque<f32>; 3],
    hist_tick: u32,
    read_tick: u32,
    path: Option<usize>,
    reader: IdentReader,
    tone_ph: f64,
    aud: Vec<f32>,
    to48: ToAudio,
    pub ident: String,
    pub words: Vec<String>,
    repeats: u32,
    decodes: u64,
    pending: Vec<Decode>,
    table_due: u32,
}

impl Default for NdbRx {
    fn default() -> Self {
        NdbRx::new()
    }
}

impl NdbRx {
    pub fn new() -> NdbRx {
        let mut reader = IdentReader::new(READ_RATE);
        reader.max_mark = 0.9;
        reader.min_depth = 0.05;
        NdbRx {
            tone_mode: 0,
            listen: true,
            dial: 0.0,
            bp: [
                Bq::bandpass(400.0, 4.0, RATE),
                Bq::bandpass(1020.0, 6.0, RATE),
            ],
            env_a: 1.0 - (-TWO_PI * 20.0 / RATE).exp(),
            env_lp: [0.0; 2],
            c_slow: 0.0,
            pre_i: [
                Bq::lowpass(1500.0, std::f64::consts::FRAC_1_SQRT_2, RATE),
                Bq::lowpass(1500.0, std::f64::consts::FRAC_1_SQRT_2, RATE),
            ],
            pre_q: [
                Bq::lowpass(1500.0, std::f64::consts::FRAC_1_SQRT_2, RATE),
                Bq::lowpass(1500.0, std::f64::consts::FRAC_1_SQRT_2, RATE),
            ],
            cf_r: C64::new(0.0, 0.0),
            cf_prev: C64::new(0.0, 0.0),
            cf_p: 0.0,
            cf_n: 0,
            cf_est: 0.0,
            cf_ph: 0.0,
            f_ph: 0.0,
            f_est: 0.0,
            f_lp: C64::new(0.0, 0.0),
            f_prev: C64::new(0.0, 0.0),
            carrier_lp: C64::new(0.0, 0.0),
            cmag: 0.0,
            carr_pwr: 0.0,
            pwr: 0.0,
            peak: 0.0,
            hist: Default::default(),
            hist_tick: 0,
            read_tick: 0,
            path: None,
            reader,
            tone_ph: 0.0,
            aud: Vec::new(),
            to48: ToAudio::default(),
            ident: String::new(),
            words: Vec::new(),
            repeats: 0,
            decodes: 0,
            pending: Vec::new(),
            table_due: 0,
        }
    }

    fn forced(&self) -> Option<usize> {
        match self.tone_mode {
            1 => Some(0),
            2 => Some(1),
            3 => Some(2),
            _ => None,
        }
    }

    fn carrier_ok(&self) -> bool {
        self.carr_pwr > 5.0 * 0.0033 * self.pwr
    }

    fn choose_path(&mut self) {
        if let Some(f) = self.forced() {
            self.path = Some(f);
            return;
        }
        let (mut best, mut cur, mut bi) = (0f32, 0f32, None);
        for i in 0..3 {
            let h = &self.hist[i];
            if h.len() < 20 {
                continue;
            }
            let mut s: Vec<f32> = h.iter().copied().collect();
            s.sort_by(|a, b| a.total_cmp(b));
            let c = s[s.len() * 9 / 10] - s[s.len() / 10];
            if Some(i) == self.path {
                cur = c;
            }
            if c > best {
                best = c;
                bi = Some(i);
            }
        }
        let Some(bi) = bi else { return };
        if best < 0.06 {
            return;
        }
        let margin = if self.path == Some(2) && bi != 2 {
            2.5
        } else {
            1.3
        };
        if self.path.is_none() || best > cur * margin {
            if self.path != Some(bi) {
                self.reader.reset();
            }
            self.path = Some(bi);
        }
    }

    fn at8k(&mut self, mut z: C64) {
        // coarse carrier offset from the lag-1 phase (only a real offset; the loop below takes the small ones)
        let lam = 1.0 - 1.0 / 4000.0;
        self.cf_r = self.cf_r * lam + z * self.cf_prev.conj();
        self.cf_p = self.cf_p * lam + z.norm_sqr();
        self.cf_prev = z;
        self.cf_n += 1;
        if self.cf_n >= 800 {
            self.cf_n = 0;
            if self.cf_p > 1e-18 && self.cf_r.norm() > 0.06 * self.cf_p {
                let f = (self.cf_r.arg() * RATE / TWO_PI).clamp(-3000.0, 3000.0);
                let g = if f.abs() > 400.0 { f } else { 0.0 };
                self.cf_est = if (g - self.cf_est).abs() > 100.0 {
                    g
                } else {
                    self.cf_est + 0.5 * (g - self.cf_est)
                };
            }
        }
        self.cf_ph = (self.cf_ph + TWO_PI * self.cf_est / RATE) % TWO_PI;
        z *= C64::from_polar(1.0, -self.cf_ph);
        let (i1, q1) = (self.pre_i[0].run(z.re), self.pre_q[0].run(z.im));
        z = C64::new(self.pre_i[1].run(i1), self.pre_q[1].run(q1));
        let env = z.norm();
        if env > self.peak {
            self.peak += (env - self.peak) * 0.3;
        } else {
            self.peak *= (-1.0 / (RATE * 5.0)).exp();
        }
        let refv = self.peak.max(1e-9);
        self.pwr += (z.norm_sqr() - self.pwr) * 0.002;
        // the fine frequency loop and the synchronous component
        self.f_ph = (self.f_ph + TWO_PI * self.f_est / RATE) % TWO_PI;
        let zr = z * C64::from_polar(1.0, -self.f_ph);
        self.f_lp += (zr - self.f_lp) * (1.0 - (-TWO_PI * 30.0 / RATE).exp());
        if self.f_lp.norm() > 1e-12 && self.f_prev.norm() > 1e-12 {
            let inst = (self.f_lp * self.f_prev.conj()).arg() * RATE / TWO_PI;
            self.f_est = (self.f_est + inst.clamp(-5.0, 5.0) * 0.002).clamp(-200.0, 200.0);
        }
        self.f_prev = self.f_lp;
        self.carrier_lp += (zr - self.carrier_lp) * (1.0 - (-TWO_PI * 3.0 / RATE).exp());
        let cm = self.carrier_lp.norm();
        self.cmag += (cm - self.cmag) * 0.001;
        let tone_in = if self.cmag > 1e-12 {
            (zr * self.carrier_lp.conj()).re / cm.max(self.cmag).max(1e-12)
        } else {
            env
        };
        // carrier presence: fast attack, slow (6 s) release, so that a keyed carrier's gaps do not close the gate
        if cm * cm > self.carr_pwr {
            self.carr_pwr += (cm * cm - self.carr_pwr) * 0.0005;
        } else {
            self.carr_pwr *= 1.0 - 1.0 / (6.0 * RATE);
        }
        // the tone depth is relative to the carrier held over its gaps (a keyed carrier would make noise look like tone)
        let tref = self.cmag.max(self.carr_pwr.sqrt()).max(1e-9);
        let mut depths = [0f64; 3];
        let mut tone_aud = [0f64; 2];
        for i in 0..2 {
            tone_aud[i] = self.bp[i].run(tone_in);
            self.env_lp[i] += self.env_a * (tone_aud[i].abs() - self.env_lp[i]);
            depths[i] = self.env_lp[i] / tref;
        }
        self.c_slow += self.env_a * (env - self.c_slow);
        depths[2] = self.c_slow / refv;
        for d in depths.iter_mut() {
            if !d.is_finite() {
                *d = 0.0;
            }
        }
        self.hist_tick += 1;
        if self.hist_tick >= 160 {
            self.hist_tick = 0;
            for i in 0..3 {
                self.hist[i].push_back(depths[i] as f32);
                if self.hist[i].len() > 100 {
                    self.hist[i].pop_front();
                }
            }
            self.choose_path();
        }
        self.read_tick += 1;
        if self.read_tick as f64 >= RATE / READ_RATE {
            self.read_tick = 0;
            let m = match self.path {
                Some(p) if self.carrier_ok() => depths[p] as f32,
                _ => 0.0,
            };
            match self.reader.push(m) {
                IdentEvent::Word(w) => self.word(w, false),
                IdentEvent::Confirmed(w) => self.word(w, true),
                IdentEvent::None => {}
            }
        }
        if self.listen {
            let s = match self.path {
                Some(2) => {
                    self.tone_ph = (self.tone_ph + TWO_PI * 400.0 / RATE) % TWO_PI;
                    if self.reader.key {
                        0.35 * self.tone_ph.sin()
                    } else {
                        0.0
                    }
                }
                Some(p) => (2.5 * tone_aud[p] / refv).clamp(-0.9, 0.9),
                None => 0.0,
            };
            self.aud.push(s as f32);
        }
    }

    fn word(&mut self, w: String, confirmed: bool) {
        if self.words.len() >= 24 {
            self.words.remove(0);
        }
        self.words.push(w.clone());
        if !confirmed {
            if w == self.ident {
                self.repeats += 1;
            }
            return;
        }
        if w == self.ident {
            self.repeats += 1;
            return;
        }
        self.ident = w.clone();
        self.repeats = 2;
        let path = self.path.map_or("?", |p| PATH_NAMES[p]);
        let mut d = Decode::new(ID, format!("NDB ident {w} ({path})"))
            .field("ident", &w)
            .field("keying", path)
            .field("wpm", format!("{:.1}", self.reader.wpm()))
            .field(
                "carrier_offset_hz",
                format!("{:.0}", self.cf_est + self.f_est),
            );
        if self.dial > 0.0 {
            d = d.field("frequency_khz", format!("{:.1}", self.dial / 1e3));
        }
        self.pending.push(d);
    }

    fn table(&self) -> TableOut {
        let rows = vec![
            vec![
                "Ident".into(),
                if self.ident.is_empty() {
                    "-".into()
                } else {
                    format!("{} (read {} times)", self.ident, self.repeats)
                },
            ],
            vec![
                "Keying".into(),
                self.path.map_or("-", |p| PATH_NAMES[p]).into(),
            ],
            vec![
                "Reading".into(),
                format!(
                    "{} {} {:.1} WPM, depth {:.2}",
                    self.words.join(" "),
                    self.reader.partial(),
                    self.reader.wpm(),
                    self.reader.depth()
                ),
            ],
            vec![
                "Carrier".into(),
                format!(
                    "{:+.0} Hz, {:.1} dBFS",
                    self.cf_est + self.f_est,
                    db(self.pwr)
                ),
            ],
        ];
        TableOut {
            key: "ndb".into(),
            title: "NDB".into(),
            columns: vec!["Item".into(), "Value".into()],
            rows,
        }
    }
}

impl Receiver for NdbRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        for &x in iq {
            let x = clean(x, 4.0);
            self.at8k(C64::new(x.re as f64, x.im as f64));
            self.table_due += 1;
        }
        out.decodes.append(&mut self.pending);
        self.decodes = self.decodes.saturating_add(out.decodes.len() as u64);
        if !self.aud.is_empty() {
            let mut pcm = Vec::with_capacity(self.aud.len() * 6 + 8);
            self.to48.push(&self.aud, RATE, false, &mut pcm);
            self.aud.clear();
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: pcm,
            });
        }
        if self.table_due >= 4000 {
            self.table_due = 0;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let level = db(self.pwr) as f32;
        let p10_90 = self.reader.depth();
        RxStatus {
            locked: !self.ident.is_empty(),
            level_db: level,
            snr_db: None,
            text: if self.ident.is_empty() {
                format!(
                    "{} {}",
                    self.path.map_or("no keying", |p| PATH_NAMES[p]),
                    self.reader.partial()
                )
            } else {
                format!(
                    "{} ({}, depth {:.2})",
                    self.ident,
                    self.path.map_or("?", |p| PATH_NAMES[p]),
                    p10_90
                )
            },
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = NdbRx::new();
        n.tone_mode = self.tone_mode;
        n.listen = self.listen;
        n.dial = self.dial;
        // the ident read so far stays (as the C++: a retune does not wipe what was read)
        n.ident = std::mem::take(&mut self.ident);
        n.words = std::mem::take(&mut self.words);
        n.decodes = self.decodes;
        *self = n;
    }

    fn params(&self) -> Vec<Param> {
        let opts = ["auto", "400 Hz", "1020 Hz", "keyed carrier"];
        vec![
            Param::choice("tone", "Keying", opts[self.tone_mode as usize], &opts),
            Param::bool("listen", "Listen to the keyed tone", self.listen),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "tone" => {
                self.tone_mode = match value {
                    "auto" => 0,
                    "400 Hz" => 1,
                    "1020 Hz" => 2,
                    "keyed carrier" => 3,
                    _ => return Err(onair_core::Error::Format(format!("\"{value}\""))),
                };
                self.path = self.forced();
                Ok(())
            }
            "listen" => {
                onair_core::ParamKind::Bool.check(value)?;
                self.listen = value == "true";
                Ok(())
            }
            _ => Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        self.dial = if d.is_finite() && d > 0.0 { d } else { 0.0 };
    }
}

// ------------------------------------------------------------------ generator

#[derive(Clone, Debug)]
pub struct NdbGenConfig {
    pub rate: f64,
    /// Carrier to noise in 1 kHz; >= 90: none.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// 0: keyed carrier, no tone.
    pub tone_hz: f64,
    pub depth: f64,
    pub wpm: f64,
    pub ident: String,
    pub amp: f64,
    pub seed: u64,
    /// Seconds of long dash after each ident (0: none).
    pub long_dash: f64,
}

impl Default for NdbGenConfig {
    fn default() -> Self {
        NdbGenConfig {
            rate: RATE,
            snr_db: 30.0,
            cfo_hz: 0.0,
            tone_hz: 400.0,
            depth: 0.8,
            wpm: 7.0,
            ident: "NDB".into(),
            amp: 0.25,
            seed: 1,
            long_dash: 0.0,
        }
    }
}

pub struct NdbGen {
    c: NdbGenConfig,
    ms: Vec<bool>,
    n: u64,
    car_ph: f64,
    tone_ph: f64,
    sigma: f64,
    rng: Noise,
}

impl NdbGen {
    pub fn new(mut c: NdbGenConfig) -> NdbGen {
        c.wpm = c.wpm.clamp(4.0, 20.0);
        c.depth = c.depth.clamp(0.0, 0.95);
        let unit = 1.2 / c.wpm;
        let mut ms = Vec::new();
        let mut push = |on: bool, sec: f64| {
            let k = ((sec * 1000.0).round() as usize).max(1);
            ms.extend(std::iter::repeat_n(on, k));
        };
        for ch in c.ident.chars() {
            let Some(code) = morse(ch) else { continue };
            let n = code.len();
            for (i, e) in code.chars().enumerate() {
                push(true, unit * if e == '-' { 3.0 } else { 1.0 });
                push(false, unit * if i + 1 == n { 3.0 } else { 1.0 });
            }
        }
        push(false, unit * 4.0);
        if c.long_dash > 0.0 {
            push(true, c.long_dash);
            push(false, unit * 7.0);
        }
        let sigma = if c.snr_db < 90.0 {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / 1000.0 / 2.0).sqrt()
        } else {
            0.0
        };
        NdbGen {
            rng: Noise::new(c.seed),
            c,
            ms,
            n: 0,
            car_ph: 0.0,
            tone_ph: 0.0,
            sigma,
        }
    }
}

impl Generator for NdbGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [C32]) {
        let d_car = TWO_PI * self.c.cfo_hz / self.c.rate;
        let d_tone = TWO_PI * self.c.tone_hz / self.c.rate;
        for o in out.iter_mut() {
            let t = self.n as f64 / self.c.rate;
            let on = self.ms[((t * 1000.0) as usize) % self.ms.len()];
            let a = if self.c.tone_hz > 0.0 {
                self.tone_ph = (self.tone_ph + d_tone) % TWO_PI;
                1.0 + if on {
                    self.c.depth * self.tone_ph.sin()
                } else {
                    0.0
                }
            } else if on {
                1.0
            } else {
                0.04
            };
            self.car_ph = (self.car_ph + d_car) % TWO_PI;
            let mut s = C64::from_polar(self.c.amp * a, self.car_ph);
            if self.sigma > 0.0 {
                s += self.rng.cgauss(self.sigma);
            }
            *o = C32::new(s.re as f32, s.im as f32);
            self.n += 1;
        }
    }
}

pub fn test_gen() -> NdbGen {
    NdbGen::new(NdbGenConfig::default())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(rx: &mut NdbRx, g: &mut NdbGen, secs: f64, block: usize) -> Vec<Decode> {
        let mut out = RxOutput::default();
        let mut v = Vec::new();
        let mut buf = vec![C32::default(); block];
        let mut done = 0usize;
        while done < (secs * RATE) as usize {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            v.append(&mut out.decodes);
            done += block;
        }
        v
    }

    fn case(tone: f64, snr: f64, cfo: f64, wpm: f64, long_dash: f64) {
        let mut g = NdbGen::new(NdbGenConfig {
            tone_hz: tone,
            snr_db: snr,
            cfo_hz: cfo,
            wpm,
            ident: "KTN".into(),
            long_dash,
            ..NdbGenConfig::default()
        });
        let mut rx = NdbRx::new();
        let d = run(&mut rx, &mut g, 40.0, 4096);
        assert_eq!(
            rx.ident, "KTN",
            "tone {tone} snr {snr} cfo {cfo}: {:?} {:?}",
            rx.words, d
        );
        assert!(d.iter().any(|x| x.summary.contains("KTN")));
    }

    #[test]
    fn tones_and_keyed_carrier() {
        case(400.0, 10.0, 0.0, 7.0, 0.0);
        case(1020.0, 15.0, 0.0, 7.0, 0.0);
        case(0.0, 15.0, 0.0, 7.0, 0.0);
    }

    #[test]
    fn offsets_speed_and_long_dash() {
        case(400.0, 15.0, 1200.0, 7.0, 0.0);
        case(1020.0, 20.0, -80.0, 10.0, 2.0);
        case(0.0, 20.0, 600.0, 5.0, 0.0);
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for b in [1usize, 37, 4096] {
            let mut g = test_gen();
            let mut rx = NdbRx::new();
            let d = run(&mut rx, &mut g, 25.0, b);
            res.push(d.iter().map(|x| x.summary.clone()).collect::<Vec<_>>());
        }
        assert!(!res[0].is_empty());
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }

    #[test]
    fn bad_input() {
        let mut rx = NdbRx::new();
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(&vec![C32::new(f32::NAN, f32::INFINITY); 20000], &mut out);
        let mut n = Noise::new(5);
        let v: Vec<C32> = (0..80000)
            .map(|_| C32::new(n.gauss() as f32 * 1e3, n.gauss() as f32))
            .collect();
        rx.process(&v, &mut out);
        assert!(rx.ident.is_empty());
        let _ = rx.status();
    }
}
