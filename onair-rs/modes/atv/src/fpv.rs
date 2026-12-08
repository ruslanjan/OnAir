// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog FPV video links (port of `core/src/fpv`): frequency modulated
//! composite video (PAL or NTSC, about +-8 MHz) with an FM sound
//! subcarrier at 6.0 or 6.5 MHz, on the 5.8 GHz bands A, B, E, F, R, L and
//! the 1.2 GHz plan.
//!
//!   IQ (20 Msps) -> FM discriminator -> low-pass, 10 Msps -> the analog TV
//!   picture decoder (FM mode: the black level follows each line)
//!   discriminator -> sound subcarrier (6.0 / 6.5 MHz, the stronger) -> FM -> 48 kHz
//!   IQ -> spectrum -> the power of every channel of the plans in the capture

use crate::atv::card::Pattern;
use crate::atv::sound::{FmChain, programme_tone};
use crate::atv::std::{Colour, Format, Sys};
use crate::atv::tx::Composite;
use crate::atv::video::VideoDecoder;
use crate::util::{Prng, design_even, picture, power_db, sanitize};
use onair_core::{
    AudioBlock, Complex32, Decode, Error, Generator, Hz, ModeId, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut,
};
use rustfft::FftPlanner;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("fpv_video_analog");
pub const RATE: f64 = 20e6;

/// A band of the channel plans: letter, name, channel centres in MHz.
pub struct FpvBand {
    pub letter: char,
    pub name: &'static str,
    pub mhz: [f64; 8],
}

pub const BANDS: [FpvBand; 7] = [
    FpvBand {
        letter: 'A',
        name: "A (Boscam A)",
        mhz: [
            5865.0, 5845.0, 5825.0, 5805.0, 5785.0, 5765.0, 5745.0, 5725.0,
        ],
    },
    FpvBand {
        letter: 'B',
        name: "B (Boscam B)",
        mhz: [
            5733.0, 5752.0, 5771.0, 5790.0, 5809.0, 5828.0, 5847.0, 5866.0,
        ],
    },
    FpvBand {
        letter: 'E',
        name: "E (Boscam E, Lumenier)",
        mhz: [
            5705.0, 5685.0, 5665.0, 5645.0, 5885.0, 5905.0, 5925.0, 5945.0,
        ],
    },
    FpvBand {
        letter: 'F',
        name: "F (Fatshark)",
        mhz: [
            5740.0, 5760.0, 5780.0, 5800.0, 5820.0, 5840.0, 5860.0, 5880.0,
        ],
    },
    FpvBand {
        letter: 'R',
        name: "R (Raceband)",
        mhz: [
            5658.0, 5695.0, 5732.0, 5769.0, 5806.0, 5843.0, 5880.0, 5917.0,
        ],
    },
    FpvBand {
        letter: 'L',
        name: "L (Low race)",
        mhz: [
            5362.0, 5399.0, 5436.0, 5473.0, 5510.0, 5547.0, 5584.0, 5621.0,
        ],
    },
    FpvBand {
        letter: 'G',
        name: "1.2 GHz",
        mhz: [
            1080.0, 1120.0, 1160.0, 1200.0, 1240.0, 1280.0, 1320.0, 1360.0,
        ],
    },
];

/// All channels: (name "R5", Hz).
pub fn all_channels() -> Vec<(String, f64)> {
    let mut v = Vec::new();
    for b in &BANDS {
        for (i, f) in b.mhz.iter().enumerate() {
            v.push((format!("{}{}", b.letter, i + 1), f * 1e6));
        }
    }
    v
}

/// The names of the channels within `within` Hz of `hz`: "R5 / A4".
pub fn names_near(hz: f64, within: f64) -> String {
    all_channels()
        .into_iter()
        .filter(|(_, f)| (f - hz).abs() <= within)
        .map(|(n, _)| n)
        .collect::<Vec<_>>()
        .join(" / ")
}

// ------------------------------------------------------------------ generator

#[derive(Clone, Debug)]
pub struct FpvGenConfig {
    pub rate: f64,
    /// Carrier to noise in 17 MHz; >= 100: no noise.
    pub cnr_db: f64,
    pub cfo_hz: f64,
    /// Sync tip to white swing is +-dev_hz.
    pub dev_hz: f64,
    pub ntsc: bool,
    pub pattern: Pattern,
    /// 0 none, 1 subcarrier 6.5 MHz, 2 subcarrier 6.0 MHz.
    pub sound: u8,
    pub sound_dev_hz: f64,
    /// Subcarrier amplitude against the video swing of 1.
    pub sound_level: f64,
    /// The sync tip is the lowest frequency.
    pub sync_low: bool,
    pub amp: f64,
    pub seed: u64,
}

impl Default for FpvGenConfig {
    fn default() -> Self {
        FpvGenConfig {
            rate: RATE,
            cnr_db: 30.0,
            cfo_hz: 0.0,
            dev_hz: 8e6,
            ntsc: false,
            pattern: Pattern::Card,
            sound: 1,
            sound_dev_hz: 25e3,
            sound_level: 0.12,
            sync_low: true,
            amp: 0.3,
            seed: 1,
        }
    }
}

pub struct FpvGen {
    c: FpvGenConfig,
    comp: Composite,
    n: u64,
    ph: f64,
    sub_ph: f64,
    rng: Prng,
    sigma: f32,
    sync: f64,
}

impl FpvGen {
    pub fn new(c: FpvGenConfig) -> FpvGen {
        let fmt = if c.ntsc {
            Format::new(Sys::M, Colour::Ntsc)
        } else {
            Format::new(Sys::G, Colour::Pal)
        }
        .expect("format");
        let sync = fmt.sync_level;
        let comp = Composite::new(fmt, c.pattern, c.rate, false, None, false);
        let sigma = if c.cnr_db >= 100.0 {
            0.0
        } else {
            (c.amp * c.amp / 10f64.powf(c.cnr_db / 10.0) * (c.rate / 17e6) / 2.0).sqrt() as f32
        };
        FpvGen {
            rng: Prng::new(c.seed),
            comp,
            n: 0,
            ph: 0.0,
            sub_ph: 0.0,
            sigma,
            sync,
            c,
        }
    }
}

impl Generator for FpvGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let k = 2.0 * PI / self.c.rate;
        let sgn = if self.c.sync_low { 1.0 } else { -1.0 };
        let fsub = if self.c.sound == 2 { 6.0e6 } else { 6.5e6 };
        for o in out.iter_mut() {
            let t = self.n as f64 / self.c.rate;
            let v = self.comp.value(t) as f64;
            // sync tip 0, white 1
            let mut u = (v - self.sync) / (1.0 - self.sync);
            if self.c.sound > 0 {
                let fi = fsub + self.c.sound_dev_hz * programme_tone(t, false);
                self.sub_ph = (self.sub_ph + k * fi) % (2.0 * PI);
                u += self.c.sound_level * self.sub_ph.cos();
            }
            let f = self.c.cfo_hz + sgn * self.c.dev_hz * (2.0 * u - 1.0);
            self.ph = (self.ph + k * f) % (2.0 * PI);
            let (s, c) = self.ph.sin_cos();
            *o = Complex32::new((self.c.amp * c) as f32, (self.c.amp * s) as f32);
            self.n += 1;
        }
        self.rng.add_noise(out, self.sigma);
    }
}

/// The built-in test signal: a PAL test card on R5 with the 6.5 MHz sound.
pub fn test_generator() -> Box<dyn Generator> {
    Box::new(FpvGen::new(FpvGenConfig::default()))
}

// ------------------------------------------------------------------ receiver

const FFT_N: usize = 1024;

pub struct FpvRx {
    fs: f64,
    prev: Complex32,
    ref_ph: f32,
    lp: Vec<f32>,
    hist: Vec<f32>,
    hpos: usize,
    phase2: usize,
    disc: Vec<f32>,
    disc_c: Vec<Complex32>,
    v10: Vec<f32>,
    pub video: VideoDecoder,
    snd: [FmChain; 2],
    pub sub_hz: f64,
    a: Vec<f32>,
    b: Vec<f32>,
    pub sound_on: bool,
    // spectrum
    fft_buf: Vec<Complex32>,
    fft_plan: Option<std::sync::Arc<dyn rustfft::Fft<f32>>>,
    acc: Vec<f32>,
    acc_n: usize,
    centre: f64,
    present: Vec<String>,
    table: Option<TableOut>,
    // output
    frame_n: u64,
    level_db: f32,
    decodes: u64,
    dev_hz: f64,
    scratch: Vec<Complex32>,
    t: f64,
}

impl Default for FpvRx {
    fn default() -> Self {
        FpvRx::new(RATE)
    }
}

impl FpvRx {
    pub fn new(fs: f64) -> FpvRx {
        // video low-pass to 4.9 MHz, nothing of the 6.0 / 6.5 MHz sound left at 5.7 MHz
        let (a, b) = (4.9e6 / fs, 5.7e6 / fs);
        let lp = design_even(28, move |f| ((b - f) / (b - a)).clamp(0.0, 1.0), 7.0);
        let n = lp.len();
        let mut video = VideoDecoder::new(fs / 2.0);
        video.set_fm(true);
        video.set_allow_flip(true);
        video.polarity = 1.0;
        let mut snd = [FmChain::new(fs, 6.0e6), FmChain::new(fs, 6.5e6)];
        for s in &mut snd {
            s.set_system(25.0, 0.0, false);
        }
        FpvRx {
            fs,
            prev: Complex32::new(1.0, 0.0),
            ref_ph: 0.0,
            lp,
            hist: vec![0.0; 2 * n],
            hpos: 0,
            phase2: 0,
            disc: Vec::new(),
            disc_c: Vec::new(),
            v10: Vec::new(),
            video,
            snd,
            sub_hz: 0.0,
            a: Vec::new(),
            b: Vec::new(),
            sound_on: false,
            fft_buf: Vec::new(),
            fft_plan: None,
            acc: vec![0.0; FFT_N],
            acc_n: 0,
            centre: 5806e6,
            present: Vec::new(),
            table: None,
            frame_n: 0,
            level_db: -120.0,
            decodes: 0,
            dev_hz: 8e6,
            scratch: Vec::new(),
            t: 0.0,
        }
    }

    fn spectrum(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let fft = self
            .fft_plan
            .get_or_insert_with(|| FftPlanner::<f32>::new().plan_fft_forward(FFT_N))
            .clone();
        // one FFT in every 64 blocks of 1024 is enough
        for chunk in x.chunks(FFT_N) {
            self.fft_buf.extend_from_slice(chunk);
            if self.fft_buf.len() >= FFT_N * 64 {
                let mut b: Vec<Complex32> = self.fft_buf[..FFT_N]
                    .iter()
                    .enumerate()
                    .map(|(i, v)| {
                        v * (0.5
                            - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / FFT_N as f32).cos())
                    })
                    .collect();
                fft.process(&mut b);
                for (a, v) in self.acc.iter_mut().zip(&b) {
                    *a += v.norm_sqr();
                }
                self.acc_n += 1;
                self.fft_buf.clear();
                if self.acc_n >= 8 {
                    self.channels(out);
                    self.acc.iter_mut().for_each(|a| *a = 0.0);
                    self.acc_n = 0;
                }
            }
        }
    }

    /// The power of every channel of the plans inside the capture.
    fn channels(&mut self, out: &mut RxOutput) {
        let n = FFT_N;
        let mut s: Vec<f32> = self.acc.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let floor = s[n / 10].max(1e-30);
        let bin =
            |hz: f64| ((hz / self.fs * n as f64).round() as i64).rem_euclid(n as i64) as usize;
        let mut rows = Vec::new();
        let mut present = Vec::new();
        for (name, f) in all_channels() {
            let off = f - self.centre;
            if off.abs() > self.fs / 2.0 - 2e6 {
                continue;
            }
            // power within +-5 MHz (inside the capture) against the floor
            let (mut p, mut k) = (0f64, 0);
            let mut g = (off - 5e6).max(-self.fs / 2.0);
            while g <= (off + 5e6).min(self.fs / 2.0 - 1.0) {
                p += self.acc[bin(g)] as f64;
                k += 1;
                g += self.fs / n as f64;
            }
            let over = 10.0 * (p / k.max(1) as f64 / floor as f64).log10();
            let is = over > 8.0;
            if is {
                present.push(name.clone());
            }
            rows.push(vec![
                name,
                format!("{:.0}", f / 1e6),
                format!("{over:.1}"),
                if is { "yes" } else { "" }.to_owned(),
            ]);
        }
        for p in &present {
            if !self.present.contains(p) {
                self.decodes += 1;
                let f = all_channels()
                    .into_iter()
                    .find(|c| &c.0 == p)
                    .map_or(0.0, |c| c.1);
                out.decodes.push(
                    Decode::new(ID, format!("Transmitter on {}", names_near(f, 2e6)))
                        .field("channel", p)
                        .field("MHz", format!("{:.0}", f / 1e6)),
                );
            }
        }
        self.present = present;
        let t = TableOut {
            key: "fpv_channels".into(),
            title: "FPV channels in the capture".into(),
            columns: vec![
                "Channel".into(),
                "MHz".into(),
                "Over floor (dB)".into(),
                "Signal".into(),
            ],
            rows,
        };
        self.table = Some(t.clone());
        out.tables.push(t);
    }
}

impl Receiver for FpvRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut scratch = std::mem::take(&mut self.scratch);
        let x: &[Complex32] = if sanitize(iq, &mut scratch) {
            &scratch
        } else {
            iq
        };
        let lv = power_db(x);
        self.level_db += 0.1 * (lv - self.level_db);
        self.t += x.len() as f64 / self.fs;
        self.spectrum(x, out);
        // discriminator: sync tip -1, white +1 (sync low)
        self.disc.clear();
        self.disc_c.clear();
        let k = (self.fs / (2.0 * PI) / self.dev_hz) as f32;
        for &z in x {
            let p = z * self.prev.conj();
            self.prev = z;
            let mut ph = if p.norm_sqr() > 0.0 {
                p.im.atan2(p.re)
            } else {
                0.0
            };
            // white is near the Nyquist frequency (+-8 MHz at 20 Msps): take the
            // turn nearest to the frequency of the samples before (no clicks)
            let r = self.ref_ph;
            ph += std::f32::consts::TAU * ((r - ph) / std::f32::consts::TAU).round();
            // no further than the deviation allows (a slip does not stay)
            let lim = 1.3 * std::f32::consts::PI;
            if ph > lim {
                ph -= std::f32::consts::TAU;
            } else if ph < -lim {
                ph += std::f32::consts::TAU;
            }
            self.ref_ph = 0.7 * ph + 0.3 * r;
            let d = ph * k;
            self.disc.push(d);
            self.disc_c.push(Complex32::new(d, 0.0));
        }
        self.scratch = scratch;
        // video: low-pass, 10 Msps
        let n = self.lp.len();
        self.v10.clear();
        for &d in &self.disc {
            self.hist[self.hpos] = d;
            self.hist[self.hpos + n] = d;
            self.hpos = (self.hpos + 1) % n;
            self.phase2 ^= 1;
            if self.phase2 == 0 {
                let w = &self.hist[self.hpos..self.hpos + n];
                let acc: f32 = self.lp.iter().zip(w).map(|(h, v)| h * v).sum();
                self.v10.push(acc);
            }
        }
        let v10 = std::mem::take(&mut self.v10);
        self.video.process(&v10);
        self.v10 = v10;
        // sound: the stronger subcarrier
        self.a.clear();
        self.b.clear();
        let disc_c = std::mem::take(&mut self.disc_c);
        self.snd[0].process(&disc_c, &mut self.a);
        self.snd[1].process(&disc_c, &mut self.b);
        self.disc_c = disc_c;
        let (l0, l1) = (self.snd[0].level_db, self.snd[1].level_db);
        let pick = if l1 >= l0 { 1 } else { 0 };
        self.sound_on = (l0 - l1).abs() > 10.0;
        self.sub_hz = if self.sound_on {
            [6.0e6, 6.5e6][pick]
        } else {
            0.0
        };
        if self.sound_on {
            let s = if pick == 0 { &self.a } else { &self.b };
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: s.iter().map(|v| v.clamp(-1.0, 1.0)).collect(),
            });
        }
        // pictures, about 8 a second
        let ev = self.video.take_events();
        let info = self.video.info();
        for (rgba, w, h) in ev.frames {
            self.frame_n += 1;
            if self.frame_n.is_multiple_of(3) {
                let title = format!("FPV {} {:.0} MHz", info.colour, self.centre / 1e6);
                out.images
                    .push(picture("video", &title, w, h, &rgba, 960, 4.0 / 3.0));
            }
        }
    }

    fn status(&self) -> RxStatus {
        let i = self.video.info();
        let mut text = if i.line_locked {
            format!(
                "{} {}",
                i.colour,
                if i.colour_on { "colour" } else { "no colour" }
            )
        } else {
            "no picture".to_owned()
        };
        if self.sound_on {
            text.push_str(&format!(", sound {:.1} MHz", self.sub_hz / 1e6));
        }
        let near = names_near(self.centre, 2e6);
        if !near.is_empty() {
            text.push_str(&format!(", {near}"));
        }
        RxStatus {
            locked: i.line_locked && i.field_locked,
            level_db: self.level_db,
            snr_db: i.line_locked.then_some(i.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.video.reset();
        for s in &mut self.snd {
            s.reset();
        }
        self.prev = Complex32::new(1.0, 0.0);
        self.present.clear();
        self.acc.iter_mut().for_each(|a| *a = 0.0);
        self.acc_n = 0;
        self.fft_buf.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "deviation",
                "Deviation (MHz, sync to white / 2)",
                self.dev_hz / 1e6,
                2.0,
                15.0,
            ),
            Param::float(
                "saturation",
                "Saturation",
                self.video.saturation as f64,
                0.0,
                3.0,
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
        let v: f64 = value.trim().parse().unwrap_or(0.0);
        match key {
            "deviation" => self.dev_hz = v * 1e6,
            _ => self.video.saturation = v as f32,
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        if c.is_finite() && c > 0.0 {
            self.centre = c;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atv::rx::tests::tone;
    use crate::atv::video::tests::bar_error;

    fn run(
        c: FpvGenConfig,
        secs: f64,
        block: usize,
    ) -> (FpvRx, Vec<onair_core::ImageOut>, Vec<f32>, Vec<String>) {
        let mut g = FpvGen::new(c);
        let mut rx = FpvRx::default();
        rx.set_tuning(5806e6, 0.0);
        let mut buf = vec![Complex32::new(0.0, 0.0); block];
        let mut out = RxOutput::default();
        let (mut im, mut au, mut de) = (Vec::new(), Vec::new(), Vec::new());
        let mut n = 0usize;
        while (n as f64) < secs * RATE {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            im.append(&mut out.images);
            if let Some(a) = out.audio.take() {
                au.extend(a.samples);
            }
            de.extend(out.decodes.iter().map(|d| d.summary.clone()));
            n += block;
        }
        (rx, im, au, de)
    }

    #[test]
    fn channel_plan() {
        assert_eq!(all_channels().len(), 56);
        assert_eq!(names_near(5806e6, 2e6), "A4 / R5");
        assert_eq!(names_near(1200e6, 1e6), "G4");
    }

    #[test]
    fn pal_picture_and_sound_cnr20() {
        let c = FpvGenConfig {
            cnr_db: 20.0,
            cfo_hz: 300e3,
            ..Default::default()
        };
        let (rx, im, au, de) = run(c, 0.6, 8192);
        let i = rx.video.info();
        assert!(i.line_locked && i.field_locked && i.colour_on, "{i:?}");
        assert_eq!(i.colour, "PAL B/G 625/50");
        let p = im.last().expect("picture");
        let e = bar_error(&p.rgba, p.width as usize, p.height as usize);
        assert!(e < 10.0, "bar error {e}");
        assert_eq!(rx.sub_hz, 6.5e6);
        let t = tone(&au, 1000.0);
        assert!(t > 0.3, "{t}");
        assert!(de.iter().any(|d| d.contains("A4 / R5")), "{de:?}");
    }

    #[test]
    fn ntsc_sync_high_and_6_mhz_sound() {
        let c = FpvGenConfig {
            ntsc: true,
            sync_low: false,
            sound: 2,
            cnr_db: 25.0,
            ..Default::default()
        };
        let (rx, im, au, _) = run(c, 0.6, 4096);
        let i = rx.video.info();
        assert!(i.line_locked && i.lines == 525 && i.colour_on, "{i:?}");
        let p = im.last().expect("picture");
        let e = bar_error(&p.rgba, p.width as usize, p.height as usize);
        assert!(e < 10.0, "bar error {e}");
        assert_eq!(rx.sub_hz, 6.0e6);
        assert!(tone(&au, 1000.0) > 0.3);
    }

    #[test]
    fn block_sizes_and_bad_input() {
        let mut first: Option<(bool, u32)> = None;
        for b in [1usize, 37, 4096] {
            let (rx, _, _, _) = run(
                FpvGenConfig {
                    pattern: Pattern::Bars,
                    ..Default::default()
                },
                0.2,
                b,
            );
            let i = rx.video.info();
            let k = (i.field_locked, i.lines);
            assert!(k.0, "block {b}");
            if let Some(f) = first {
                assert_eq!(f, k);
            }
            first = Some(k);
        }
        let mut rx = FpvRx::default();
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(&vec![Complex32::new(f32::NAN, 1.0); 50_000], &mut out);
        let mut v = vec![Complex32::new(0.0, 0.0); 200_000];
        Prng::new(4).add_noise(&mut v, 1.0);
        rx.process(&v, &mut out);
        assert!(!rx.status().locked);
        assert!(rx.set_param("deviation", "99").is_err());
    }
}
