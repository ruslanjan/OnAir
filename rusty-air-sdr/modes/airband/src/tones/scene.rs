// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tone signalling decoders on FM, SSB or AM voice channels (port of `core/src/tones/tones_rx.cpp`, `tones_proto.cpp`,
// `tones_gen.cpp` and `core/src/selcal/selcal_rx.cpp`): CTCSS (50 tones, the measured frequency), DCS (23 bit Golay word,
// all rotations, normal and inverted), DTMF keys, five-tone sequential calls (ZVEI1, ZVEI2, CCIR, EEA, EIA, DZVEI),
// aviation SELCAL pairs and two-tone pages, with a squelch gate that opens the audio for a chosen tone or code.
// Written from public descriptions of each system (EIA / TIA-603 tone lists, the Golay (23,12) DCS word, ZVEI / EEA / EIA
// tone plans, ARINC 714).
//
// The front end makes 8 kHz audio in Hz of FM deviation (5 kHz is 0 dB): FM discriminator, or the upper / lower sideband
// (300 - 3000 Hz) or the AM envelope with an AGC to the same level. The detectors run on hops of the audio: CTCSS on a
// 1 s Hann window of the 300 Hz low-passed audio at 1 kHz every 0.1 s, DCS by slicing 69 bits (three words) at 134.4 bit/s
// and voting, DTMF on 205-sample Goertzel windows every 10 ms, five-tone on 16 ms windows every 8 ms with a two-hop
// confirmation, SELCAL on 100 ms Hann windows every 50 ms (a pair of two tones held for 0.55 s or more, two different
// pairs less than 0.8 s apart make the code), two-tone pages from the strongest pure tone of a 512-point FFT.

use super::*;

// ------------------------------------------------------------------ generator

/// A tone scene: analytic audio at 48 kHz (the real part is the audio; amplitude 1 is 5 kHz of FM deviation).
pub struct ToneScene {
    pub(super) a: Vec<C32>,
    pub(super) seed: u64,
}

impl ToneScene {
    pub fn new(seed: u64) -> ToneScene {
        ToneScene {
            a: Vec::new(),
            seed,
        }
    }
    pub fn pad(&mut self, sec: f64) {
        let n = (sec * RATE).round() as usize;
        if self.a.len() < n {
            self.a.resize(n, C32::new(0.0, 0.0));
        }
    }
    pub fn seconds(&self) -> f64 {
        self.a.len() as f64 / RATE
    }
    pub(super) fn add_tone(
        &mut self,
        hz: f64,
        t0: f64,
        sec: f64,
        amp: f64,
        ramp: bool,
        local_phase: bool,
    ) {
        self.pad(t0 + sec);
        let i0 = (t0 * RATE).round() as usize;
        let n = (sec * RATE).round() as usize;
        let r = (RATE * 0.001).max(1.0);
        for i in 0..n {
            let g = if ramp {
                (i as f64 / r).min((n - i) as f64 / r).min(1.0)
            } else {
                1.0
            };
            let k = if local_phase { i } else { i0 + i } as f64;
            let ph = TWO_PI * hz * k / RATE;
            // sin as the real part of -j e^{j ph}
            self.a[i0 + i] += C32::new((amp * g * ph.sin()) as f32, (-amp * g * ph.cos()) as f32);
        }
    }
    pub fn tone(&mut self, hz: f64, t0: f64, sec: f64, amp: f64) {
        self.add_tone(hz, t0, sec, amp, false, false);
    }
    pub fn dcs(&mut self, code: u32, inverted: bool, t0: f64, sec: f64, amp: f64) {
        self.pad(t0 + sec);
        let w = dcs_word(code);
        let i0 = (t0 * RATE).round() as usize;
        let n = (sec * RATE).round() as usize;
        let al = 1.0 - (-TWO_PI * 250.0 / RATE).exp();
        let (mut y1, mut y2) = (0.0, 0.0);
        for i in 0..n {
            let bit = i as f64 / RATE * DCS_BAUD;
            let mut b = (w >> ((bit as u64) % 23)) & 1;
            if inverted {
                b ^= 1;
            }
            let d = if b == 1 { 1.0 } else { -1.0 };
            if i == 0 {
                y1 = d;
                y2 = d;
            }
            y1 += al * (d - y1);
            y2 += al * (y1 - y2);
            // the DCS data is below 300 Hz: its analytic part does not matter for the FM path
            self.a[i0 + i].re += (amp * y2) as f32;
        }
    }
    pub fn dtmf(&mut self, keys: &str, t0: f64, tone_sec: f64, gap: f64, amp: f64) {
        let mut t = t0;
        for k in keys.chars() {
            if let Some(i) = DTMF_KEYS.iter().position(|&c| c == k) {
                self.tone(DTMF_ROWS[i / 4], t, tone_sec, amp * 0.5);
                self.tone(DTMF_COLS[i % 4], t, tone_sec, amp * 0.5);
            }
            t += tone_sec + gap;
        }
    }
    pub fn sequential(&mut self, set: &str, digits: &str, t0: f64, tone_ms: f64, amp: f64) {
        let Some(st) = SEQ_SETS.iter().find(|s| s.id == set) else {
            return;
        };
        let mut t = t0;
        let mut prev = None;
        for c in digits.chars() {
            let Some(d) = c.to_digit(10) else { continue };
            let f = if prev == Some(c) {
                st.rep
            } else {
                st.digit[d as usize]
            };
            self.add_tone(f, t, tone_ms / 1000.0, amp, true, true);
            t += tone_ms / 1000.0;
            prev = Some(c);
        }
    }
    pub fn selcal(&mut self, code: &str, t0: f64, amp: f64) {
        let c: Vec<char> = code.chars().filter(|c| *c != '-').collect();
        for p in 0..c.len() / 2 {
            let t = t0 + p as f64 * 1.2;
            for q in 0..2 {
                if let Some(i) = selcal_idx(c[2 * p + q]) {
                    self.tone(SELCAL_HZ[i], t, 1.0, amp * 0.5);
                }
            }
        }
    }
    pub fn two_tone(&mut self, a: f64, b: f64, t0: f64, sa: f64, sb: f64, amp: f64) {
        self.tone(a, t0, sa, amp);
        self.tone(b, t0 + sa, sb, amp);
    }
    /// A voice-like sound: a wandering pitch with formants near 500, 1500 and 2500 Hz and a syllable rhythm.
    pub fn speech(&mut self, t0: f64, sec: f64, amp: f64) {
        self.pad(t0 + sec);
        let mut rng = Noise::new(self.seed ^ (t0 * 1000.0) as u64);
        let i0 = (t0 * RATE).round() as usize;
        let n = (sec * RATE).round() as usize;
        let mut ph = 0.0;
        let mut f0 = 100.0 + 40.0 * rng.uniform();
        let mut target = f0;
        for i in 0..n {
            let t = i as f64 / RATE;
            if i % (RATE * 0.08) as usize == 0 {
                target = 85.0 + 120.0 * rng.uniform();
            }
            f0 += (target - f0) * 0.0006 * 8.0;
            ph += TWO_PI * f0 / RATE;
            let syl = 0.5 + 0.5 * (TWO_PI * 3.7 * t + 1.3 * (TWO_PI * 0.9 * t).sin()).sin();
            let mut v = C64::new(0.0, 0.0);
            for h in 1..=24 {
                let fh = f0 * h as f64;
                if fh > 3400.0 {
                    break;
                }
                let env = (-((fh - 500.0) / 350.0).powi(2)).exp()
                    + 0.6 * (-((fh - 1500.0) / 500.0).powi(2)).exp()
                    + 0.3 * (-((fh - 2500.0) / 600.0).powi(2)).exp()
                    + 0.25 / h as f64;
                v += C64::from_polar(env, h as f64 * ph - std::f64::consts::FRAC_PI_2);
            }
            let s = v * (amp * 0.22 * syl);
            self.a[i0 + i] += C32::new(s.re as f32, s.im as f32);
        }
    }
    /// The demonstration scene of the Tones mode: CTCSS under speech, DCS, DTMF, ZVEI1, SELCAL and a two-tone page.
    pub fn demo(seed: u64) -> ToneScene {
        let mut s = ToneScene::new(seed);
        s.tone(123.0, 0.0, 10.0, 0.12);
        s.speech(2.0, 2.2, 0.4);
        s.speech(5.0, 3.0, 0.4);
        s.dcs(23, false, 10.2, 7.6, 0.15);
        s.dtmf("159#", 18.5, 0.12, 0.1, 0.5);
        s.sequential("zvei1", "12345", 22.0, 70.0, 0.5);
        s.selcal("AMCP", 24.5, 0.5);
        s.two_tone(682.5, 1000.0, 29.5, 1.0, 3.0, 0.5);
        s.pad(36.0);
        s
    }
    /// The demonstration scene of the SELCAL mode: voice, three calls (one code twice) with voice between.
    pub fn selcal_demo(seed: u64) -> ToneScene {
        let mut s = ToneScene::new(seed);
        s.speech(0.5, 3.0, 0.4);
        s.selcal("AMCP", 4.0, 0.5);
        s.speech(8.0, 2.0, 0.4);
        s.selcal("DHKS", 10.5, 0.5);
        s.speech(14.5, 2.0, 0.4);
        s.selcal("AMCP", 17.0, 0.5);
        s.pad(22.0);
        s
    }
}

pub struct TonesGen {
    pub(super) id: ModeId,
    pub(super) audio: Vec<C32>,
    /// FM, USB, LSB or AM.
    pub(super) demod: Demod,
    pub(super) pos: usize,
    pub(super) th: f64,
    pub(super) cfo: f64,
    pub(super) sigma: f64,
    pub(super) amp: f64,
    pub(super) rng: Noise,
}

impl TonesGen {
    /// `snr_db`: FM carrier over noise in 25 kHz; SSB / AM: audio power over noise in 3 kHz.
    pub fn new(
        id: ModeId,
        scene: ToneScene,
        demod: Demod,
        snr_db: f64,
        cfo_hz: f64,
        seed: u64,
    ) -> TonesGen {
        let amp = 0.4;
        let sigma = if snr_db < 90.0 {
            match demod {
                Demod::Fm | Demod::Auto => {
                    (amp * amp * RATE / 25_000.0 / 10f64.powf(snr_db / 10.0) / 2.0).sqrt()
                }
                _ => {
                    let p = scene.a.iter().map(|v| v.norm_sqr() as f64).sum::<f64>()
                        / scene.a.len().max(1) as f64;
                    let p = if demod == Demod::Am {
                        p / 2.0 * 0.25
                    } else {
                        p * 0.25
                    };
                    (p.max(1e-6) * amp * amp / 0.16 * RATE
                        / 3000.0
                        / 10f64.powf(snr_db / 10.0)
                        / 2.0)
                        .sqrt()
                }
            }
        } else {
            0.0
        };
        let mut audio = scene.a;
        if audio.is_empty() {
            audio.push(C32::new(0.0, 0.0));
        }
        TonesGen {
            id,
            audio,
            demod,
            pos: 0,
            th: 0.0,
            cfo: cfo_hz,
            sigma,
            amp,
            rng: Noise::new(seed),
        }
    }
}

impl Generator for TonesGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C32]) {
        let w = TWO_PI * self.cfo / RATE;
        for o in out.iter_mut() {
            let v = self.audio[self.pos];
            self.pos = (self.pos + 1) % self.audio.len();
            let s = match self.demod {
                Demod::Fm | Demod::Auto => {
                    self.th = (self.th + TWO_PI * 5000.0 * v.re as f64 / RATE + w) % TWO_PI;
                    C64::from_polar(self.amp, self.th)
                }
                Demod::Usb | Demod::Lsb | Demod::Am => {
                    self.th = (self.th + w) % TWO_PI;
                    let b = match self.demod {
                        Demod::Usb => C64::new(v.re as f64, v.im as f64) * 0.5,
                        Demod::Lsb => C64::new(v.re as f64, -v.im as f64) * 0.5,
                        _ => C64::new(0.5 + 0.5 * v.re as f64, 0.0),
                    };
                    b * C64::from_polar(self.amp, self.th)
                }
            };
            let s = if self.sigma > 0.0 {
                s + self.rng.cgauss(self.sigma)
            } else {
                s
            };
            *o = C32::new(s.re as f32, s.im as f32);
        }
    }
}

pub fn tones_test_gen() -> TonesGen {
    TonesGen::new(TONES_ID, ToneScene::demo(1), Demod::Fm, 25.0, 0.0, 1)
}

pub fn selcal_test_gen() -> TonesGen {
    // the SELCAL mode is tuned to 8.891 MHz (HF, upper sideband) by default
    TonesGen::new(
        SELCAL_ID,
        ToneScene::selcal_demo(1),
        Demod::Usb,
        20.0,
        0.0,
        1,
    )
}
