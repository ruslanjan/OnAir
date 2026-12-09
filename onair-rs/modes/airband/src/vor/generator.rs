// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// VOR and ILS (port of `core/src/vor/vor_rx.cpp` and `vor_gen.cpp`, ICAO Annex 10 Volume I 3.1 and 3.3).
//
// The channel arrives at 50 kHz with the dial frequency at 0 Hz. The carrier is found (FFT, +-8 kHz) and moved to 0 Hz,
// filtered +-12.5 kHz and envelope detected. From the envelope:
//  - VOR: the 30 Hz AM and the 30 Hz FM of the 9960 Hz subcarrier are measured against the same 30 Hz phasor over 0.5 s
//    blocks (Hann) every 0.25 s; the radial is phase(FM 30 Hz) - phase(AM 30 Hz). A Doppler VOR gives the same answer.
//  - ILS: the depths of the 90 and 150 Hz AM; DDM = m90 - m150 (localizer, glide slope); marker beacons (400 / 1300 /
//    3000 Hz keyed AM) with their keying.
//  - The 1020 Hz identification read as Morse ([`IdentReader`]); the voice (ATIS) played 300 - 3000 Hz.

use super::*;

// ------------------------------------------------------------------ generator

/// Test signal settings (see `vor_gen.h`).
#[derive(Clone, Debug)]
pub struct VorGenConfig {
    pub rate: f64,
    /// Carrier to noise in 25 kHz; >= 99: none.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub amp: f64,
    pub seed: u64,
    /// 0 conventional VOR, 1 Doppler VOR, 2 localizer, 3 glide slope, 4 outer, 5 middle, 6 inner marker.
    pub kind: u8,
    pub radial_deg: f64,
    pub ddm: f64,
    pub tone30_hz: f64,
    pub sub_hz: f64,
    pub ident: String,
    pub ident_wpm: f64,
    pub ident_period: f64,
    pub ident_hz: f64,
    pub voice: bool,
    /// A reflection relative to the direct signal, dB (-99: none), its radial and its fading rate.
    pub refl_db: f64,
    pub refl_radial_deg: f64,
    pub refl_fade_hz: f64,
}

impl Default for VorGenConfig {
    fn default() -> Self {
        VorGenConfig {
            rate: RATE,
            snr_db: 40.0,
            cfo_hz: 0.0,
            amp: 0.2,
            seed: 1,
            kind: 0,
            radial_deg: 0.0,
            ddm: 0.0,
            tone30_hz: 30.0,
            sub_hz: 9960.0,
            ident: "DXB".into(),
            ident_wpm: 7.0,
            ident_period: 10.0,
            ident_hz: 1020.0,
            voice: true,
            refl_db: -99.0,
            refl_radial_deg: 0.0,
            refl_fade_hz: 0.0,
        }
    }
}

pub struct VorGen {
    pub(super) id: ModeId,
    pub(super) c: VorGenConfig,
    pub(super) n: u64,
    pub(super) carrier: C64,
    pub(super) ph30: f64,
    pub(super) ph_s: f64,
    pub(super) ph_id: f64,
    pub(super) ph90: f64,
    pub(super) ph150: f64,
    pub(super) ph_mk: f64,
    pub(super) ph_refl: f64,
    pub(super) sigma: f64,
    pub(super) key: Vec<(f64, f64)>,
    pub(super) key_len: f64,
    pub(super) v1: Bq,
    pub(super) v2: Bq,
    pub(super) v_prev: f64,
    pub(super) v_next: f64,
    pub(super) v_phase: f64,
    pub(super) v_rms: f64,
    pub(super) syl: f64,
    pub(super) rng: Noise,
    pub(super) id_on: bool,
    pub(super) mk_on: bool,
}

impl VorGen {
    pub fn new(id: ModeId, c: VorGenConfig) -> VorGen {
        let sigma = if c.snr_db >= 99.0 {
            0.0
        } else {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / (2.0 * 25e3)).sqrt()
        };
        let (key, key_len) = if c.ident.is_empty() {
            (Vec::new(), 0.0)
        } else {
            morse_schedule(&c.ident, c.ident_wpm)
        };
        VorGen {
            id,
            n: 0,
            carrier: C64::new(1.0, 0.0),
            ph30: 0.0,
            ph_s: 0.0,
            ph_id: 0.0,
            ph90: 0.0,
            ph150: 0.0,
            ph_mk: 0.0,
            ph_refl: 1.0,
            sigma,
            key,
            key_len,
            v1: Bq::bandpass(700.0, 0.9, 16000.0),
            v2: Bq::bandpass(1600.0, 0.9, 16000.0),
            v_prev: 0.0,
            v_next: 0.0,
            v_phase: 1.0,
            v_rms: 0.05,
            syl: 0.0,
            rng: Noise::new(c.seed),
            id_on: false,
            mk_on: false,
            c,
        }
    }

    pub(super) fn keyed(&self, t: f64) -> bool {
        if self.key.is_empty() || t < 0.5 {
            return false;
        }
        let tm = (t - 0.5) % self.c.ident_period.max(self.key_len + 0.5);
        self.key.iter().any(|&(a, b)| tm >= a && tm < b)
    }

    pub(super) fn marker_keyed(&self, t: f64) -> bool {
        match self.c.kind {
            4 => t % 0.5 < 0.375,
            6 => t % (1.0 / 6.0) < 1.0 / 12.0,
            5 => {
                let m = t % (0.5 + 1.0 / 6.0);
                m < 0.375 || (0.5..0.5 + 1.0 / 12.0).contains(&m)
            }
            _ => false,
        }
    }

    pub(super) fn voice_sample(&mut self) -> f64 {
        self.v_phase += 16000.0 / self.c.rate;
        while self.v_phase >= 1.0 {
            self.v_phase -= 1.0;
            self.v_prev = self.v_next;
            let w = self.rng.gauss();
            let y = self.v1.run(w) + 0.6 * self.v2.run(w);
            self.v_rms = 0.9995 * self.v_rms + 0.0005 * y * y;
            self.v_next = y / (self.v_rms + 1e-12).sqrt();
        }
        (self.v_prev + (self.v_next - self.v_prev) * self.v_phase) * self.syl * 0.45
    }

    pub(super) fn envelope(&self, radial: f64, vox: f64) -> f64 {
        let r = radial.to_radians();
        let c = &self.c;
        let mut e = 1.0;
        match c.kind {
            0 => {
                e += 0.3 * (self.ph30 - r).cos() + 0.3 * (self.ph_s + 16.0 * self.ph30.sin()).cos()
            }
            1 => {
                e += 0.3 * self.ph30.cos() + 0.3 * (self.ph_s + 16.0 * (self.ph30 + r).sin()).cos()
            }
            2 => {
                e += (0.2 + c.ddm / 2.0) * self.ph90.cos() + (0.2 - c.ddm / 2.0) * self.ph150.cos()
            }
            3 => {
                e += (0.4 + c.ddm / 2.0) * self.ph90.cos() + (0.4 - c.ddm / 2.0) * self.ph150.cos()
            }
            _ => {}
        }
        if c.kind >= 4 {
            let f = match c.kind {
                4 => 400.0,
                5 => 1300.0,
                _ => 3000.0,
            };
            if self.mk_on {
                e += 0.95 * (self.ph_mk * f).cos();
            }
        } else {
            if self.id_on {
                e += 0.1 * self.ph_id.cos();
            }
            if c.kind <= 1 && c.voice {
                e += 0.2 * vox;
            }
        }
        e.max(0.0)
    }
}

impl Generator for VorGen {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn generate(&mut self, out: &mut [C32]) {
        let rate = self.c.rate;
        let w_c = TWO_PI * self.c.cfo_hz / rate;
        let rot_c = C64::new(w_c.cos(), w_c.sin());
        let w30 = TWO_PI * self.c.tone30_hz / rate;
        let w_s = TWO_PI * self.c.sub_hz / rate;
        let w_id = TWO_PI * self.c.ident_hz / rate;
        let w90 = TWO_PI * 90.0 / rate;
        let w150 = TWO_PI * 150.0 / rate;
        let w_mk = TWO_PI / rate;
        let w_refl = TWO_PI * self.c.refl_fade_hz / rate;
        let a_refl = if self.c.refl_db > -98.0 {
            10f64.powf(self.c.refl_db / 20.0)
        } else {
            0.0
        };
        let wrap = |p: &mut f64, w: f64, top: f64| {
            *p += w;
            if *p >= top {
                *p -= top;
            }
        };
        for o in out.iter_mut() {
            if self.n & 63 == 0 {
                let t = self.n as f64 / rate;
                self.id_on = self.keyed(t);
                self.mk_on = self.marker_keyed(t);
                self.syl = (TWO_PI * 3.1 * t + 2.0 * (TWO_PI * 0.37 * t).sin())
                    .sin()
                    .max(0.0)
                    .powi(2);
                self.carrier /= self.carrier.norm();
            }
            let vox = if self.c.kind <= 1 && self.c.voice {
                self.voice_sample()
            } else {
                0.0
            };
            let mut s = self.carrier * (self.c.amp * self.envelope(self.c.radial_deg, vox));
            if a_refl > 0.0 {
                s += self.carrier
                    * C64::from_polar(1.0, self.ph_refl)
                    * (self.c.amp * a_refl * self.envelope(self.c.refl_radial_deg, vox));
            }
            if self.sigma > 0.0 {
                s += self.rng.cgauss(self.sigma);
            }
            *o = C32::new(s.re as f32, s.im as f32);
            self.n += 1;
            self.carrier *= rot_c;
            wrap(&mut self.ph30, w30, TWO_PI);
            wrap(&mut self.ph_s, w_s, TWO_PI);
            wrap(&mut self.ph_id, w_id, TWO_PI);
            wrap(&mut self.ph90, w90, TWO_PI);
            wrap(&mut self.ph150, w150, TWO_PI);
            wrap(&mut self.ph_mk, w_mk, TWO_PI * 10.0);
            wrap(&mut self.ph_refl, w_refl, TWO_PI);
        }
    }
}

/// The built-in VOR test signal: a conventional VOR on radial 135, ident DXB, 30 dB.
pub fn vor_test_gen() -> VorGen {
    VorGen::new(
        VOR_ID,
        VorGenConfig {
            radial_deg: 135.0,
            snr_db: 30.0,
            ..VorGenConfig::default()
        },
    )
}

/// The built-in ILS test signal: a localizer with DDM +0.05, ident IDXB, 30 dB.
pub fn ils_test_gen() -> VorGen {
    VorGen::new(
        ILS_ID,
        VorGenConfig {
            kind: 2,
            ddm: 0.05,
            ident: "IDXB".into(),
            voice: false,
            snr_db: 30.0,
            ..VorGenConfig::default()
        },
    )
}
