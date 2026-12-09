// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for CleanupSettings {
    fn default() -> Self {
        CleanupSettings {
            master: false,
            nr: false,
            nr_strength: 0.5,
            neural: false,
            neural_strength: 1.0,
            auto_notch: false,
            notch: false,
            notch_hz: 1000.0,
            notch_width: 0.5,
            level: false,
            level_target_db: -20.0,
            level_amount: 0.7,
            level_hold: true,
            gate: false,
            gate_offset_db: 9.0,
            voice: false,
            voice_amount: 0.6,
            deess: false,
            deess_amount: 0.5,
            sub_hp: false,
            rec_cleaned: false,
            skip_silence: false,
        }
    }
}

impl CleanupSettings {
    /// The values brought into their ranges (NaN gives the default).
    pub fn clamped(mut self) -> Self {
        let d = CleanupSettings::default();
        let cl =
            |v: f32, lo: f32, hi: f32, def: f32| if v.is_finite() { v.clamp(lo, hi) } else { def };
        self.nr_strength = cl(self.nr_strength, 0.0, 1.0, d.nr_strength);
        self.neural_strength = cl(self.neural_strength, 0.0, 1.0, d.neural_strength);
        self.notch_hz = cl(self.notch_hz, 20.0, 20000.0, d.notch_hz);
        self.notch_width = cl(self.notch_width, 0.0, 1.0, d.notch_width);
        self.level_target_db = cl(self.level_target_db, -40.0, -6.0, d.level_target_db);
        self.level_amount = cl(self.level_amount, 0.0, 1.0, d.level_amount);
        self.gate_offset_db = cl(self.gate_offset_db, 3.0, 30.0, d.gate_offset_db);
        self.voice_amount = cl(self.voice_amount, 0.0, 1.0, d.voice_amount);
        self.deess_amount = cl(self.deess_amount, 0.0, 1.0, d.deess_amount);
        self
    }

    pub fn with_master(mut self, on: bool) -> Self {
        self.master = on;
        self
    }
}

impl AudioProfile {
    pub const ALL: [AudioProfile; 8] = [
        AudioProfile::Off,
        AudioProfile::Generic,
        AudioProfile::Am,
        AudioProfile::Nfm,
        AudioProfile::Wfm,
        AudioProfile::Ssb,
        AudioProfile::Cw,
        AudioProfile::DigitalVoice,
    ];

    pub fn name(self) -> &'static str {
        match self {
            AudioProfile::Off => "Data (off)",
            AudioProfile::Generic => "Generic",
            AudioProfile::Am => "AM / airband",
            AudioProfile::Nfm => "NFM / VHF / UHF",
            AudioProfile::Wfm => "WFM broadcast",
            AudioProfile::Ssb => "SSB / HF",
            AudioProfile::Cw => "CW",
            AudioProfile::DigitalVoice => "Digital voice",
        }
    }

    /// The defaults for this kind of mode (master off: the user turns it on).
    pub fn preset(self) -> CleanupSettings {
        let mut s = CleanupSettings::default();
        match self {
            AudioProfile::Off => {}
            AudioProfile::Generic => {
                s.nr = true;
                s.nr_strength = 0.5;
                s.auto_notch = true;
                s.level = true;
                s.level_amount = 0.6;
            }
            AudioProfile::Am => {
                s.nr = true;
                s.nr_strength = 0.5;
                s.auto_notch = true;
                s.level = true;
                s.level_amount = 0.8;
                s.gate = true;
                s.gate_offset_db = 10.0;
                s.voice = true;
                s.voice_amount = 0.3;
            }
            AudioProfile::Nfm => {
                s.nr = true;
                s.nr_strength = 0.6;
                s.auto_notch = true;
                s.level = true;
                s.level_amount = 0.7;
                s.gate = true;
                s.gate_offset_db = 9.0;
                s.voice = true;
                s.voice_amount = 0.5;
                s.deess = true;
                s.deess_amount = 0.4;
                s.sub_hp = true;
            }
            AudioProfile::Wfm => {
                // music: no noise reduction, no gate, a gentle leveller + limiter
                s.level = true;
                s.level_amount = 0.4;
                s.level_hold = false;
                s.level_target_db = -18.0;
            }
            AudioProfile::Ssb => {
                s.nr = true;
                s.nr_strength = 0.7;
                s.auto_notch = true;
                s.level = true;
                s.level_amount = 0.8;
                s.voice = true;
                s.voice_amount = 0.4;
            }
            AudioProfile::Cw => {
                // the auto notch would remove the wanted tone
                s.nr = true;
                s.nr_strength = 0.3;
                s.level = true;
                s.level_amount = 0.5;
            }
            AudioProfile::DigitalVoice => {
                s.level = true;
                s.level_amount = 0.5;
            }
        }
        s
    }
}

pub(super) fn db_to_lin(db: f32) -> f32 {
    10f32.powf(db * 0.05)
}

pub(super) fn one_pole(tau: f32, rate: f32) -> f32 {
    1.0 - (-1.0 / (tau * rate).max(1e-6)).exp()
}

pub(super) fn soft_lim(x: f32) -> f32 {
    let (a, k) = (x.abs(), 0.8f32);
    if a <= k {
        return x;
    }
    let y = k + (1.0 - k) * ((a - k) / (1.0 - k)).tanh();
    if x < 0.0 { -y } else { y }
}

impl Fft {
    pub(crate) fn new(n: usize) -> Fft {
        let lg = n.trailing_zeros();
        let wr = (0..n / 2)
            .map(|i| (2.0 * PI * i as f32 / n as f32).cos())
            .collect();
        let wi = (0..n / 2)
            .map(|i| -(2.0 * PI * i as f32 / n as f32).sin())
            .collect();
        let rev = (0..n)
            .map(|i| {
                if lg == 0 {
                    0
                } else {
                    i.reverse_bits() >> (usize::BITS - lg)
                }
            })
            .collect();
        Fft { n, wr, wi, rev }
    }
    pub(crate) fn run(&self, re: &mut [f32], im: &mut [f32]) {
        let n = self.n;
        for i in 0..n {
            let j = self.rev[i];
            if j > i {
                re.swap(i, j);
                im.swap(i, j);
            }
        }
        let mut len = 2;
        while len <= n {
            let half = len / 2;
            let step = n / len;
            for s in (0..n).step_by(len) {
                for k in 0..half {
                    let (cr, ci) = (self.wr[k * step], self.wi[k * step]);
                    let (a, b) = (s + k, s + k + half);
                    let tr = re[b] * cr - im[b] * ci;
                    let ti = re[b] * ci + im[b] * cr;
                    re[b] = re[a] - tr;
                    im[b] = im[a] - ti;
                    re[a] += tr;
                    im[a] += ti;
                }
            }
            len <<= 1;
        }
    }
}

impl Svf {
    pub(crate) fn set(&mut self, f: f32, q: f32, rate: f32) {
        let g = (PI * f.min(0.45 * rate) / rate).tan();
        self.k = 1.0 / q;
        self.a1 = 1.0 / (1.0 + g * (g + self.k));
        self.a2 = g * self.a1;
        self.a3 = g * self.a2;
    }
    pub(crate) fn bp(&mut self, v0: f32) -> f32 {
        let v3 = v0 - self.ic2;
        let v1 = self.a1 * self.ic1 + self.a2 * v3;
        let v2 = self.ic2 + self.a2 * self.ic1 + self.a3 * v3;
        self.ic1 = 2.0 * v1 - self.ic1 + TINY;
        self.ic2 = 2.0 * v2 - self.ic2;
        self.k * v1
    }
    pub(crate) fn reset(&mut self) {
        self.ic1 = 0.0;
        self.ic2 = 0.0;
    }
}

impl Default for Biquad {
    fn default() -> Self {
        Biquad {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }
}

impl Biquad {
    pub(super) fn set(&mut self, b: [f32; 3], a: [f32; 3]) {
        self.b0 = b[0] / a[0];
        self.b1 = b[1] / a[0];
        self.b2 = b[2] / a[0];
        self.a1 = a[1] / a[0];
        self.a2 = a[2] / a[0];
    }
    pub(crate) fn highpass(f: f32, q: f32, rate: f32) -> Biquad {
        let w = 2.0 * PI * f / rate;
        let (c, al) = (w.cos(), w.sin() / (2.0 * q));
        let mut b = Biquad::default();
        b.set(
            [(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0],
            [1.0 + al, -2.0 * c, 1.0 - al],
        );
        b
    }
    pub(super) fn peaking(f: f32, q: f32, gain_db: f32, rate: f32) -> Biquad {
        let a = 10f32.powf(gain_db / 40.0);
        let w = 2.0 * PI * f / rate;
        let (c, al) = (w.cos(), w.sin() / (2.0 * q));
        let mut b = Biquad::default();
        b.set(
            [1.0 + al * a, -2.0 * c, 1.0 - al * a],
            [1.0 + al / a, -2.0 * c, 1.0 - al / a],
        );
        b
    }
    pub(crate) fn run(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2 + TINY;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
    pub(crate) fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

impl Ramp {
    pub(super) fn step(&mut self, target: f32, c: f32) -> f32 {
        self.v += (target - self.v) * c;
        self.v
    }
    pub(super) fn idle(&self, target: f32) -> bool {
        target <= 0.0 && self.v < 1e-4
    }
}
