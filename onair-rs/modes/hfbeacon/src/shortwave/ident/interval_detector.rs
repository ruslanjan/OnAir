// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl IntervalDetector {
    pub fn new(rate: usize) -> IntervalDetector {
        let n = 1 << 13;
        IntervalDetector {
            rate: rate.clamp(8000, 192_000),
            hop: n / 2,
            n,
            buf: vec![0.0; n],
            fill: 0,
            chroma: VecDeque::new(),
            period: 0.0,
            strength: 0.0,
            period_frames: 0,
            since: 0,
            fft: FftPlan::new(n),
            z: vec![Complex32::default(); n],
        }
    }
    pub fn reset(&mut self) {
        self.fill = 0;
        self.chroma.clear();
        self.period = 0.0;
        self.strength = 0.0;
        self.period_frames = 0;
        self.since = 0;
    }
    pub fn repeating(&self) -> bool {
        self.strength >= 0.6
    }
    pub fn period_sec(&self) -> f32 {
        self.period
    }
    pub fn strength(&self) -> f32 {
        self.strength
    }

    pub fn push(&mut self, mut x: &[f32]) {
        while !x.is_empty() {
            let t = x.len().min(self.n - self.fill);
            for (d, &s) in self.buf[self.fill..self.fill + t].iter_mut().zip(&x[..t]) {
                *d = if s.is_finite() { s } else { 0.0 };
            }
            self.fill += t;
            x = &x[t..];
            if self.fill < self.n {
                continue;
            }
            let n = self.n;
            for i in 0..n {
                let w = 0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / n as f64).cos();
                self.z[i] = Complex32::new(self.buf[i] * w as f32, 0.0);
            }
            self.fft.run(&mut self.z);
            let mut c = [0f32; 12];
            let bin = self.rate as f64 / n as f64;
            let lo = (100.0 / bin) as usize;
            let hi = ((2500.0 / bin) as usize).min(n / 2);
            for k in lo.max(1)..hi {
                let midi = 69.0 + 12.0 * (k as f64 * bin / 440.0).log2();
                let nn = (midi.round() as i64).rem_euclid(12) as usize;
                c[nn] += self.z[k].norm_sqr();
            }
            let s: f64 = c.iter().map(|&v| (v as f64) * (v as f64)).sum();
            let nrm = s.max(1e-30).sqrt() as f32;
            c.iter_mut().for_each(|v| *v /= nrm);
            self.chroma.push_back(c);
            let cap = (60.0 * self.rate as f64 / self.hop as f64) as usize;
            while self.chroma.len() > cap {
                self.chroma.pop_front();
            }
            self.buf.copy_within(self.hop.., 0);
            self.fill = n - self.hop;
            self.since += 1;
            let every = ((self.rate / self.hop) * 2).max(1) as u64;
            if self.since.is_multiple_of(every) {
                self.analyse();
            }
        }
    }

    pub(super) fn dot(a: &[f32; 12], b: &[f32; 12]) -> f64 {
        a.iter().zip(b).map(|(&x, &y)| x as f64 * y as f64).sum()
    }

    pub(super) fn analyse(&mut self) {
        let n = self.chroma.len();
        let fr = self.rate as f64 / self.hop as f64;
        if n < (8.0 * fr) as usize {
            return;
        }
        let lo = (1.0 * fr) as usize;
        let hi = (n / 2).min((30.0 * fr) as usize);
        if hi < lo {
            return;
        }
        let mut sim = vec![0f32; hi + 1];
        let mut best = 0f32;
        for k in lo..=hi {
            let (mut sum, mut cnt) = (0.0, 0usize);
            let mut i = k;
            while i < n {
                sum += Self::dot(&self.chroma[i], &self.chroma[i - k]);
                cnt += 1;
                i += 2;
            }
            sim[k] = if cnt > 0 {
                (sum / cnt as f64) as f32
            } else {
                0.0
            };
            best = best.max(sim[k]);
        }
        // a melody repeats at every multiple of its loop: the shortest lag nearly as good as the best, at a local top
        let mut bk = 0;
        for k in lo..=hi {
            let top = (k == lo || sim[k] >= sim[k - 1]) && (k == hi || sim[k] >= sim[k + 1]);
            if top && sim[k] >= best - 0.04 {
                bk = k;
                break;
            }
        }
        if bk > 0 {
            best = sim[bk];
        }
        let (mut base, mut cnt) = (0.0, 0usize);
        let mut i = n / 2;
        while i < n {
            let mut j = 0;
            while j < n / 2 {
                base += Self::dot(&self.chroma[i], &self.chroma[j]);
                cnt += 1;
                j += 7;
            }
            i += 3;
        }
        let base = if cnt > 0 { base / cnt as f64 } else { 0.0 };
        self.strength = if bk > 0 {
            ((best as f64 - base) / (1.0 - base).max(1e-3)).clamp(0.0, 1.0) as f32
        } else {
            0.0
        };
        if bk > 0 {
            self.period = (bk as f64 / fr) as f32;
            self.period_frames = bk;
        } else {
            self.period = 0.0;
            self.period_frames = 0;
        }
    }

    /// The melody as a chroma loop (for "teach this signal"), empty until repeating().
    pub fn fingerprint(&self) -> Vec<f32> {
        let p = self.period_frames;
        let n = self.chroma.len();
        if !self.repeating() || p == 0 || n < 2 * p {
            return Vec::new();
        }
        let mut fp = vec![0f32; p * 12];
        let mut reps = 0;
        let mut e = n;
        while e >= p {
            for i in 0..p {
                for m in 0..12 {
                    fp[i * 12 + m] += self.chroma[e - p + i][m];
                }
            }
            reps += 1;
            e -= p;
        }
        fp.iter_mut().for_each(|v| *v /= reps as f32);
        fp
    }

    /// 0..1, invariant to where the loop starts.
    pub fn matches(a: &[f32], b: &[f32]) -> f32 {
        if a.is_empty()
            || b.is_empty()
            || !a.len().is_multiple_of(12)
            || !b.len().is_multiple_of(12)
        {
            return 0.0;
        }
        let (na, nb) = (a.len() / 12, b.len() / 12);
        if na.abs_diff(nb) * 4 > na.max(nb) {
            return 0.0;
        }
        let mut best = 0.0f64;
        let n = na.min(nb);
        let mut sh = 0;
        while sh < nb {
            let (mut ab, mut aa, mut bb) = (0.0f64, 0.0f64, 0.0f64);
            for i in 0..n {
                for m in 0..12 {
                    let x = a[i * 12 + m] as f64;
                    let y = b[((i + sh) % nb) * 12 + m] as f64;
                    ab += x * y;
                    aa += x * x;
                    bb += y * y;
                }
            }
            best = best.max(ab / (aa * bb).max(1e-30).sqrt());
            sh += (nb / 256).max(1);
        }
        best as f32
    }
}

/// A shortwave broadcast band (ITU RR Art. 5, as the HFCC uses), kHz: the widest edges over the three regions.
pub struct SwBand {
    pub name: &'static str,
    pub start_khz: f64,
    pub end_khz: f64,
    pub tropical: bool,
}

pub const BANDS: [SwBand; 14] = [
    SwBand {
        name: "120 m",
        start_khz: 2300.0,
        end_khz: 2498.0,
        tropical: true,
    },
    SwBand {
        name: "90 m",
        start_khz: 3200.0,
        end_khz: 3400.0,
        tropical: true,
    },
    SwBand {
        name: "75 m",
        start_khz: 3900.0,
        end_khz: 4000.0,
        tropical: false,
    },
    SwBand {
        name: "60 m",
        start_khz: 4750.0,
        end_khz: 5060.0,
        tropical: true,
    },
    SwBand {
        name: "49 m",
        start_khz: 5900.0,
        end_khz: 6200.0,
        tropical: false,
    },
    SwBand {
        name: "41 m",
        start_khz: 7200.0,
        end_khz: 7450.0,
        tropical: false,
    },
    SwBand {
        name: "31 m",
        start_khz: 9400.0,
        end_khz: 9900.0,
        tropical: false,
    },
    SwBand {
        name: "25 m",
        start_khz: 11600.0,
        end_khz: 12100.0,
        tropical: false,
    },
    SwBand {
        name: "22 m",
        start_khz: 13570.0,
        end_khz: 13870.0,
        tropical: false,
    },
    SwBand {
        name: "19 m",
        start_khz: 15100.0,
        end_khz: 15800.0,
        tropical: false,
    },
    SwBand {
        name: "16 m",
        start_khz: 17480.0,
        end_khz: 17900.0,
        tropical: false,
    },
    SwBand {
        name: "15 m",
        start_khz: 18900.0,
        end_khz: 19020.0,
        tropical: false,
    },
    SwBand {
        name: "13 m",
        start_khz: 21450.0,
        end_khz: 21850.0,
        tropical: false,
    },
    SwBand {
        name: "11 m",
        start_khz: 25670.0,
        end_khz: 26100.0,
        tropical: false,
    },
];

pub fn band_at(khz: f64) -> Option<&'static SwBand> {
    BANDS
        .iter()
        .find(|b| khz >= b.start_khz && khz <= b.end_khz)
}
