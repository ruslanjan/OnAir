// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! WINMOR (Rick Muething KN6KB, protocol specification Rev 1.0.6, public domain) on HF: frame pilot detection only. A single
//! 1500 Hz carrier, 93.75 baud DBPSK alternating every symbol for at least 24 symbols, one same-phase symbol (frame sync) and
//! four 46.875 baud 4FSK symbols (frame type). The specification does not define the 4FSK symbol-to-bits mapping, the
//! Reed-Solomon generator or the callsign packing, so the frames cannot be read; the tuning error and the raw frame-type tones
//! are reported. Port of core/src/xlink/winmor.cpp.

use super::rx::Row;
use crate::halow::phy::fft_plan;
use rusty_air_sdr_core::Complex32;
use rustfft::num_complex::Complex64;
use std::f64::consts::PI;

/// Complex samples per second, the dial frequency at 0 Hz, upper sideband.
pub const RATE: f64 = 12000.0;
const SYM: i64 = 128;
const WIN: i64 = SYM * 20;
const NEED_PRE: i64 = SYM * 8;
const FSK_TONES: [f64; 8] = [
    1312.5, 1359.375, 1406.25, 1453.125, 1546.875, 1593.75, 1640.625, 1687.5,
];
const FFT2: usize = 4096;
const KEEP: i64 = SYM * 60;

#[derive(Clone, Copy, Debug, Default)]
pub struct Pilot {
    pub offset_hz: f64,
    pub tones: [i32; 4],
    pub symbols: i32,
    pub metric: f32,
}

#[derive(Default)]
pub struct PilotFinder {
    b: Vec<Complex32>,
    base: i64,
    n: i64,
    hold: i64,
    trig: Option<i64>,
    run: i64,
    c: Complex64,
    p: f64,
}

fn c64(v: Complex32) -> Complex64 {
    Complex64::new(f64::from(v.re), f64::from(v.im))
}

impl PilotFinder {
    fn at(&self, i: i64) -> Complex32 {
        self.b
            .get((i - self.base) as usize)
            .copied()
            .unwrap_or_default()
    }

    pub fn feed(&mut self, x: &[Complex32], rows: &mut Vec<Row>) {
        for &now in x {
            self.b.push(now);
            let m = self.n;
            self.n += 1;
            if let Some(t) = self.trig
                && m >= t + SYM * 34
            {
                if let Some(p) = self.analyse(t) {
                    rows.push(Row {
                        proto: "WINMOR",
                        id: "WINMOR".into(),
                        kind: "pilot".into(),
                        detail: format!(
                            "pilot {} symbols, tones {} {} {} {} (raw)",
                            p.symbols, p.tones[0], p.tones[1], p.tones[2], p.tones[3]
                        ),
                        cfo_hz: p.offset_hz,
                        ..Row::default()
                    });
                }
                self.trig = None;
            }
            if m >= SYM {
                self.c += c64(now) * c64(self.at(m - SYM)).conj();
            }
            self.p += f64::from(now.norm_sqr());
            if m >= WIN {
                let a = self.at(m - WIN);
                self.p -= f64::from(a.norm_sqr());
                if m >= WIN + SYM {
                    self.c -= c64(a) * c64(self.at(m - WIN - SYM)).conj();
                }
            }
            // exact sums now and then: the sliding ones drift
            if m % (1 << 16) == 0 && m >= WIN + SYM {
                self.p = (m - WIN + 1..=m)
                    .map(|i| f64::from(self.at(i).norm_sqr()))
                    .sum();
                self.c = (m - WIN + 1..=m)
                    .map(|i| c64(self.at(i)) * c64(self.at(i - SYM)).conj())
                    .sum();
            }
            if m < SYM || m < self.hold || self.trig.is_some() || self.p < 1e-12 {
                continue;
            }
            if self.c.norm() / self.p > 0.75 {
                self.run += 1;
            } else {
                self.run = 0;
            }
            if self.run >= NEED_PRE + SYM * 4 {
                self.trig = Some(m);
                self.hold = m + SYM * 45;
                self.run = 0;
            }
        }
        if self.n - self.base > KEEP * 2 {
            let cut = self.n - KEEP - self.base;
            self.b.drain(..cut as usize);
            self.base += cut;
        }
    }

    fn analyse(&self, m: i64) -> Option<Pilot> {
        if m - self.base < 8 * SYM {
            return None;
        }
        // the pilot's frequency: y^2 removes the BPSK and leaves a tone at twice the carrier
        let avail = (FFT2 as i64).min(m - self.base);
        let mut v = vec![Complex32::default(); FFT2];
        for i in 0..avail {
            let y = self.at(m - avail + i);
            v[i as usize] = y * y;
        }
        fft_plan(FFT2, false).process(&mut v);
        let (mut kb, mut best) = (None, 0f64);
        for k in (2600.0 / RATE * FFT2 as f64) as usize..=(3400.0 / RATE * FFT2 as f64) as usize {
            let e = f64::from(v[k].norm_sqr());
            if e > best {
                best = e;
                kb = Some(k);
            }
        }
        let kb = kb?;
        let avg = v[..FFT2 / 2]
            .iter()
            .map(|x| f64::from(x.norm_sqr()))
            .sum::<f64>()
            / (FFT2 / 2) as f64;
        if best < 30.0 * avg {
            return None;
        }
        let off = kb as f64 * RATE / FFT2 as f64 / 2.0 - 1500.0;
        if off.abs() > 200.0 {
            return None;
        }
        // symbol timing: the offset that makes the last 8 symbols alternate best
        let c0 = m - 8 * SYM;
        let w = -2.0 * PI * (1500.0 + off) / RATE;
        let sym_at = |start: i64| -> Complex64 {
            (20..SYM - 20)
                .map(|j| c64(self.at(start + j)) * Complex64::from_polar(1.0, w * j as f64))
                .sum()
        };
        let base2 = 2.0 * PI * (1500.0 + off) * SYM as f64 / RATE;
        let rot = Complex64::from_polar(1.0, -base2);
        let (mut bt, mut bm) = (0i64, -1e30f64);
        for t in (0..SYM).step_by(4) {
            let mut me = 0.0;
            let mut prev = sym_at(c0 + t);
            for s in 1..7 {
                let a = sym_at(c0 + t + s * SYM);
                me += if (a * prev.conj() * rot).re < 0.0 {
                    1.0
                } else {
                    -1.0
                };
                prev = a;
            }
            if me > bm {
                bm = me;
                bt = t;
            }
        }
        if bm < 4.0 {
            return None;
        }
        // walk forward until the alternation stops (the frame sync symbol)
        let pos = c0 + bt;
        let mut prev = sym_at(pos);
        let mut count = 1;
        let mut sync_at = None;
        for s in 0..40 {
            let p = pos + (s + 1) * SYM;
            if p + SYM >= self.n {
                return None;
            }
            let a = sym_at(p);
            if (a * prev.conj() * rot).re > 0.0 {
                sync_at = Some(p);
                break;
            }
            count += 1;
            prev = a;
        }
        let sync_at = sync_at?;
        let mut pl = Pilot {
            offset_hz: off,
            tones: [-1; 4],
            symbols: count,
            metric: bm as f32,
        };
        let f0 = sync_at + SYM;
        for s in 0..4 {
            let st = f0 + s * 256;
            if st + 256 > self.n {
                break;
            }
            let (mut bt2, mut bi) = (-1f64, -1);
            for (t, tone) in FSK_TONES.iter().enumerate() {
                let wt = -2.0 * PI * (tone + off) / RATE;
                let a: Complex64 = (0..256)
                    .map(|j| c64(self.at(st + j)) * Complex64::from_polar(1.0, wt * j as f64))
                    .sum();
                if a.norm_sqr() > bt2 {
                    bt2 = a.norm_sqr();
                    bi = t as i32;
                }
            }
            pl.tones[s as usize] = bi;
        }
        (pl.tones[3] >= 0).then_some(pl)
    }
}

/// Test signal: a pilot of `pilot_symbols`, the frame sync, four frame-type tones, `extra` more 4FSK symbols.
pub fn tx_pilot_frame(
    pilot_symbols: usize,
    tones: &[usize; 4],
    offset_hz: f64,
    extra: usize,
) -> Vec<Complex32> {
    let mut out = Vec::new();
    let mut ph = 0.4f64;
    let mut emit = |f: f64, n: usize, amp: f64| {
        let wn = 2.0 * PI * (f + offset_hz) / RATE;
        for j in 0..n {
            let e = amp * (PI * (j as f64 + 0.5) / n as f64).sin();
            out.push(Complex32::new((e * ph.cos()) as f32, (e * ph.sin()) as f32));
            ph += wn;
        }
    };
    let mut level = 1.0;
    for _ in 0..pilot_symbols {
        emit(1500.0, SYM as usize, level);
        level = -level;
    }
    level = -level;
    emit(1500.0, SYM as usize, level);
    for t in tones {
        emit(FSK_TONES[t & 7], 256, 1.0);
    }
    for s in 0..extra {
        emit(FSK_TONES[(s * 3 + 2) % 8], 256, 1.0);
    }
    out
}
