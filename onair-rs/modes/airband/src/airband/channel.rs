// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Airband AM voice, 118-137 MHz (25 kHz and 8.33 kHz channels) and the military UHF air band 225-400 MHz (port of
// `core/src/airband/airband_rx.cpp` and `airband_gen.cpp`, with a simpler band watch than `airband_auto.cpp` /
// `airband_seen.cpp`).
//
// Every channel of the list (or found by the band watch) is mixed to 0 Hz and decimated to 48 kHz, filtered to its
// spacing (8.33 kHz: pass 3.4 kHz; 25 kHz: pass 5 kHz) and decimated to 16 kHz, and demodulated with a Costas-type
// synchronous AM loop that falls back to the envelope where it does not hold. The squelch runs every 128 samples on a
// 256-point spectrum: the carrier must stand `squelch` dB over the channel's noise floor (median of the pass band) and
// out of its neighbouring bins, twice in a row; it closes after the hang time. Open channels are mixed to 48 kHz audio
// 60 ms late, so the squelch has decided before a sample plays. Each transmission is one decode (channel, start, length,
// SNR, two carriers at once). The radio's tuning error is the median carrier offset of the open channels.

use super::*;

#[derive(Clone, Debug)]
pub struct ChannelCfg {
    pub freq: f64,
    pub is833: bool,
    pub label: String,
}

pub(super) struct Chan {
    pub(super) cfg: ChannelCfg,
    pub(super) sp: Spacing,
    pub(super) auto: bool,
    pub(super) in_band: bool,
    pub(super) osc: C64,
    pub(super) rot: C64,
    pub(super) renorm: u32,
    pub(super) d1: DecimFir,
    pub(super) d2: DecimFir,
    pub(super) fine_ph: f64,
    pub(super) fine_step: f64,
    pub(super) ring: Vec<C64>,
    pub(super) n_ch: i64,
    pub(super) pll_ph: f64,
    pub(super) pll_f: f64,
    pub(super) lock_i: f64,
    pub(super) lock_q: f64,
    pub(super) car_sign: f64,
    pub(super) hp: Bq,
    pub(super) lp1: Bq,
    pub(super) lp2: Bq,
    pub(super) aud: VecDeque<f32>,
    pub(super) aud_base: i64,
    pub(super) floor: f64,
    pub(super) prev_det: bool,
    pub(super) prev_k: i32,
    pub(super) car_k: i32,
    pub(super) active: bool,
    pub(super) t_open: f64,
    pub(super) last_det: f64,
    pub(super) amp: f64,
    pub(super) done: VecDeque<(f64, f64)>,
    pub(super) snr: f32,
    pub(super) peak_snr: f32,
    pub(super) lev_acc: f64,
    pub(super) lev_n: u32,
    pub(super) het: bool,
    pub(super) het_n: u32,
    pub(super) gate: f32,
    pub(super) tx: u64,
    pub(super) car_hz: f64,
    pub(super) last_end: f64,
}

impl Chan {
    pub(super) fn new(
        cfg: ChannelCfg,
        auto: bool,
        dial: f64,
        tune_err: f64,
        aud_base: i64,
    ) -> Chan {
        let sp = if cfg.is833 { SP833 } else { SP25 };
        let pos = cfg.freq - dial;
        let n2 = ((5.5 * MID / (sp.stop - sp.pass)).ceil() as usize).clamp(31, 401) | 1;
        let mut c = Chan {
            sp,
            auto,
            in_band: pos.abs() + 12_500.0 + 12_000.0 < 0.45 * RATE,
            osc: C64::new(1.0, 0.0),
            rot: C64::from_polar(1.0, -TWO_PI * pos / RATE),
            renorm: 0,
            d1: DecimFir::new(lowpass(16_000.0 / RATE, 207), 25),
            d2: DecimFir::new(lowpass((sp.pass + sp.stop) / 2.0 / MID, n2), 3),
            fine_ph: 0.0,
            fine_step: -TWO_PI * tune_err / MID,
            ring: vec![C64::new(0.0, 0.0); BLOCK],
            n_ch: 0,
            pll_ph: 0.0,
            pll_f: 0.0,
            lock_i: 0.0,
            lock_q: 0.0,
            car_sign: 1.0,
            hp: Bq::highpass(300.0, std::f64::consts::FRAC_1_SQRT_2, FC),
            lp1: Bq::lowpass(3000.0, 0.5412, FC),
            lp2: Bq::lowpass(3000.0, 1.3066, FC),
            aud: VecDeque::new(),
            aud_base,
            floor: -1.0,
            prev_det: false,
            prev_k: 0,
            car_k: 0,
            active: false,
            t_open: 0.0,
            last_det: 0.0,
            amp: 0.0,
            done: VecDeque::new(),
            snr: -99.0,
            peak_snr: 0.0,
            lev_acc: 0.0,
            lev_n: 0,
            het: false,
            het_n: 0,
            gate: 0.0,
            tx: 0,
            car_hz: 0.0,
            last_end: -1.0,
            cfg,
        };
        // the channel's own clock starts where the audio of the others is (a channel added while running)
        c.n_ch = (aud_base as f64 * FC / AUD).round() as i64;
        c
    }
    pub(super) fn name(&self) -> String {
        channel_name(self.cfg.freq, self.cfg.is833)
    }
}

/// The squelch of one hop; Some((start s, length s, peak SNR, level dB, two carriers)) when a transmission ended.
pub(super) fn block(c: &mut Chan, sql: f64, hang: f64) -> Option<(f64, f64, f32, f32, bool)> {
    let mut b: Vec<C64> = (0..BLOCK)
        .map(|i| {
            c.ring[(c.n_ch as usize + i) % BLOCK]
                * (0.5 - 0.5 * (TWO_PI * i as f64 / BLOCK as f64).cos())
        })
        .collect();
    fft(&mut b);
    let win_pow = 0.375 * BLOCK as f64;
    let bin = FC / BLOCK as f64;
    let p = |k: i32| b[k.rem_euclid(BLOCK as i32) as usize].norm_sqr() / win_pow;
    let kp = (c.sp.pass / bin) as i32;
    let kw = (c.sp.window / bin) as i32;
    let pb: Vec<f64> = (-kp..=kp).map(p).collect();
    let med = median(&pb) / 0.693;
    if !med.is_finite() {
        return None;
    }
    if c.floor < 0.0 {
        c.floor = med;
    } else if med < c.floor {
        c.floor += 0.3 * (med - c.floor);
    } else if !c.active {
        c.floor += 0.004 * (med - c.floor);
    }
    let nb0 = c.floor.max(1e-30);
    let (mut best, mut bp) = (0i32, -1.0);
    for k in -kw..=kw {
        if p(k) > bp {
            bp = p(k);
            best = k;
        }
    }
    let csnr = |k: i32| -> (f64, f64) {
        let s3 = p(k - 1) + p(k) + p(k + 1);
        let a2 = ((s3 - 3.0 * nb0) / BLOCK as f64).max(0.0);
        (10.0 * (a2 / (nb0 * c.sp.noise_bw / FC) + 1e-12).log10(), a2)
    };
    let (snr, a2) = csnr(best);
    let mut het = false;
    for k in -kw..=kw {
        if (k - best).abs() < 4 || p(k) < p(k - 1) || p(k) < p(k + 1) {
            continue;
        }
        // AM sidebands come in pairs around the carrier; a second carrier stands alone
        let m = 2 * best - k;
        if p(m - 1).max(p(m)).max(p(m + 1)) > 0.25 * p(k) {
            continue;
        }
        let (s2, _) = csnr(k);
        if s2 > sql && s2 > snr - 20.0 {
            het = true;
            break;
        }
    }
    c.snr = snr as f32;
    let thr = if c.active { sql - 3.0 } else { sql };
    let prom = (p(best - 1) + p(best) + p(best + 1)) / (3.0 * med.max(1e-30));
    let det = snr >= thr && prom >= 8.0 && (!c.active || (best - c.car_k).abs() <= 2);
    let s0 = (c.n_ch - BLOCK as i64) as f64;
    let mut ended = None;
    if det {
        let confirm = c.active || (c.prev_det && (best - c.prev_k).abs() <= 2);
        if confirm {
            if !c.active {
                c.active = true;
                c.t_open = s0 - HOP as f64 + BLOCK as f64 / 4.0;
                c.amp = a2.sqrt();
                c.peak_snr = snr as f32;
                c.lev_acc = 0.0;
                c.lev_n = 0;
                c.het = false;
                c.het_n = 0;
            } else {
                c.amp += 0.3 * (a2.sqrt() - c.amp);
            }
            c.last_det = s0 + 0.75 * BLOCK as f64;
            c.peak_snr = c.peak_snr.max(snr as f32);
            c.lev_acc += a2;
            c.lev_n += 1;
            if het {
                c.het_n += 1;
            }
            c.het = c.het_n >= 3 && c.het_n * 5 >= c.lev_n;
            let (y0, y1, y2) = (p(best - 1), p(best), p(best + 1));
            let dn = y0 - 2.0 * y1 + y2;
            let fk = (best as f64
                + if dn.abs() > 0.0 {
                    0.5 * (y0 - y2) / dn
                } else {
                    0.0
                })
                * bin;
            c.car_hz = fk;
            if (c.pll_f * FC / TWO_PI - fk).abs() > 0.5 * bin {
                c.pll_f = TWO_PI * fk / FC;
            }
        }
        c.prev_det = true;
        c.prev_k = best;
        if c.active {
            c.car_k = best;
        }
    } else {
        c.prev_det = false;
        if c.active && c.n_ch as f64 - c.last_det > hang * FC {
            c.active = false;
            c.done.push_back((c.t_open, c.last_det + hang * FC));
            c.tx += 1;
            c.last_end = c.last_det / FC;
            let lev = if c.lev_n > 0 {
                db(c.lev_acc / c.lev_n as f64) as f32
            } else {
                -200.0
            };
            ended = Some((
                (c.t_open / FC).max(0.0),
                ((c.last_det - c.t_open) / FC).max(0.0),
                c.peak_snr,
                lev,
                c.het,
            ));
        }
    }
    while c
        .done
        .front()
        .is_some_and(|d| d.1 < c.n_ch as f64 - 3.0 * FC)
    {
        c.done.pop_front();
    }
    if c.done.len() > 64 {
        c.done.pop_front();
    }
    ended
}
