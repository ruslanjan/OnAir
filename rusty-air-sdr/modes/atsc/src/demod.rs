// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The 8-VSB demodulator: pilot search in an averaged spectrum, matched filter and resampler to 2 samples per symbol,
//! pilot carrier loop, DC and gain, segment sync search and symbol clock, field sync, the per-field equaliser and the
//! field decoder. It turns complex samples (the 6 MHz channel centred on 0 Hz) into transport packets.
use crate::eq::{self, Taps, View};
use crate::fec::{
    DATA_SEGS, FIELD_SEGS, FIELD_SYMS, FieldDecoder, FieldStats, PN63, PN511, SEG_SYMS,
    SYMBOL_RATE, TS_BYTES, field_sync_levels, level_of,
};
use crate::modulator::rrc_value;
use rusty_air_sdr_core::Complex32;
use rustfft::{FftPlanner, num_complex::Complex};
use std::f64::consts::PI;

/// The pilot relative to the channel centre.
pub const PILOT_HZ: f64 = -(3.0e6 - 0.309_440_559e6);
const SEG_SAMPLES: usize = 2 * SEG_SYMS;
const NPH: usize = 128;
const INTERP_J: usize = 8;
const INTERP_PH: usize = 64;
/// Segments of the wide symbol clock loop after the segment sync is found.
const FAST_SEGS: u64 = 300;

/// Receiver figures (what the C++ screen shows).
#[derive(Clone, Debug, Default)]
pub struct Telemetry {
    pub pilot: bool,
    pub seg_sync: bool,
    pub field_sync: bool,
    pub eq_trained: bool,
    pub ts_ok: bool,
    pub field_parity: u8,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub snr_db: f64,
    pub data_snr_db: f64,
    pub pilot_db: f64,
    pub sync_quality: f64,
    pub fields: u64,
    pub segments: u64,
    pub rs_clean: u64,
    pub rs_corrected: u64,
    pub rs_failed: u64,
    pub field_sync_misses: u64,
    pub lock_losses: u64,
    pub seg_error_rate: f64,
    pub mirrored: bool,
    pub eq_taps: Vec<f32>,
    pub eq_cursor: usize,
    pub dfe: bool,
    pub levels: Vec<f32>,
}

pub struct Demod {
    fin: f64,
    fs2: f64,
    ok: bool,
    // pilot search
    acq_done: bool,
    acq_pilot: bool,
    mirror: bool,
    acq_buf: Vec<Complex32>,
    shift_hz: f64,
    mix_phase: f64,
    no_lock_samples: u64,
    weak_scale: f32,
    // matched filter + resampler
    j: usize,
    taps: Vec<f32>,
    in_re: Vec<f32>,
    in_im: Vec<f32>,
    in_base: i64,
    pos: f64,
    step: f64,
    // pilot loop
    omega: f64,
    omega0: f64,
    ph: Complex32,
    rot: Complex32,
    pf: Complex32,
    pfa_acq: f32,
    pfa_trk: f32,
    tracking: bool,
    good_run: u64,
    bad_run: u64,
    pll_cnt: u32,
    renorm: u32,
    dc: f64,
    pw: f64,
    dc_init: bool,
    pilot_rel: f32,
    pilot_lock: bool,
    // symbol clock
    d: Vec<f32>,
    d_base: u64,
    acc_idx: u64,
    acc: Vec<f32>,
    last_search: u64,
    last_peak: i64,
    peak_run: u32,
    seg: bool,
    tau: f64,
    rate: f64,
    rr: f64,
    tau_sync: [f64; 4],
    seg_pos: usize,
    seg_syms: Vec<f32>,
    low_q: u32,
    sync_q: f64,
    interp: Vec<f32>,
    search_mags: Vec<f32>,
    // fields
    raw: Vec<f32>,
    raw_base: u64,
    seg_abs: u64,
    field_lock: bool,
    fs_misses: u32,
    last_fs_seg: i64,
    last_fs_parity: u8,
    pending_start: i64,
    pending_parity: u8,
    next_fs: i64,
    next_parity: u8,
    // field decoding
    dec: FieldDecoder,
    eq_last: Taps,
    clean_fields: u32,
    reuse_tick: u32,
    prev_s: Vec<f32>,
    prev_base: i64,
    prev_f0: i64,
    prev_lv: Vec<f32>,
    prev_y: Vec<f32>,
    have_prev: bool,
    gain_corr: f64,
    snr_avg: f64,
    data_snr_avg: f64,
    ts_flow: u32,
    /// Telemetry, updated as the signal goes.
    pub tel: Telemetry,
}

impl Demod {
    fn check_field_sync(&mut self, out: &mut Vec<([u8; TS_BYTES], bool)>) {
        let n = self.raw.len();
        let this_seg = self.seg_abs as i64 - 1;
        let par = Self::field_sync_at(&self.raw[n - SEG_SYMS..]);
        if !self.field_lock {
            if let Some(par) = par {
                if self.last_fs_seg >= 0 && this_seg - self.last_fs_seg == FIELD_SEGS as i64 {
                    self.field_lock = true;
                    self.fs_misses = 0;
                    self.pending_start = self.last_fs_seg;
                    self.pending_parity = self.last_fs_parity;
                    self.next_parity = par;
                    self.tel.field_parity = par;
                    self.finish_field_at(this_seg, out);
                } else {
                    self.last_fs_seg = this_seg;
                    self.last_fs_parity = par;
                }
            } else if self.last_fs_seg >= 0 && this_seg - self.last_fs_seg > 2 * FIELD_SEGS as i64 {
                self.last_fs_seg = -1;
            }
        } else if this_seg == self.next_fs {
            if let Some(par) = par {
                self.fs_misses = 0;
                self.next_parity = par;
                self.tel.field_parity = par;
            } else {
                self.tel.field_sync_misses += 1;
                self.fs_misses += 1;
                self.next_parity = 3 - self.pending_parity;
            }
            if self.fs_misses > 8 {
                // the field timing is gone: look for it again
                self.field_lock = false;
                self.last_fs_seg = -1;
                self.pending_start = -1;
                self.decoder_reset();
                self.tel.lock_losses += 1;
            } else {
                self.finish_field_at(this_seg, out);
            }
        }
        // keep the previous field's tail and everything not yet decoded
        let keep_seg = if self.pending_start >= 0 {
            self.pending_start
        } else {
            self.seg_abs as i64
        } - 2;
        let drop_segs = keep_seg - (self.raw_base / SEG_SYMS as u64) as i64;
        if drop_segs > 40 {
            let drop = (drop_segs as usize * SEG_SYMS).min(self.raw.len());
            self.raw.drain(..drop);
            self.raw_base += drop as u64;
        }
    }

    fn finish_field_at(&mut self, this_seg: i64, out: &mut Vec<([u8; TS_BYTES], bool)>) {
        let f0 = self.pending_start * SEG_SYMS as i64;
        let from = (f0 - 2 * SEG_SYMS as i64).max(self.raw_base as i64);
        let a = (from - self.raw_base as i64) as usize;
        let s = self.raw[a.min(self.raw.len())..].to_vec();
        let parity = self.pending_parity;
        self.decode_field(s, from, f0, parity, out);
        self.pending_start = this_seg;
        self.pending_parity = self.next_parity;
        self.next_fs = this_seg + FIELD_SEGS as i64;
    }

    /// Symbol levels of a decoded field: the known field sync and segment syncs, the trellis path elsewhere.
    fn levels_from_path(fs_lv: &[f32], psym: &[u8], hv: &[f32], b: usize) -> Vec<f32> {
        const SYNC: [f32; 4] = [5.0, -5.0, -5.0, 5.0];
        let mut o = vec![0f32; FIELD_SYMS];
        for i in 0..SEG_SYMS {
            o[i] = if i < eq::FS_KNOWN {
                fs_lv[i]
            } else {
                hv[b + i]
            };
        }
        for i in SEG_SYMS..FIELD_SYMS {
            o[i] = if i % SEG_SYMS < 4 {
                SYNC[i % SEG_SYMS]
            } else {
                level_of(psym[i])
            };
        }
        o
    }

    fn decode_field(
        &mut self,
        s: Vec<f32>,
        base: i64,
        f0: i64,
        parity: u8,
        out: &mut Vec<([u8; TS_BYTES], bool)>,
    ) {
        let view = View { s: &s, base, f0 };
        let fs_lv = field_sync_levels(parity == 2);
        let use_prev = self.have_prev && self.clean_fields >= 2;
        let mut tp: Option<Taps> = None;
        if use_prev {
            let pview = View {
                s: &self.prev_s,
                base: self.prev_base,
                f0: self.prev_f0,
            };
            self.reuse_tick += 1;
            if self.clean_fields >= 6
                && !self.reuse_tick.is_multiple_of(4)
                && self.eq_last.ok
                && self.eq_last.b > 0
                && self.snr_avg >= 20.0
            {
                tp = Some(self.eq_last.clone());
            } else {
                self.reuse_tick = 0;
                tp = eq::train_dfe(&view, &pview, &fs_lv, &self.prev_lv, &self.prev_y, 1e-5);
            }
        }
        if tp.is_none() {
            tp = eq::train_ff(&view, &fs_lv);
        }
        let mut lv = Vec::new();
        let mut hv = Vec::new();
        let mut snr = 0.0;
        let hist_of =
            |t: &Taps, prev: &[f32]| -> bool { use_prev && t.b > 0 && prev.len() >= FIELD_SYMS };
        if let Some(t) = &tp {
            let h = hist_of(t, &self.prev_lv).then_some(&self.prev_lv[..]);
            snr = eq::equalize(&view, &fs_lv, t, h, &mut lv, &mut hv);
        }
        if tp.is_none() || snr < 9.0 {
            // the plain equaliser does not fit: a decision feedback one on the sync symbols alone (strong echoes)
            if let Some(tf) = eq::train_dfe(&view, &view, &fs_lv, &[], &[], 1e-3) {
                let (mut lv2, mut hv2) = (Vec::new(), Vec::new());
                let s2 = eq::equalize(&view, &fs_lv, &tf, None, &mut lv2, &mut hv2);
                if tp.is_none() || s2 > snr {
                    tp = Some(tf);
                    lv = lv2;
                    hv = hv2;
                    snr = s2;
                }
            }
        }
        self.tel.fields += 1;
        let Some(mut tp) = tp.filter(|_| snr >= 9.0) else {
            self.decoder_reset();
            self.tel.eq_trained = false;
            return;
        };
        self.snr_avg = if self.snr_avg == 0.0 {
            snr
        } else {
            self.snr_avg + 0.3 * (snr - self.snr_avg)
        };
        self.eq_last = tp.clone();
        let backup = self.dec.save();
        let scaled =
            |v: &[f32], g: f64| -> Vec<f32> { v.iter().map(|&x| (x as f64 * g) as f32).collect() };
        let mut st = FieldStats::default();
        let mut pk = Vec::with_capacity(DATA_SEGS);
        let mut psym = vec![0u8; FIELD_SYMS];
        self.dec.decode(
            &scaled(&lv, self.gain_corr),
            &mut pk,
            &mut st,
            Some(&mut psym),
        );
        // a badly decoded field gets other tries: up to three rounds of a decision feedback equaliser trained on its
        // own decisions (each on the better result so far), then the plain one; a try that loses fewer segments
        // replaces the result
        let mut kinds = vec![0u8, 0, 0, 1];
        kinds.reverse();
        let mut self_fail = 0;
        while let Some(kind) = kinds.pop() {
            if st.segments == 0 || st.rs_failed * 10 <= st.segments {
                break;
            }
            if kind == 0 && self_fail >= 1 {
                continue;
            }
            let alt = if kind == 0 {
                let self_lv = Self::levels_from_path(&fs_lv, &psym, &hv, tp.b);
                eq::train_dfe(&view, &view, &fs_lv, &self_lv, &lv, 1e-4)
            } else {
                eq::train_ff(&view, &fs_lv)
            };
            let Some(alt) = alt else { continue };
            let (mut lv2, mut hv2) = (Vec::new(), Vec::new());
            let h = hist_of(&alt, &self.prev_lv).then_some(&self.prev_lv[..]);
            let snr2 = eq::equalize(&view, &fs_lv, &alt, h, &mut lv2, &mut hv2);
            if snr2 < 9.0 {
                continue;
            }
            let keep = self.dec.save();
            self.dec.restore(backup.clone());
            let mut st2 = FieldStats::default();
            let mut pk2 = Vec::with_capacity(DATA_SEGS);
            let mut psym2 = vec![0u8; FIELD_SYMS];
            self.dec.decode(
                &scaled(&lv2, self.gain_corr),
                &mut pk2,
                &mut st2,
                Some(&mut psym2),
            );
            if st2.rs_failed < st.rs_failed {
                st = st2;
                pk = pk2;
                psym = psym2;
                lv = lv2;
                hv = hv2;
                tp = alt;
                self.eq_last = tp.clone();
                self.snr_avg = snr2;
            } else {
                self.dec.restore(keep);
                if kind == 0 {
                    self_fail += 1;
                }
            }
        }
        // gain of the equalised levels against the decoded path, and the noise around it
        let (mut sll, mut slt, mut stt, mut cnt) = (0f64, 0f64, 0f64, 0usize);
        if st.segments > 0 {
            for i in SEG_SYMS..FIELD_SYMS {
                if i % SEG_SYMS < 4 {
                    continue;
                }
                let (x, t) = (lv[i] as f64, level_of(psym[i]) as f64);
                sll += x * x;
                slt += x * t;
                stt += t * t;
                cnt += 1;
            }
        }
        if st.segments > 0 && st.rs_failed * 2 <= st.segments && stt > 0.0 && slt > 0.0 {
            let g = slt * self.gain_corr / stt;
            self.gain_corr = (self.gain_corr / g.powf(0.7)).clamp(0.95, 1.15);
        }
        let mut path_mse = 1e9;
        if cnt > 0 {
            let g = self.gain_corr;
            path_mse = ((g * g * sll - 2.0 * g * slt + stt) / cnt as f64).max(0.0);
            if st.rs_failed * 4 <= st.segments {
                let dsnr = 10.0 * (21.0 / path_mse.max(1e-6)).log10();
                self.data_snr_avg = if self.data_snr_avg == 0.0 {
                    dsnr
                } else {
                    self.data_snr_avg + 0.3 * (dsnr - self.data_snr_avg)
                };
            }
        }
        if st.segments == DATA_SEGS as u32 && path_mse < 1.6 && st.rs_failed * 4 <= st.segments {
            self.clean_fields += 1;
        } else {
            self.clean_fields = 0;
        }
        // this field's decisions train the next one
        self.prev_lv = Self::levels_from_path(&fs_lv, &psym, &hv, tp.b);
        self.prev_y = lv;
        self.prev_s = s;
        self.prev_base = base;
        self.prev_f0 = f0;
        self.have_prev = true;
        // telemetry
        self.tel.eq_trained = true;
        self.tel.dfe = tp.b > 0;
        self.tel.eq_taps = tp.ff.clone();
        self.tel.eq_cursor = tp.nf;
        self.tel.levels = (0..FIELD_SYMS)
            .filter(|&i| {
                i >= SEG_SYMS
                    && i % SEG_SYMS >= 4
                    && (i as u32).wrapping_mul(2_654_435_761) >> 7 & 127 == 0
            })
            .map(|i| self.prev_y[i])
            .collect();
        self.tel.segments += st.segments as u64;
        self.tel.rs_clean += st.rs_clean as u64;
        self.tel.rs_corrected += st.rs_corrected as u64;
        self.tel.rs_failed += st.rs_failed as u64;
        if st.segments > 0 {
            let r = st.rs_failed as f64 / st.segments as f64;
            self.tel.seg_error_rate += 0.3 * (r - self.tel.seg_error_rate);
        }
        if !pk.is_empty() {
            self.ts_flow = 6;
        } else {
            self.ts_flow = self.ts_flow.saturating_sub(1);
        }
        out.extend(pk);
    }

    fn update_tel(&mut self) {
        let t = &mut self.tel;
        t.pilot = self.pilot_lock;
        t.seg_sync = self.seg;
        t.field_sync = self.field_lock;
        t.ts_ok = self.ts_flow > 0 && self.field_lock;
        t.cfo_hz = (self.omega - self.omega0) * self.fs2 / (2.0 * PI) + self.shift_hz;
        t.sro_ppm = self.rr / 2.0 * 1e6;
        t.pilot_db = if self.pilot_rel > 0.0 {
            20.0 * (self.pilot_rel as f64).log10()
        } else {
            -99.0
        };
        t.sync_quality = self.sync_q;
        t.snr_db = self.snr_avg;
        t.data_snr_db = self.data_snr_avg;
        t.mirrored = self.mirror;
    }
}

fn expj(a: f64) -> Complex32 {
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

mod acquire_pilot;
mod feed;
