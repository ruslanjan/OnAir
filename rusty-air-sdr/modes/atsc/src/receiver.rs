// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ATSC mode: the 8-VSB demodulator, its transport stream handed to the TV front end of `rusty-air-sdr-mode-tvcore`
//! (services from the PSIP virtual channel table, guide, player, recording), and the receiver's own figures: a
//! table, the histogram of the equalised levels and the equaliser's response.

use crate::demod::{Demod, Telemetry};
use crate::fec::{SYMBOL_RATE, TS_BYTES};
use crate::mh::MhDetector;
use crate::modulator::{AtscGen, Channel};
use rusty_air_sdr_core::{
    Complex32, Generator, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::TsSink;

pub const ATSC: ModeId = ModeId("atsc");
/// The input rate: one complex sample per symbol (the receiver resamples to two per symbol itself).
pub const RATE: f64 = SYMBOL_RATE;
/// Seconds between the receiver's table and pictures.
const FIGURE_PERIOD: f64 = 1.0;

pub struct AtscReceiver {
    rate: f64,
    demod: Demod,
    fe: TvFrontEnd,
    mh: MhDetector,
    pk: Vec<([u8; TS_BYTES], bool)>,
    clean: Vec<Complex32>,
    level: f32,
    since_fig: f64,
    capture: Option<Vec<([u8; TS_BYTES], bool)>>,
}

impl Default for AtscReceiver {
    fn default() -> Self {
        Self::new(RATE)
    }
}

impl AtscReceiver {
    /// A receiver for complex samples at `rate` (6.5 Msps or more), the channel centred on 0 Hz.
    pub fn new(rate: f64) -> Self {
        AtscReceiver {
            rate,
            demod: Demod::new(rate),
            fe: TvFrontEnd::new(ATSC),
            mh: MhDetector::default(),
            pk: Vec::new(),
            clean: Vec::new(),
            level: -120.0,
            since_fig: 0.0,
            capture: None,
        }
    }

    /// Keep every decoded packet (with its Reed-Solomon result) for `take_capture` (tests).
    pub fn set_capture(&mut self, on: bool) {
        self.capture = if on { Some(Vec::new()) } else { None };
    }

    pub fn take_capture(&mut self) -> Vec<([u8; TS_BYTES], bool)> {
        self.capture
            .as_mut()
            .map(std::mem::take)
            .unwrap_or_default()
    }

    pub fn telemetry(&self) -> &Telemetry {
        &self.demod.tel
    }

    pub fn front_end(&self) -> &TvFrontEnd {
        &self.fe
    }

    fn table(&self) -> TableOut {
        let t = &self.demod.tel;
        let yn = |b: bool| if b { "locked" } else { "searching" };
        let mh = self.mh.status();
        let rows: Vec<(&str, String)> = vec![
            ("pilot", format!("{} ({:.1} dB)", yn(t.pilot), t.pilot_db)),
            (
                "segment sync",
                format!("{} (quality {:.2})", yn(t.seg_sync), t.sync_quality),
            ),
            (
                "field sync",
                format!("{} (field {})", yn(t.field_sync), t.field_parity),
            ),
            (
                "carrier offset",
                format!(
                    "{:+.0} Hz{}",
                    t.cfo_hz,
                    if t.mirrored { " (I/Q swapped)" } else { "" }
                ),
            ),
            ("clock offset", format!("{:+.1} ppm", t.sro_ppm)),
            ("SNR (sync)", format!("{:.1} dB", t.snr_db)),
            ("SNR (data)", format!("{:.1} dB", t.data_snr_db)),
            (
                "equaliser",
                if t.dfe {
                    "decision feedback".into()
                } else {
                    "feed-forward".into()
                },
            ),
            ("fields", t.fields.to_string()),
            (
                "Reed-Solomon",
                format!(
                    "{} ok, {} fixed, {} failed",
                    t.rs_clean, t.rs_corrected, t.rs_failed
                ),
            ),
            (
                "segment errors",
                format!("{:.2} %", t.seg_error_rate * 100.0),
            ),
            ("lock losses", t.lock_losses.to_string()),
            (
                "ATSC-M/H",
                if mh.present {
                    format!("PID {} ({:.0} % of slots)", mh.pid, mh.slot_share * 100.0)
                } else {
                    "not seen".into()
                },
            ),
        ];
        TableOut {
            key: "atsc".into(),
            title: "ATSC receiver".into(),
            columns: vec!["item".into(), "value".into()],
            rows: rows
                .into_iter()
                .map(|(k, v)| vec![k.to_string(), v])
                .collect(),
        }
    }

    fn figures(&self, out: &mut RxOutput) {
        let t = &self.demod.tel;
        const W: usize = 288;
        const H: usize = 128;
        // histogram of the equalised levels, -9 .. +9, with the eight ideal levels marked
        if !t.levels.is_empty() {
            let mut img = Canvas::new(W, H);
            let mut cnt = [0u32; 72];
            for &v in &t.levels {
                let k = ((v + 9.0) / 18.0 * 72.0).floor();
                if (0.0..72.0).contains(&k) {
                    cnt[k as usize] += 1;
                }
            }
            let mx = cnt.iter().copied().max().unwrap_or(1).max(1) as f32;
            for l in [-7.0f32, -5.0, -3.0, -1.0, 1.0, 3.0, 5.0, 7.0] {
                img.vline(((l + 9.0) / 18.0 * W as f32) as usize, [90, 90, 90]);
            }
            for (k, &c) in cnt.iter().enumerate() {
                let h = (c as f32 / mx * (H as f32 - 4.0)) as usize;
                for x in k * 4..k * 4 + 3 {
                    img.bar(x, h, [242, 168, 66]);
                }
            }
            out.images
                .push(img.into_image("atsc_levels", "Equalised levels"));
        }
        if !t.eq_taps.is_empty() {
            let mut img = Canvas::new(W, H);
            let n = t.eq_taps.len();
            let mx = t.eq_taps.iter().fold(1e-6f32, |a, &v| a.max(v.abs()));
            img.hline(H / 2, [90, 90, 90]);
            // the cursor at its place, later echoes to the right
            for (i, &v) in t.eq_taps.iter().enumerate() {
                let x = (n - 1 - i) * (W - 1) / n.max(2);
                let y = (H as f32 / 2.0 - v / mx * (H as f32 / 2.0 - 2.0)) as usize;
                img.line_v(x, H / 2, y.min(H - 1), [242, 168, 66]);
            }
            out.images
                .push(img.into_image("atsc_taps", "Equaliser response"));
        }
    }
}

struct Canvas {
    w: usize,
    h: usize,
    px: Vec<u8>,
}

impl Canvas {
    fn new(w: usize, h: usize) -> Self {
        let mut px = vec![0u8; w * h * 4];
        for p in px.chunks_mut(4) {
            p.copy_from_slice(&[20, 22, 26, 255]);
        }
        Canvas { w, h, px }
    }
    fn set(&mut self, x: usize, y: usize, c: [u8; 3]) {
        if x < self.w && y < self.h {
            let o = (y * self.w + x) * 4;
            self.px[o..o + 3].copy_from_slice(&c);
        }
    }
    fn vline(&mut self, x: usize, c: [u8; 3]) {
        for y in 0..self.h {
            self.set(x, y, c);
        }
    }
    fn hline(&mut self, y: usize, c: [u8; 3]) {
        for x in 0..self.w {
            self.set(x, y, c);
        }
    }
    fn bar(&mut self, x: usize, h: usize, c: [u8; 3]) {
        for y in self.h.saturating_sub(h)..self.h {
            self.set(x, y, c);
        }
    }
    fn line_v(&mut self, x: usize, y0: usize, y1: usize, c: [u8; 3]) {
        for y in y0.min(y1)..=y0.max(y1) {
            self.set(x, y, c);
        }
    }
    fn into_image(self, key: &str, title: &str) -> ImageOut {
        ImageOut {
            key: key.into(),
            title: title.into(),
            width: self.w as u32,
            height: self.h as u32,
            rgba: self.px,
            partial: false,
        }
    }
}

impl Receiver for AtscReceiver {
    fn mode(&self) -> ModeId {
        ATSC
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.clean.clear();
        self.clean.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e9 && v.im.abs() < 1e9 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        let p =
            self.clean.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / self.clean.len() as f64;
        let db = (10.0 * p.max(1e-12).log10()) as f32;
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.05 * (db - self.level)
        };
        self.pk.clear();
        self.demod.feed(&self.clean, &mut self.pk);
        let mut lost = false;
        for (p, ok) in &self.pk {
            self.mh.feed(p, *ok);
            if *ok {
                if lost {
                    self.fe.mark_loss();
                    lost = false;
                }
                self.fe.push_packet(p);
            } else {
                lost = true;
            }
        }
        if lost {
            self.fe.mark_loss();
        }
        if let Some(c) = self.capture.as_mut() {
            c.extend_from_slice(&self.pk);
        }
        let dt = iq.len() as f64 / self.rate.max(1.0);
        self.fe.advance(dt);
        self.fe.output(out);
        self.since_fig += dt;
        if self.since_fig >= FIGURE_PERIOD && self.demod.tel.seg_sync {
            self.since_fig = 0.0;
            out.tables.push(self.table());
            self.figures(out);
        }
    }

    fn status(&self) -> RxStatus {
        let t = &self.demod.tel;
        let fe = self.fe.status();
        let text = if !self.demod.rate_ok() {
            "ATSC needs 6.5 Msps or more".to_string()
        } else if t.ts_ok {
            format!("8-VSB | SNR {:.1} dB | {}", t.data_snr_db, fe.text)
        } else if t.field_sync {
            "8-VSB field sync, equaliser training".into()
        } else if t.seg_sync {
            "8-VSB segment sync, looking for the field sync".into()
        } else if t.pilot {
            "pilot locked, looking for the segment sync".into()
        } else {
            "searching for the 8-VSB pilot".into()
        };
        RxStatus {
            locked: t.ts_ok,
            level_db: self.level,
            snr_db: (t.eq_trained && t.data_snr_db > 0.0).then_some(t.data_snr_db as f32),
            text,
            decodes: fe.decodes,
        }
    }

    fn reset(&mut self) {
        self.demod.full_reset();
        self.fe.reset();
        self.mh.reset();
        self.level = -120.0;
    }

    fn params(&self) -> Vec<Param> {
        self.fe.params()
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        self.fe.set_param(key, value)
    }
}

/// The test signal at the mode's rate: no noise, no offsets.
pub fn generator() -> Box<dyn Generator> {
    Box::new(AtscGen::new(ATSC, RATE, Channel::default()))
}
