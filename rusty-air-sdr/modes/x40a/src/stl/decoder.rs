// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decoder interface.

use super::*;

impl Decoder for StlLink {
    fn configure(&mut self, fs: f64) -> bool {
        self.fs = fs;
        let d = ((fs / MPX_TARGET).floor() as usize).max(1);
        self.mpx_rate = fs / d as f64;
        if self.mpx_rate < 300_000.0 {
            return false;
        }
        self.width_now = 0.0;
        self.apply_width();
        if self.width_now == 0.0 {
            return false;
        }
        let ad = (self.mpx_rate / 50_000.0).round().max(1.0) as usize;
        if !self.aud.configure(self.mpx_rate, ad, 15_000.0) {
            return false;
        }
        self.mpx_rate = self.chan.out_rate();
        self.pll.configure(self.mpx_rate);
        self.wl_n = 4096;
        self.wl.configure(self.mpx_rate, self.wl_n);
        self.win = (0..FFT)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / FFT as f64).cos()) as f32)
            .collect();
        self.apply_deemph();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.auto_w = START_WIDTH;
        self.width_now = 0.0;
        self.apply_width();
        self.chan.reset();
        self.aud.reset();
        self.pll.reset();
        self.stereo_on = false;
        self.prev = C32::new(1.0, 0.0);
        self.shift = 0.0;
        self.osc = (1.0, 0.0);
        self.rot = (1.0, 0.0);
        self.de_m = 0.0;
        self.de_s = 0.0;
        self.res_pos = 0.0;
        self.res_prev = (0.0, 0.0);
        self.audio.clear();
        self.mpx.clear();
        self.run_mean = 0.0;
        self.top3 = [0.0; 3];
        self.block_n = 0;
        self.peak_hz = 0.0;
        self.lvl_acc = 0.0;
        self.lvl_n = 0;
        self.sum_sq = 0.0;
        self.sum_n = 0;
        self.peak_l = 0.0;
        self.peak_r = 0.0;
        self.rms_db = -120.0;
        self.peak_db = -120.0;
        self.psd.fill(0.0);
        self.blk.clear();
        self.n_seg = 0;
        self.skip = 0;
        self.samples = 0;
        self.carrier = false;
        self.pilot_on = false;
        self.rds_on = false;
        self.sca67 = false;
        self.sca92 = false;
        self.dev_hold = 0.0;
        self.shrink_n = 0;
        self.settled = false;
        self.has_region = false;
        self.spectral_ok = false;
        self.kind = Heard::None;
        self.pending = Heard::None;
        self.pend_n = 0;
        self.have_meas = false;
        self.first = true;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let v = if self.shift != 0.0 {
                let o = C32::new(self.osc.0 as f32, self.osc.1 as f32);
                let (c, sn) = self.osc;
                self.osc = (
                    c * self.rot.0 - sn * self.rot.1,
                    c * self.rot.1 + sn * self.rot.0,
                );
                s * o
            } else {
                s
            };
            if let Some(a) = self.chan.push(v) {
                let d = a * self.prev.conj();
                self.prev = a;
                let f = (d.im.atan2(d.re) as f64 * self.mpx_rate / (2.0 * PI)) as f32;
                self.lvl_acc += a.norm_sqr() as f64;
                self.lvl_n += 1;
                self.mpx_sample(f);
            }
            self.blk.push(s);
            if self.blk.len() == FFT {
                if self.skip & 3 == 0 {
                    self.segment();
                }
                self.skip += 1;
                self.blk.clear();
            }
            self.samples += 1;
            if self.samples as f64 >= REPORT_SEC * self.fs {
                self.samples = 0;
                // keep the oscillator on the unit circle
                let m = self.osc.0.hypot(self.osc.1).max(1e-12);
                self.osc = (self.osc.0 / m, self.osc.1 / m);
                self.report(out);
                self.apply_width();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have_meas {
            t.headline = "waiting for data".into();
            return;
        }
        t.headline = match self.kind {
            Heard::Stereo => format!(
                "composite stereo, peak {:.1} kHz, pilot {:.1} kHz, {}",
                self.dev_khz,
                self.pilot_khz,
                if self.rds_on { "RDS present" } else { "no RDS" }
            ),
            Heard::Mono => format!(
                "mono (no pilot), peak {:.1} kHz, audio SNR {:.0} dB",
                self.dev_khz, self.snr_db
            ),
            Heard::Digital => format!(
                "digital or unknown link (not FM), {:.0} dB over the floor, about {:.0} kHz wide: not decoded",
                self.ratio_db, self.width_khz
            ),
            Heard::Other => format!(
                "unknown signal (not FM), {:.0} dB over the floor",
                self.ratio_db
            ),
            Heard::None => "no link".into(),
        };
        t.fact(
            "what is this",
            match self.kind {
                Heard::Stereo => "composite (stereo multiplex)",
                Heard::Mono => "mono programme audio (or a mono multiplex)",
                Heard::Digital => "digital-unknown",
                Heard::Other => "unknown, not FM",
                Heard::None => "nothing",
            },
        );
        t.fact(
            "peak deviation",
            format!(
                "{:.1} kHz (100 % = {:.0} kHz)",
                self.dev_khz,
                self.dev_ref / 1000.0
            ),
        );
        t.fact(
            "carrier offset",
            format!("{:+.2} kHz", self.cfo_hz / 1000.0),
        );
        t.fact(
            "channel width",
            format!(
                "{:.0} kHz ({})",
                self.width_now / 1000.0,
                if self.auto_width {
                    "automatic: Carson + margin"
                } else {
                    "manual"
                }
            ),
        );
        t.fact("audio SNR", format!("{:.0} dB", self.snr_db));
        t.fact(
            "pilot 19 kHz",
            if self.kind == Heard::Stereo {
                format!("locked, {:.1} kHz", self.pilot_khz)
            } else {
                "absent".into()
            },
        );
        t.fact(
            "RDS",
            if self.rds_on {
                format!(
                    "present, 57 kHz injection {:.1} kHz (not decoded here)",
                    self.rds_khz
                )
            } else {
                "none".into()
            },
        );
        let sca = |on: bool, db: f32| {
            if on {
                format!("{db:.0} dB")
            } else {
                "absent".into()
            }
        };
        t.fact(
            "SCA 67 / 92 kHz",
            format!(
                "{} / {}",
                sca(self.sca67, self.sca67_db),
                sca(self.sca92, self.sca92_db)
            ),
        );
        t.fact(
            "sound level",
            format!("peak {:.0} dBFS, RMS {:.0} dBFS", self.peak_db, self.rms_db),
        );
        t.fact(
            "channel over its floor",
            if self.spectral_ok {
                format!("{:.1} dB (flatness {:.1} dB)", self.ratio_db, self.flat_db)
            } else {
                "not measurable: the channel is as wide as the capture".into()
            },
        );
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::int(
                "deviation_khz",
                "100 % deviation (kHz)",
                (self.dev_ref / 1000.0) as i64,
                10,
                150,
            ),
            Param::bool(
                "auto_width",
                "Channel width follows the signal",
                self.auto_width,
            ),
            Param::int(
                "channel_khz",
                "Channel width when manual (kHz)",
                (self.manual_width / 1000.0) as i64,
                100,
                900,
            ),
            Param::new(
                "deemphasis",
                "De-emphasis",
                format!("{}", self.deemph_us as i64),
                ParamKind::Choice(vec!["75".into(), "50".into(), "0".into()]),
            ),
            Param::new(
                "stereo",
                "Stereo",
                ["auto", "stereo", "mono"][self.mode as usize],
                ParamKind::Choice(vec!["auto".into(), "stereo".into(), "mono".into()]),
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || rusty_air_sdr_core::Error::Unsupported(format!("bad value \"{value}\" for \"{key}\""));
        match key {
            "deviation_khz" => {
                let v: f64 = value.trim().parse().map_err(|_| bad())?;
                if !(10.0..=150.0).contains(&v) {
                    return Err(bad());
                }
                self.dev_ref = v * 1000.0;
            }
            "auto_width" => {
                self.auto_width = match value.trim() {
                    "true" => true,
                    "false" => false,
                    _ => return Err(bad()),
                };
                self.apply_width();
            }
            "channel_khz" => {
                let v: f64 = value.trim().parse().map_err(|_| bad())?;
                if !(100.0..=900.0).contains(&v) {
                    return Err(bad());
                }
                self.manual_width = (v * 1000.0).min(0.9 * self.fs.max(1.0));
                self.apply_width();
            }
            "deemphasis" => {
                self.deemph_us = match value.trim() {
                    "75" => 75.0,
                    "50" => 50.0,
                    "0" => 0.0,
                    _ => return Err(bad()),
                };
                self.apply_deemph();
            }
            "stereo" => {
                self.mode = match value.trim() {
                    "auto" | "stereo" => 0,
                    "mono" => 2,
                    _ => return Err(bad()),
                };
            }
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }
    fn take_audio(&mut self) -> Option<AudioBlock> {
        if self.audio.is_empty() {
            return None;
        }
        Some(AudioBlock {
            rate: AUDIO_RATE as u32,
            channels: 2,
            samples: std::mem::take(&mut self.audio),
        })
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Measure,
        RATE,
        Box::<StlLink>::default(),
    ))
}
