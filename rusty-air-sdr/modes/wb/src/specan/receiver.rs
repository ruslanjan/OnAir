// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The `Receiver` implementation of the spectrum analyser.

use super::*;

impl Receiver for SpecanReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let per = self.per_sweep;
        let acc = &mut self.acc;
        let frames = &mut self.frames;
        // collect finished sweeps; a block may finish several
        let mut done: Vec<(Vec<f64>, usize)> = Vec::new();
        self.framer.push(iq, |p| {
            for (a, &v) in acc.iter_mut().zip(p) {
                *a += if v.is_finite() { v.min(1e30) } else { 0.0 };
            }
            *frames += 1;
            if *frames >= per {
                done.push((acc.clone(), *frames));
                acc.iter_mut().for_each(|v| *v = 0.0);
                *frames = 0;
            }
        });
        let (keep_acc, keep_frames) = (std::mem::take(&mut self.acc), self.frames);
        for (a, f) in done {
            self.acc = a;
            self.frames = f;
            self.finish_sweep(out);
        }
        self.acc = keep_acc;
        self.frames = keep_frames;
    }

    fn status(&self) -> RxStatus {
        match &self.last {
            None => RxStatus {
                text: "spectrum analyser: waiting for a sweep".into(),
                ..RxStatus::default()
            },
            Some(r) => RxStatus {
                locked: true,
                level_db: r.peak.db,
                snr_db: Some((r.peak.db as f64 - r.floor_db) as f32),
                text: format!(
                    "RBW {:.0} Hz, {} sweeps, peak {:.1} dBFS at {}",
                    r.bin_hz,
                    r.sweeps,
                    r.peak.db,
                    freq_text(self.centre + r.peak.hz)
                ),
                decodes: 0,
            },
        }
    }

    fn reset(&mut self) {
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        let h = self.rate / 2.0;
        let mk = ["Off", "A", "A and B"][self.cfg.markers.min(2) as usize];
        vec![
            Param::float("rbw", "RBW, Hz", self.cfg.rbw, 1.0, 1e6),
            Param::float("vbw", "VBW, Hz", self.cfg.vbw, 0.01, 1e6),
            Param::int(
                "avg",
                "Average trace, sweeps",
                self.cfg.avg_n as i64,
                1,
                1000,
            ),
            Param::bool("spurs", "Remove the LO spur at DC", self.cfg.spurs),
            Param::bool("reset_peak", "Reset peak hold", false),
            Param::choice("markers", "Markers", mk, &["Off", "A", "A and B"]),
            Param::float("marker_a", "Marker A, Hz (offset)", self.cfg.m_a, -h, h),
            Param::float("marker_b", "Marker B, Hz (offset)", self.cfg.m_b, -h, h),
            Param::float(
                "ch_centre",
                "Channel centre, Hz (offset)",
                self.cfg.ch_centre,
                -h,
                h,
            ),
            Param::float(
                "ch_width",
                "Channel width, Hz (0: off)",
                self.cfg.ch_width,
                0.0,
                self.rate,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let h = self.rate / 2.0;
        match key {
            "rbw" => {
                self.cfg.rbw = parse_f64(value, 1.0, 1e6)?;
                self.rebuild();
            }
            "vbw" => {
                self.cfg.vbw = parse_f64(value, 0.01, 1e6)?;
                self.rebuild();
            }
            "avg" => self.cfg.avg_n = parse_f64(value, 1.0, 1000.0)?.round() as u32,
            "spurs" => self.cfg.spurs = parse_bool(value)?,
            "reset_peak" => {
                if parse_bool(value)? {
                    self.traces.reset_peak();
                }
            }
            "markers" => {
                self.cfg.markers = match value {
                    "Off" => 0,
                    "A" => 1,
                    "A and B" => 2,
                    _ => {
                        return Err(rusty_air_sdr_core::Error::Format(format!(
                            "\"{value}\": not a choice"
                        )));
                    }
                }
            }
            "marker_a" => self.cfg.m_a = parse_f64(value, -h, h)?,
            "marker_b" => self.cfg.m_b = parse_f64(value, -h, h)?,
            "ch_centre" => self.cfg.ch_centre = parse_f64(value, -h, h)?,
            "ch_width" => self.cfg.ch_width = parse_f64(value, 0.0, self.rate)?,
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() {
            self.centre = f;
        }
    }
}
