// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The `Receiver` implementation of the signal workbench.

use super::*;

const KIND_CHOICES: [&str; 10] = [
    "Auto",
    "ASK / OOK",
    "2-FSK",
    "4-FSK",
    "MSK",
    "GMSK",
    "BPSK",
    "QPSK",
    "8PSK",
    "16-QAM",
];

impl Receiver for WbReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let want = self.capture_len();
        let mut i = 0;
        while i < iq.len() {
            let m = (want - self.buf.len().min(want)).min(iq.len() - i);
            self.buf.extend(iq[i..i + m].iter().map(|&v| {
                if finite(v) && v.norm_sqr() < 1e12 {
                    v
                } else {
                    Complex32::default()
                }
            }));
            i += m;
            if self.buf.len() >= want {
                let buf = std::mem::take(&mut self.buf);
                if let Some(r) = analyse_capture(&buf, self.rate, &self.cfg) {
                    self.emit(&r, out);
                    self.last = Some(r);
                }
                self.captures += 1;
                self.buf = buf;
                self.buf.clear();
            }
        }
    }

    fn status(&self) -> RxStatus {
        let Some(r) = &self.last else {
            return RxStatus {
                text: format!(
                    "workbench: capturing {:.2} s",
                    self.capture_len() as f64 / self.rate
                ),
                ..RxStatus::default()
            };
        };
        let s = &r.spec;
        let mut text = if r.signal {
            format!("OBW {}, SNR {:.1} dB", freq_text(s.obw_hz), s.snr_db)
        } else {
            "no signal over the floor".into()
        };
        if let Some(b) = r.baud {
            text = format!("{text}, {b:.1} Bd");
        }
        if let Some(k) = r.guess.kind {
            text = format!("{}: {text}", k.name());
        }
        RxStatus {
            locked: r.signal,
            level_db: s.band_power_db as f32,
            snr_db: r.signal.then_some(s.snr_db as f32),
            text,
            decodes: 0,
        }
    }

    fn reset(&mut self) {
        self.buf.clear();
        self.last = None;
    }

    fn params(&self) -> Vec<Param> {
        let h = self.rate / 2.0;
        let kind = self.cfg.kind.map_or("Auto", |k| k.name());
        vec![
            Param::float(
                "capture",
                "Capture length, s",
                self.cfg.capture_s,
                0.01,
                2.0,
            ),
            Param::choice(
                "fft",
                "FFT size",
                &self.cfg.fft.to_string(),
                &["1024", "2048", "4096", "8192", "16384", "32768", "65536"],
            ),
            Param::float(
                "band_lo",
                "Band from, Hz (offset; = to: auto)",
                self.cfg.band_lo,
                -h,
                h,
            ),
            Param::float("band_hi", "Band to, Hz (offset)", self.cfg.band_hi, -h, h),
            Param::choice("kind", "Demodulate as", kind, &KIND_CHOICES),
            Param::float(
                "baud",
                "Symbol rate, Bd (0: estimate)",
                self.cfg.baud,
                0.0,
                self.rate / 3.5,
            ),
            Param::bool("differential", "PSK: differential", self.cfg.differential),
            Param::float(
                "rolloff",
                "PSK / QAM matched filter roll-off (0: boxcar)",
                self.cfg.rolloff,
                0.0,
                1.0,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let h = self.rate / 2.0;
        match key {
            "capture" => self.cfg.capture_s = parse_f64(value, 0.01, 2.0)?,
            "fft" => {
                let n: usize = value
                    .parse()
                    .map_err(|_| rusty_air_sdr_core::Error::Format(format!("\"{value}\": not a size")))?;
                if !(1024..=65536).contains(&n) || !n.is_power_of_two() {
                    return Err(rusty_air_sdr_core::Error::Format(format!(
                        "\"{value}\": not a choice"
                    )));
                }
                self.cfg.fft = n;
            }
            "band_lo" => self.cfg.band_lo = parse_f64(value, -h, h)?,
            "band_hi" => self.cfg.band_hi = parse_f64(value, -h, h)?,
            "kind" => {
                self.cfg.kind = match value {
                    "Auto" => None,
                    _ => Some(
                        Kind::DIGITAL
                            .into_iter()
                            .find(|k| k.name() == value)
                            .ok_or_else(|| {
                                rusty_air_sdr_core::Error::Format(format!("\"{value}\": not a choice"))
                            })?,
                    ),
                }
            }
            "baud" => self.cfg.baud = parse_f64(value, 0.0, self.rate / 3.5)?,
            "differential" => self.cfg.differential = parse_bool(value)?,
            "rolloff" => self.cfg.rolloff = parse_f64(value, 0.0, 1.0)?,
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
