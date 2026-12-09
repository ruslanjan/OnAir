// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for HfbReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !self.started {
            self.restart();
        }
        self.an.feed(iq);
        self.listen(iq, out);
        self.n_in += iq.len() as u64;
        if self.n_in >= self.next_pub {
            self.next_pub = self.n_in + (self.rate / 4.0) as u64;
            self.publish(out);
            if self.n_in >= self.next_table {
                self.next_table = self.n_in + self.rate as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let t = &self.tel;
        let in_span = t.beacons.iter().filter(|b| b.in_span).count();
        let mut text = if !t.configured {
            "HF beacons: waiting for samples".to_string()
        } else {
            format!(
                "{:.2} - {:.2} MHz, {} beacon{} in the span, {} heard now, {:.1} dBFS{}",
                t.span_lo_hz / 1e6,
                t.span_hi_hz / 1e6,
                in_span,
                if in_span == 1 { "" } else { "s" },
                t.heard_now,
                t.power_db,
                if self.clock {
                    ""
                } else {
                    " (no clock: NCDXF slots not judged)"
                }
            )
        };
        if !self.list_note.is_empty() {
            text += " | ";
            text += &self.list_note;
        }
        let best = t
            .beacons
            .iter()
            .filter(|b| b.heard)
            .map(|b| b.snr)
            .fold(f32::NAN, f32::max);
        RxStatus {
            locked: t.heard_now > 0,
            level_db: t.power_db as f32,
            snr_db: best.is_finite().then_some(best),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.started = false;
        self.logged.clear();
        self.rs.reset();
        self.ssb.reset();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "clock",
                "Time base",
                if self.clock {
                    "computer clock"
                } else {
                    "none (recording)"
                },
                &["computer clock", "none (recording)"],
            ),
            Param::float("ppm", "Radio frequency error, ppm", self.ppm, -200.0, 200.0),
            Param::float(
                "clock_offset",
                "Computer clock ahead of UTC, s",
                self.clock_off,
                -60.0,
                60.0,
            ),
            Param::text(
                "locator",
                "Your locator (distance and bearing)",
                &self.locator,
            ),
            Param::float(
                "listen_khz",
                "Listen to (kHz, 0 off)",
                self.listen_khz,
                0.0,
                1e6,
            ),
            Param::text(
                "beacon_file",
                "Beacon list JSON file (empty: the shipped list)",
                &self.list_file,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = |w: &str| Err(Error::Format(format!("{key}: {w}")));
        let num = |v: &str, lo: f64, hi: f64| -> Option<f64> {
            v.trim()
                .parse::<f64>()
                .ok()
                .filter(|x| x.is_finite() && *x >= lo && *x <= hi)
        };
        match key {
            "clock" => match value {
                "computer clock" => self.set_origin(None, true),
                "none (recording)" => self.set_origin(None, false),
                _ => return bad("not a choice"),
            },
            "ppm" => match num(value, -200.0, 200.0) {
                Some(v) => {
                    self.ppm = v;
                    self.an.set_ppm(v);
                }
                None => return bad("-200 .. 200"),
            },
            "clock_offset" => match num(value, -60.0, 60.0) {
                Some(v) => {
                    self.clock_off = v;
                    self.an.set_clock_offset(v);
                }
                None => return bad("-60 .. 60"),
            },
            "locator" => {
                let v = value.trim();
                if v.is_empty() {
                    self.an.set_observer(None);
                } else if let Some(p) = from_maidenhead(v) {
                    self.an.set_observer(Some(p));
                } else {
                    return bad("not a Maidenhead locator");
                }
                self.locator = v.to_string();
            }
            "listen_khz" => match num(value, 0.0, 1e6) {
                Some(v) => {
                    self.listen_khz = v;
                    self.listen_shift = f64::NAN;
                }
                None => return bad("0 .. 1000000"),
            },
            "beacon_file" => {
                let p = value.trim();
                if p.is_empty() {
                    self.an.set_beacons(default_beacons());
                    self.list_note.clear();
                } else {
                    let meta = std::fs::metadata(p).map_err(Error::Io)?;
                    if meta.len() > 16 << 20 {
                        return bad("file over 16 MB");
                    }
                    let text = std::fs::read_to_string(p).map_err(Error::Io)?;
                    let l = list::from_json(&text).map_err(Error::Format)?;
                    self.list_note = format!("{} beacons from {}", l.len(), p);
                    self.an.set_beacons(l);
                }
                self.list_file = p.to_string();
                self.logged.clear();
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        if c.is_finite() && c != self.centre {
            self.centre = c;
            self.started = false;
            self.listen_shift = f64::NAN;
        }
    }
}

/// The test signal of the mode: single-letter beacons D and K (keyed at +15 dB in 100 Hz) on the 13.5277 MHz cluster
/// and a steady carrier that is no beacon, plus the NCDXF beacons on 14.100 MHz on the computer clock (the slot of each
/// beacon, at 10 to 25 dB), centred on the mode's default frequency.
pub struct HfbGen {
    pub(super) g: signal::Gen,
}

impl HfbGen {
    pub fn new(rate: f64, centre: f64, start_utc: f64) -> HfbGen {
        let mut g = signal::Gen::new(rate, centre, start_utc, 0.04, 7);
        let fits = |f: f64| (f - centre).abs() < 0.4 * rate - 3000.0;
        let letter = |khz: f64, c: char| signal::GenSrc {
            kind: signal::SrcKind::Letter,
            freq_hz: khz * 1e3,
            letter: c,
            snr100_db: 15.0,
            unit: 0.1,
            gap_units: 7.0,
            ..signal::GenSrc::default()
        };
        for s in [
            letter(13527.7, 'D'),
            letter(13528.3, 'K'),
            signal::GenSrc {
                freq_hz: 13528.45e3,
                snr100_db: 15.0,
                ..signal::GenSrc::default()
            },
        ] {
            if fits(s.freq_hz) {
                g.add(s);
            }
        }
        if fits(14.1e6) {
            for k in 0..list::NCDXF_BEACONS {
                g.add(signal::GenSrc {
                    kind: signal::SrcKind::Ncdxf,
                    freq_hz: 14.1e6,
                    ncdxf_idx: k,
                    band: 0,
                    snr100_db: 10.0 + (k % 4) as f64 * 5.0,
                    ..signal::GenSrc::default()
                });
            }
        }
        HfbGen { g }
    }
}

impl Generator for HfbGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.g.generate(out);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(HfbReceiver::new())
}
pub fn generator() -> Box<dyn Generator> {
    Box::new(HfbGen::new(RATE, DEFAULT_HZ, now_utc()))
}
