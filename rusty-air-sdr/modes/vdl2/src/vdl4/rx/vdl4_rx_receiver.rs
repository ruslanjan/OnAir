// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Vdl4Rx {
    pub(super) fn tables(&mut self, out: &mut RxOutput) {
        let now = self.now();
        let ex = self.expiry;
        self.aircraft.retain(|_, a| now - a.last <= ex);
        let mut v: Vec<&Aircraft> = self.aircraft.values().collect();
        v.sort_by(|a, b| b.last.total_cmp(&a.last));
        let rows = v
            .iter()
            .take(300)
            .map(|a| {
                vec![
                    format!("{:06X}", a.addr),
                    addr_type_name(a.src_type).to_string(),
                    format!("{:.3}", a.freq / 1e6),
                    a.pos.map(|p| format!("{:.4}", p.0)).unwrap_or_default(),
                    a.pos.map(|p| format!("{:.4}", p.1)).unwrap_or_default(),
                    a.alt_ft.map(|x| x.to_string()).unwrap_or_default(),
                    a.msgs.to_string(),
                    format!("{:.1}", a.level),
                    format!("{:.0}", now - a.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl4_aircraft".into(),
            title: "VDL4 stations".into(),
            columns: [
                "Address", "Type", "MHz", "Lat", "Lon", "Alt ft", "Msgs", "dB", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let rows = self
            .ch
            .iter()
            .map(|c| {
                vec![
                    format!("{:.3}", c.freq / 1e6),
                    if c.in_band {
                        "yes"
                    } else {
                        "outside the capture"
                    }
                    .to_string(),
                    format!("{:.1}", 10.0 * c.floor.max(1e-12).log10()),
                    c.bursts.to_string(),
                    c.good.to_string(),
                    c.bad.to_string(),
                    if now - c.last_heard < 2.0 {
                        "active".into()
                    } else {
                        String::new()
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl4_channels".into(),
            title: "VDL4 channels".into(),
            columns: [
                "MHz",
                "In capture",
                "Noise dB",
                "Bursts",
                "Good",
                "Bad",
                "State",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for Vdl4Rx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        super::super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.rebuild {
            self.setup();
        }
        for chunk in iq.chunks(32768) {
            let mut frames = Vec::new();
            let taps = self.taps;
            for (i, c) in self.ch.iter_mut().enumerate().filter(|(_, c)| c.in_band) {
                Self::run_chan(c, i, &taps, chunk, &mut frames);
            }
            self.samples += chunk.len() as u64;
            self.held.extend(frames);
            if self.held.len() > 256 {
                let n = self.held.len() - 256;
                self.held.drain(..n);
            }
            // a frame is final once every channel has passed 0.1 s beyond it
            let now = self
                .ch
                .iter()
                .filter(|c| c.in_band)
                .map(|c| c.n_out as f64 / (BIT_RATE * OSR as f64))
                .fold(f64::MAX, f64::min);
            if now < f64::MAX {
                self.flush(now, false, out);
            }
            if self.samples >= self.next_table {
                self.next_table = self.samples + RATE as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let inb = self.ch.iter().filter(|c| c.in_band).count();
        RxStatus {
            locked: self.now() - self.last_good < 30.0,
            level_db: self
                .ch
                .iter()
                .filter(|c| c.floor > 0.0)
                .map(|c| 10.0 * c.floor.log10())
                .fold(-120.0, f32::max),
            snr_db: (self.decodes > 0).then_some(self.last_snr),
            text: format!(
                "{inb} of {} channels in the capture, {} stations, {} good, {} bad",
                self.ch.len(),
                self.aircraft.len(),
                self.ch.iter().map(|c| c.good).sum::<u64>(),
                self.ch.iter().map(|c| c.bad).sum::<u64>()
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.rebuild = true;
        self.samples = 0;
        self.next_table = 0;
        self.last_good = -1e9;
        self.aircraft.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::text(
                "channels",
                "Channels (MHz, or europe)",
                &channels_text(&self.want),
            ),
            Param::text(
                "reference",
                "Receiver position \"lat, lon\" (for the first fix of an aircraft)",
                &self
                    .reference
                    .map(|(a, b)| format!("{a}, {b}"))
                    .unwrap_or_default(),
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        let bad = |w: &str| Err(rusty_air_sdr_core::Error::Format(format!("\"{value}\": {w}")));
        match key {
            "channels" => {
                let w = if v.eq_ignore_ascii_case("europe") {
                    europe()
                } else {
                    match parse_channels(v, 117.975, 137.0) {
                        Some(w) => w,
                        None => return bad("a list of frequencies between 118 and 137 MHz"),
                    }
                };
                if w != self.want {
                    self.want = w;
                    self.rebuild = true;
                }
            }
            "reference" => {
                if v.is_empty() {
                    self.reference = None;
                } else {
                    let p: Vec<f64> = v
                        .split([',', ' '])
                        .filter(|s| !s.is_empty())
                        .filter_map(|s| s.parse().ok())
                        .collect();
                    match p[..] {
                        [la, lo] if la.abs() <= 90.0 && lo.abs() <= 180.0 => {
                            self.reference = Some((la, lo))
                        }
                        _ => return bad("latitude, longitude in degrees"),
                    }
                }
            }
            _ => {
                return Err(rusty_air_sdr_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: rusty_air_sdr_core::Hz, offset: rusty_air_sdr_core::Hz) {
        if center.is_finite()
            && offset.is_finite()
            && (center != self.center || offset != self.offset)
        {
            self.center = center;
            self.offset = offset;
            self.rebuild = true;
        }
    }
}
