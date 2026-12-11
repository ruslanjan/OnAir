// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Beacon {
    pub(super) fn chip(&mut self, v: f32) {
        self.chips.push_back(v);
        self.chip_n += 1;
        if self.chips.len() > 4096 {
            self.chips.pop_front();
        }
        // bi-phase: pairs of opposite chips at one alignment
        if self.chips.len() >= 2 {
            let a = self.chips[self.chips.len() - 2];
            let opp = ((a > 0.0) != (v > 0.0)) as u8 as f64;
            let k = (self.chip_n % 2) as usize;
            self.pair_score[k] += (opp - self.pair_score[k]) * 0.01;
        }
        if self.chip_n > 400 {
            let (b, alt) = (
                self.pair_score[0].max(self.pair_score[1]),
                self.pair_score[0].min(self.pair_score[1]),
            );
            let bi = b > 0.9 && alt < 0.8;
            if self.biphase != Some(bi) {
                self.biphase = Some(bi);
                self.framer = Framer::default();
            }
            self.pair_phase = if self.pair_score[0] >= self.pair_score[1] {
                0
            } else {
                1
            };
        }
        match self.biphase {
            Some(true) => {
                // the pair ends at a chip of parity pair_phase; bi-phase-L: 1 = high then low
                if (self.chip_n % 2) as usize == self.pair_phase && self.chips.len() >= 2 {
                    let a = self.chips[self.chips.len() - 2];
                    self.framer.push((a - v > 0.0) as u8);
                }
            }
            Some(false) => self.framer.push((v > 0.0) as u8),
            None => {}
        }
        for f in std::mem::take(&mut self.framer.frames) {
            self.frame_done(&f);
            if self.out.len() < 64 {
                self.out.push(f);
            }
        }
    }

    pub(super) fn frame_done(&mut self, f: &BeaconFrame) {
        if f.checksum_ok {
            self.frames_ok += 1;
        } else {
            self.frames_bad += 1;
        }
        // the counter: a byte that goes up by one from frame to frame
        if let Some(p) = &self.last_frame
            && p.len() == f.bytes.len()
        {
            self.ctr_votes.resize(f.bytes.len(), 0);
            for (i, (a, b)) in p.iter().zip(&f.bytes).enumerate() {
                if b.wrapping_sub(*a) == 1 || (*b == 0 && *a > 0) {
                    self.ctr_votes[i] += 1;
                } else {
                    self.ctr_votes[i] = 0;
                }
            }
            self.counter_byte = self
                .ctr_votes
                .iter()
                .enumerate()
                .filter(|(_, v)| **v >= 3)
                .map(|(i, _)| i)
                .next();
        }
        self.last_frame = Some(f.bytes.clone());
    }
}

impl SatBeaconReceiver {
    pub fn new() -> Self {
        SatBeaconReceiver {
            b: Beacon::new(RATE),
            level: -120.0,
            centre: 0.0,
            announced: None,
            decodes: 0,
            since_table: 0.0,
            carrier_khz: 0.0,
            recent: VecDeque::new(),
        }
    }

    pub fn beacon(&self) -> &Beacon {
        &self.b
    }

    pub(super) fn tables(&self) -> Vec<TableOut> {
        let b = &self.b;
        let c = b.carrier_hz();
        let lines = TableOut {
            key: "lines".into(),
            title: "Narrow lines".into(),
            columns: ["Offset", "RF", "Level", "C/N0", "From the carrier"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: b
                .lines
                .iter()
                .map(|l| {
                    vec![
                        format!("{:+.3} kHz", l.hz / 1e3),
                        if self.centre > 0.0 {
                            format!("{:.6} MHz", (self.centre + l.hz) / 1e6)
                        } else {
                            String::new()
                        },
                        format!("{:.1} dBFS", l.level_db),
                        format!("{:.1} dB-Hz", l.cn0_dbhz),
                        c.map_or(String::new(), |c| format!("{:+.3} kHz", (l.hz - c) / 1e3)),
                    ]
                })
                .collect(),
        };
        let mut rows = vec![vec![
            "Carrier".into(),
            c.map_or("searching".into(), |c| format!("{:+.1} Hz", c)),
        ]];
        if let Some(v) = b.cn0() {
            rows.push(vec!["C/N0".into(), format!("{v:.1} dB-Hz")]);
        }
        if let Some(d) = b.drift_hz_min() {
            rows.push(vec!["Drift".into(), format!("{d:+.1} Hz/min")]);
        }
        rows.push(vec![
            "Carrier loop".into(),
            if b.locked() {
                "locked".into()
            } else {
                "not locked".into()
            },
        ]);
        if let Some(s) = b.sub_hz {
            rows.push(vec!["Subcarrier".into(), format!("{:.1} kHz", s / 1e3)]);
        }
        if let Some(r) = b.chip_rate {
            let bi = b.biphase == Some(true);
            rows.push(vec![
                "Data".into(),
                format!(
                    "{:.1} bit/s, {}",
                    if bi { r / 2.0 } else { r },
                    if bi { "bi-phase" } else { "NRZ" }
                ),
            ]);
        }
        if b.frame_bits() > 0 {
            rows.push(vec![
                "Frames".into(),
                format!(
                    "{} bits, {} checksum ok, {} not",
                    b.frame_bits(),
                    b.frames_ok,
                    b.frames_bad
                ),
            ]);
        }
        if let Some(k) = b.counter_byte {
            rows.push(vec!["Counter".into(), format!("byte {k}")]);
        }
        let beacon = TableOut {
            key: "beacon".into(),
            title: "Beacon".into(),
            columns: vec!["".into(), "".into()],
            rows,
        };
        let frames = TableOut {
            key: "frames".into(),
            title: "Telemetry frames".into(),
            columns: vec!["Check".into(), "Bytes".into()],
            rows: self
                .recent
                .iter()
                .map(|f| {
                    vec![
                        if f.checksum_ok {
                            "ok".into()
                        } else {
                            "bad".into()
                        },
                        hex(&f.bytes),
                    ]
                })
                .collect(),
        };
        vec![lines, beacon, frames]
    }
}

impl Receiver for SatBeaconReceiver {
    fn mode(&self) -> ModeId {
        SATBEACON
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let db = level_db(iq);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        let clean: Vec<Complex32> = iq
            .iter()
            .map(|v| {
                if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                    *v
                } else {
                    Complex32::new(0.0, 0.0)
                }
            })
            .collect();
        self.b.process(&clean);
        if self.b.locked()
            && let (Some(c), Some(cn0)) = (self.b.carrier_hz(), self.b.cn0())
            && self.announced.is_none_or(|a| (a - c).abs() > 1000.0)
        {
            self.announced = Some(c);
            self.decodes += 1;
            let mut d = Decode::new(
                SATBEACON,
                format!("Beacon carrier at {:+.3} kHz, C/N0 {cn0:.1} dB-Hz", c / 1e3),
            )
            .field("offset_hz", format!("{c:.1}"))
            .field("cn0_dbhz", format!("{cn0:.1}"));
            if self.centre > 0.0 {
                d = d.field("rf_hz", format!("{:.0}", self.centre + c));
            }
            out.decodes.push(d);
        }
        for f in self.b.take_frames() {
            if f.checksum_ok {
                self.decodes += 1;
                let ctr = self.b.counter_byte.and_then(|k| f.bytes.get(k).copied());
                let head = match ctr {
                    Some(c) => format!("Frame {c}"),
                    None => "Frame".to_string(),
                };
                let mut d = Decode::new(
                    SATBEACON,
                    format!(
                        "{head}: {}... ({} bytes, checksum ok)",
                        hex(&f.bytes[..f.bytes.len().min(16)]),
                        f.bytes.len()
                    ),
                )
                .field("sync", f.sync)
                .field("bytes", hex(&f.bytes));
                if let Some(c) = ctr {
                    d = d.field("counter", c);
                }
                out.decodes.push(d);
            }
            self.recent.push_back(f);
            if self.recent.len() > 48 {
                self.recent.pop_front();
            }
        }
        self.since_table += iq.len() as f64 / RATE;
        if self.since_table >= 1.0 {
            self.since_table = 0.0;
            out.tables.extend(self.tables());
        }
    }

    fn status(&self) -> RxStatus {
        let b = &self.b;
        let text = match (b.carrier_hz(), b.locked()) {
            (Some(c), true) => {
                let mut t = format!("carrier {:+.3} kHz", c / 1e3);
                if let Some(v) = b.cn0() {
                    t += &format!(", C/N0 {v:.1} dB-Hz");
                }
                if let Some(d) = b.drift_hz_min() {
                    t += &format!(", drift {d:+.1} Hz/min");
                }
                if b.frame_bits() > 0 {
                    t += &format!(", frames {} ok", b.frames_ok);
                }
                t
            }
            _ => "looking for a carrier".into(),
        };
        RxStatus {
            locked: b.locked(),
            level_db: self.level,
            snr_db: b.cn0().map(|v| (v - 30.0) as f32),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let pick = self.b.pick_hz;
        self.b = Beacon::new(RATE);
        self.b.pick(pick);
        self.announced = None;
        self.recent.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "carrier",
            "Carrier offset, kHz (0: the strongest line)",
            self.carrier_khz,
            -1000.0,
            1000.0,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "carrier" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| Error::Format(value.into()))?;
        if !v.is_finite() || v.abs() > 1000.0 {
            return Err(Error::Format(value.into()));
        }
        self.carrier_khz = v;
        self.b.pick((v != 0.0).then_some(v * 1e3));
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.centre = center + offset;
    }
}
