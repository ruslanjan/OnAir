// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FbrRx {
    pub(super) fn analyse(&mut self) {
        let n = self.bits.len();
        if n < BIT_MIN {
            return;
        }
        let g0 = self.bit_count - n as u64;
        let mut col: Vec<Vec<u8>> = (0..16).map(|_| Vec::with_capacity(n / 16 + 1)).collect();
        for (i, &b) in self.bits.iter().enumerate() {
            col[((g0 + i as u64) % 16) as usize].push(b);
        }
        let mut res: Vec<FbrChannel> = Vec::with_capacity(16);
        let (mut s_cols, mut s_col) = (0, 0usize);
        let mut quality = self.sync_quality;
        for (c, v) in col.iter().enumerate() {
            let m = v.len();
            let mut r = FbrChannel {
                cls: '-',
                hex: hex64(v),
                ..FbrChannel::default()
            };
            let ones = v.iter().filter(|&&b| b != 0).count();
            let trans = v.windows(2).filter(|w| w[0] != w[1]).count();
            r.ones = ones as f32 / m.max(1) as f32;
            r.activity = if m > 1 {
                trans as f32 / (m - 1) as f32
            } else {
                0.0
            };
            if r.ones >= 0.9 || r.ones <= 0.1 {
                r.cls = 'i';
            } else if r.activity >= 0.9 {
                r.cls = 'r';
            } else {
                let mut found = None;
                for p in 3..=64usize {
                    if m < p + 64 {
                        break;
                    }
                    let agree = (0..m - p).filter(|&i| v[i] == v[i + p]).count();
                    let a = agree as f64 / (m - p) as f64;
                    if a >= 0.8 {
                        found = Some((p, a));
                        break;
                    }
                }
                if let Some((p, a)) = found {
                    r.cls = 'S';
                    r.period = p;
                    s_cols += 1;
                    s_col = c;
                    quality = (a * 100.0).round() as u32;
                } else if r.ones > 0.3 && r.ones < 0.7 && r.activity > 0.3 && r.activity < 0.7 {
                    r.cls = 'e';
                }
            }
            res.push(r);
        }
        let was = self.framed;
        if s_cols == 1 {
            self.sync_quality = quality;
            if was && self.sync_col != Some(s_col) {
                self.blocks_bad += 1;
                self.say("the sync channel moved: frame alignment redone");
            }
            let new = !was || self.sync_col != Some(s_col);
            if new {
                self.frame_base = self.bit_count;
                self.frames = 0;
            }
            self.sync_col = Some(s_col);
            self.lost_count = 0;
            self.framed = true;
            self.ambiguous = false;
            self.state = 3;
            self.sync_period = res[s_col].period;
            self.ch = (0..16).map(|k| res[(s_col + k) % 16].clone()).collect();
            self.status = format!("[{}]", self.ch.iter().map(|c| c.cls).collect::<String>());
            self.frames = (self.bit_count - self.frame_base) / 16;
            if new {
                let msg = format!(
                    "sync channel found, repeats every {} frames: {}",
                    self.sync_period, self.status
                );
                self.say(&msg);
                self.decodes.push(
                    Decode::new(
                        ID,
                        format!(
                            "Fleet Broadcast framed {}, sync repeat {} frames",
                            self.status, self.sync_period
                        ),
                    )
                    .field("channels", &self.status)
                    .field("sync_period", self.sync_period)
                    .field("sync_quality", self.sync_quality),
                );
            }
            // the last frames: 16 bits starting at a sync column bit
            self.frame_log.clear();
            let mut end = self.bit_count as i64 - 1;
            while end.rem_euclid(16) != ((s_col + 15) % 16) as i64 {
                end -= 1;
            }
            for f in (0..FRAMES_SHOWN as i64).rev() {
                let last = end - 16 * f;
                let first = last - 15;
                if first < g0 as i64 {
                    continue;
                }
                let mut w = 0u32;
                for i in first..=last {
                    w = (w << 1) | u32::from(self.bits[(i - g0 as i64) as usize]);
                }
                self.frame_log.push(format!("{w:04X}"));
            }
        } else {
            if s_cols > 1 {
                if !self.ambiguous {
                    self.say("several columns repeat: the frame start cannot be told");
                }
                self.ambiguous = true;
            } else {
                self.ambiguous = false;
            }
            if was {
                self.lost_count += 1;
                if self.lost_count >= 3 {
                    self.framed = false;
                    self.state = 2;
                    self.blocks_bad += 1;
                    self.sync_col = None;
                    self.sync_period = 0;
                    self.frame_log.clear();
                    self.ch = res;
                    self.status =
                        format!("[{}]", self.ch.iter().map(|c| c.cls).collect::<String>());
                    self.say("the sync channel is gone: frame alignment lost");
                } else if let Some(sc) = self.sync_col {
                    self.ch = (0..16).map(|k| res[(sc + k) % 16].clone()).collect();
                }
            } else {
                self.ch = res;
                self.sync_period = 0;
                self.status = format!("[{}]", self.ch.iter().map(|c| c.cls).collect::<String>());
            }
        }
    }

    pub(super) fn publish(&self, out: &mut RxOutput) {
        let name = |c: char| match c {
            'S' => "sync (repeating)",
            'r' => "reversals",
            'i' => "idle",
            'e' => "random-looking (not decoded)",
            _ => "-",
        };
        out.tables.push(TableOut {
            key: "channels".into(),
            title: if self.framed {
                "Fleet Broadcast channels".into()
            } else {
                "Fleet Broadcast columns (frame start not known)".into()
            },
            columns: [
                "Channel",
                "Class",
                "Activity %",
                "Ones %",
                "Period",
                "Last 64 bits",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .ch
                .iter()
                .enumerate()
                .map(|(k, c)| {
                    vec![
                        k.to_string(),
                        name(c.cls).into(),
                        format!("{:.0}", c.activity * 100.0),
                        format!("{:.0}", c.ones * 100.0),
                        if c.period > 0 {
                            c.period.to_string()
                        } else {
                            String::new()
                        },
                        c.hex.clone(),
                    ]
                })
                .collect(),
        });
        let freq = if self.center > 0.0 {
            (self.center + self.cfo) / 1e6
        } else {
            0.0
        };
        let carrier = if self.state > 0 && freq > 0.0 {
            carrier_near(freq, 5.0).unwrap_or("")
        } else {
            ""
        };
        let st = ["listening", "carrier found", "bits", "framed"][usize::from(self.state.min(3))];
        out.tables.push(TableOut {
            key: "modem".into(),
            title: "Fleet Broadcast modem".into(),
            columns: vec!["Item".into(), "Value".into()],
            rows: vec![
                vec!["State".into(), st.into()],
                vec!["Carrier offset Hz".into(), format!("{:+.1}", self.cfo)],
                vec![
                    "Frequency MHz".into(),
                    if freq > 0.0 {
                        format!("{freq:.5}")
                    } else {
                        String::new()
                    },
                ],
                vec!["Listed carrier".into(), carrier.into()],
                vec!["Tone over floor dB".into(), format!("{:.0}", self.tone_db)],
                vec!["Clock ppm".into(), format!("{:+.0}", self.clock_ppm())],
                vec!["SNR dB (1.2 kHz)".into(), format!("{:.1}", self.snr_db())],
                vec!["Symbols".into(), self.symbols.to_string()],
                vec!["Inverted".into(), self.invert.to_string()],
                vec!["Channels".into(), self.status.clone()],
                vec!["Sync repeat (frames)".into(), self.sync_period.to_string()],
                vec!["Sync agreement %".into(), self.sync_quality.to_string()],
                vec!["Frames".into(), self.frames.to_string()],
            ],
        });
        if !self.frame_log.is_empty() {
            out.tables.push(TableOut {
                key: "frames".into(),
                title: "Last frames (channel 0 is the top bit)".into(),
                columns: vec!["Frame".into()],
                rows: self.frame_log.iter().map(|f| vec![f.clone()]).collect(),
            });
        }
    }
}

impl Receiver for FbrRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let pub_n = (PUB_SEC * self.rate) as u64;
        for &x in iq {
            let x = clean(x);
            let z = Complex64::new(f64::from(x.re), f64::from(x.im));
            self.level = self.level * 0.9999 + 0.0001 * z.norm_sqr();
            self.mix_ph *= self.mix_rot;
            self.mix_n += 1;
            if self.mix_n >= 1024 {
                self.mix_n = 0;
                let m = self.mix_ph.norm();
                if m > 0.0 {
                    self.mix_ph /= m;
                } else {
                    self.mix_ph = Complex64::new(1.0, 0.0);
                }
            }
            self.box_acc += z * self.mix_ph;
            self.box_count += 1;
            if self.box_count >= self.d {
                self.box_count = 0;
                let b = self.box_acc / self.d as f64;
                self.box_acc = Complex64::new(0.0, 0.0);
                self.on_base(b);
            }
            self.n_in += 1;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + pub_n;
                self.publish(out);
            }
        }
        out.decodes.append(&mut self.decodes);
        if !self.events.is_empty() {
            out.text.push(TextOut {
                channel: "events".into(),
                text: std::mem::take(&mut self.events),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let text = match self.state {
            0 => "listening for a Fleet Broadcast carrier".to_owned(),
            1 => format!(
                "BPSK carrier at {:+.0} Hz, {:.0} dB over the floor, looking for the 1200 Bd clock",
                self.cfo, self.tone_db
            ),
            2 => format!(
                "1200 Bd bits, {}",
                if self.ambiguous {
                    "several repeating columns: frame start not known"
                } else {
                    "looking for the sync channel"
                }
            ),
            _ => format!(
                "framed {}, sync repeat {} frames, {} frames",
                self.status, self.sync_period, self.frames
            ),
        };
        RxStatus {
            locked: self.framed,
            level_db: db(self.level) as f32,
            snr_db: (self.state >= 2).then(|| self.snr_db()),
            text,
            decodes: self.frames,
        }
    }

    fn reset(&mut self) {
        let (c, inv) = (self.center, self.invert);
        *self = FbrRx::new(self.rate);
        self.center = c;
        self.invert = inv;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "invert",
            "Invert bit polarity (not published)",
            self.invert,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> rusty_air_sdr_core::Result<()> {
        match (key, value) {
            ("invert", "true" | "false") => {
                let on = value == "true";
                if on != self.invert {
                    self.invert = on;
                    self.clear_bits();
                    if self.framed {
                        self.framed = false;
                        self.state = 2;
                        self.sync_col = None;
                        self.status.clear();
                        self.frame_log.clear();
                    }
                }
                Ok(())
            }
            ("invert", _) => Err(rusty_air_sdr_core::Error::Format(format!(
                "invert: \"{value}\" is not true or false"
            ))),
            _ => Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let c = center + offset;
        self.center = if c.is_finite() && center > 0.0 {
            c
        } else {
            0.0
        };
    }
}
