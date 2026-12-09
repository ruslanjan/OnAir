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

impl Receiver for AirbandRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        let mut pcm = Vec::new();
        for (i, &x) in iq.iter().enumerate() {
            let x = clean(x, 1e3);
            let x = C64::new(x.re as f64, x.im as f64);
            self.power += x.norm_sqr();
            self.npow += 1;
            self.n_in += 1;
            self.watch(x);
            for k in 0..self.ch.len() {
                if self.ch[k].in_band {
                    self.run_channel(k, x);
                }
            }
            if self.n_in % 4800 == 0 {
                self.output(&mut pcm);
            }
            if self.n_in % (RATE as i64 / 2) == 0 {
                self.estimate_tune();
            }
            let _ = i;
        }
        if self.npow > 0 && !iq.is_empty() {
            self.level = db(self.power / self.npow as f64) as f32;
            self.power = 0.0;
            self.npow = 0;
        }
        if !pcm.is_empty() {
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: pcm,
            });
        }
        out.decodes.append(&mut self.pending);
        self.decodes += out.decodes.len() as u64;
        if self.n_in >= self.next_table {
            self.next_table = self.n_in + RATE as i64 / 2;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let open: Vec<String> = self
            .ch
            .iter()
            .filter(|c| c.active)
            .map(|c| c.name())
            .collect();
        RxStatus {
            locked: !open.is_empty(),
            level_db: self.level,
            snr_db: self
                .ch
                .iter()
                .filter(|c| c.active)
                .map(|c| c.snr)
                .reduce(f32::max),
            text: format!(
                "{} channels, open: {}",
                self.ch.len(),
                if open.is_empty() {
                    "none".into()
                } else {
                    open.join(" ")
                }
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = AirbandRx::new();
        n.dial = self.dial;
        n.list = std::mem::take(&mut self.list);
        n.sql = self.sql;
        n.hang = self.hang;
        n.auto = self.auto;
        n.decodes = self.decodes;
        *self = n;
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        let list: Vec<String> = self
            .list
            .iter()
            .map(|c| {
                if c.label.is_empty() {
                    channel_name(c.freq, c.is833)
                } else {
                    format!("{} {}", channel_name(c.freq, c.is833), c.label)
                }
            })
            .collect();
        vec![
            Param::text(
                "channels",
                "Channels (name or MHz and a label, comma separated)",
                &list.join(", "),
            ),
            Param::float(
                "squelch",
                "Squelch, dB over the noise",
                self.sql,
                -5.0,
                45.0,
            ),
            Param::float("hang", "Squelch hang, s", self.hang, 0.0, 5.0),
            Param::bool("auto", "Open channels the band watch finds", self.auto),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "channels" => {
                let mut l = Vec::new();
                for item in value.split([',', ';', '\n']) {
                    let item = item.trim();
                    if item.is_empty() {
                        continue;
                    }
                    let (f, label) = match item.split_once(char::is_whitespace) {
                        Some((a, b)) => (a, b.trim()),
                        None => (item, ""),
                    };
                    let (freq, is833) = parse_channel(f)
                        .ok_or_else(|| Error::Format(format!("\"{f}\": not an airband channel")))?;
                    if l.len() < MAX_CH {
                        l.push(ChannelCfg {
                            freq,
                            is833,
                            label: label.chars().take(32).collect(),
                        });
                    }
                }
                self.list = l;
                self.rebuild();
                Ok(())
            }
            "squelch" | "hang" => {
                let (lo, hi) = if key == "squelch" {
                    (-5.0, 45.0)
                } else {
                    (0.0, 5.0)
                };
                ParamKind::Float { min: lo, max: hi }.check(value)?;
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(value.into()))?;
                if key == "squelch" {
                    self.sql = v;
                } else {
                    self.hang = v;
                }
                Ok(())
            }
            "auto" => {
                ParamKind::Bool.check(value)?;
                self.auto = value == "true";
                if !self.auto {
                    let keep: Vec<bool> = self.ch.iter().map(|c| !c.auto).collect();
                    let mut i = 0;
                    self.ch.retain(|_| {
                        i += 1;
                        keep[i - 1]
                    });
                    let mut i = 0;
                    self.born.retain(|_| {
                        i += 1;
                        keep[i - 1]
                    });
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        let d = if d.is_finite() && d > 0.0 {
            d
        } else {
            DEFAULT_DIAL
        };
        if (d - self.dial).abs() > 0.5 {
            self.dial = d;
            self.tune_err = 0.0;
            self.rebuild();
        }
    }
}
