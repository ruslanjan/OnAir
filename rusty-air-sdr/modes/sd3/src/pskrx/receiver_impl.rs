// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl PskReceiver {
    pub(super) fn tables(&self, out: &mut RxOutput) {
        let Some(a) = &self.last else { return };
        let mut rows = vec![
            vec!["status".into(), self.status.clone()],
            vec!["carrier".into(), format!("{:+.1} Hz", self.cfo_hz)],
            vec![
                "-3 dB / 99 % width".into(),
                format!("{:.1} / {:.1} Hz", a.carrier.bw3_hz, a.carrier.occ_hz),
            ],
            vec![
                "lines".into(),
                format!(
                    "|x|^2 {:.1} dB, x^2 {:.1}, x^4 {:.1}, x^8 {:.1}",
                    a.line_env, a.line2, a.line4, a.line8
                ),
            ],
        ];
        if a.rate_found {
            rows.push(vec![
                "symbol rate".into(),
                format!(
                    "{:.2} Bd{}",
                    a.baud,
                    if a.baud_snapped { " (standard)" } else { "" }
                ),
            ]);
            rows.push(vec![
                "order".into(),
                format!("{} ({:.0} % sure)", a.order.name(), 100.0 * a.order_conf),
            ]);
            rows.push(vec!["pulse".into(), a.shape.clone()]);
            rows.push(vec![
                "Doppler".into(),
                format!("{:+.2} Hz/s", a.doppler_hz_per_sec),
            ]);
        }
        if self.locked {
            rows.push(vec![
                "EVM / Eb/N0".into(),
                format!("{:.0} % / {:.1} dB", 100.0 * self.evm, self.ebn0_db),
            ]);
            rows.push(vec![
                "symbols / bits".into(),
                format!("{} / {}", self.symbols, self.bits_total),
            ]);
            rows.push(vec!["sync words".into(), self.syncs.to_string()]);
            rows.push(vec![
                "phase ambiguity".into(),
                if self.bitdec.resolved() && !self.sync_bits.is_empty() {
                    format!(
                        "rotation {}, {}",
                        self.bitdec.rotation(),
                        if self.bitdec.conj() {
                            "inverted"
                        } else {
                            "upright"
                        }
                    )
                } else {
                    "not resolved".into()
                },
            ]);
        }
        out.tables.push(TableOut {
            key: "analysis".into(),
            title: "PSK analysis".into(),
            columns: vec!["item".into(), "value".into()],
            rows,
        });
        if !a.rates.is_empty() {
            out.tables.push(TableOut {
                key: "rates".into(),
                title: "Symbol rate candidates".into(),
                columns: vec!["Bd".into(), "confidence".into(), "from".into()],
                rows: a
                    .rates
                    .iter()
                    .take(5)
                    .map(|r| {
                        vec![
                            format!("{:.2}", r.baud),
                            format!("{:.2}", r.conf),
                            r.how.into(),
                        ]
                    })
                    .collect(),
            });
        }
    }
}

impl Receiver for PskReceiver {
    fn mode(&self) -> ModeId {
        ModeId(ID)
    }

    fn process(&mut self, iq: &[Cf], out: &mut RxOutput) {
        let analyses = self.analyses;
        let mut at = 0;
        while at < iq.len() {
            // chunks end at the analysis and tracking points: the same results for any block size
            let next = if self.locked {
                self.next_track
            } else {
                self.next_analyse
            };
            let left = next.saturating_sub(self.n_in).max(1) as usize;
            let c = (iq.len() - at).min(left).min(16384);
            self.chunk(&iq[at..at + c]);
            at += c;
        }
        if self.n_power > 0 {
            self.level_db = (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32;
            self.power = 0.0;
            self.n_power = 0;
        }
        out.decodes.append(&mut self.events);
        if self.analyses != analyses || self.now() >= self.next_tab {
            self.next_tab = self.now() + 1.0;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let text = match self.state {
            2 => format!(
                "PSK: {} {:.0} Bd, Eb/N0 {:.0} dB, {}",
                self.order.name(),
                self.baud,
                self.ebn0_db,
                if self.syncs > 0 {
                    format!("{} sync words", self.syncs)
                } else {
                    "locked".into()
                }
            ),
            1 => "PSK: signal found, analysing".into(),
            _ => "PSK: searching".into(),
        };
        RxStatus {
            locked: self.locked,
            level_db: self.level_db,
            snr_db: self
                .locked
                .then_some((self.ebn0_db + 10.0 * (self.order.bits() as f64).log10()) as f32),
            text,
            decodes: self.syncs,
        }
    }

    fn reset(&mut self) {
        let cfg = self.cfg.clone();
        *self = PskReceiver::with(self.rate, cfg);
    }

    fn params(&self) -> Vec<Param> {
        let c = &self.cfg;
        let order = match c.order {
            Order::Auto => "auto",
            o => o.name(),
        };
        let alpha = if c.alpha == -2.0 {
            "auto".to_string()
        } else if c.alpha == -1.0 {
            "rectangular".to_string()
        } else {
            format!("{:.2}", c.alpha)
        };
        vec![
            Param::choice(
                "order",
                "Modulation",
                order,
                &["auto", "BPSK", "QPSK", "OQPSK", "8PSK"],
            ),
            Param::float("baud", "Symbol rate (0: find it)", c.baud, 0.0, 5e6),
            Param::choice(
                "alpha",
                "Pulse shape",
                &alpha,
                &[
                    "auto",
                    "rectangular",
                    "0.20",
                    "0.25",
                    "0.35",
                    "0.50",
                    "0.80",
                ],
            ),
            Param::float(
                "span_khz",
                "Search span kHz (0: automatic)",
                c.span_hz / 1e3,
                0.0,
                10_000.0,
            ),
            Param::bool("snap", "Snap to standard rates", c.snap),
            Param::choice(
                "diff",
                "Differential",
                ["none", "DPSK", "NRZ-M", "NRZ-S"][c.diff as usize],
                &["none", "DPSK", "NRZ-M", "NRZ-S"],
            ),
            Param::choice(
                "scrambler",
                "Descrambler",
                ["none", "G3RUH", "CCSDS"][c.scr as usize],
                &["none", "G3RUH", "CCSDS"],
            ),
            Param::choice(
                "sync",
                "Sync word (bits or hex)",
                &c.sync,
                &["1ACFFC1D", "7E", ""],
            ),
            Param::bool("invert", "Invert bits", c.invert),
            Param::bool("follow", "Follow the Doppler", c.follow),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\": not valid for {key}"));
        let v = value.trim();
        let mut c = self.cfg.clone();
        let flag = || match v {
            "true" | "1" | "on" => Ok(true),
            "false" | "0" | "off" => Ok(false),
            _ => Err(bad()),
        };
        match key {
            "order" => {
                c.order = match v {
                    "auto" => Order::Auto,
                    "BPSK" => Order::Bpsk,
                    "QPSK" => Order::Qpsk,
                    "OQPSK" => Order::Oqpsk,
                    "8PSK" => Order::Psk8,
                    _ => return Err(bad()),
                }
            }
            "baud" => {
                let b: f64 = v.parse().map_err(|_| bad())?;
                if !(0.0..=5e6).contains(&b) {
                    return Err(bad());
                }
                c.baud = b;
            }
            "alpha" => {
                c.alpha = match v {
                    "auto" => -2.0,
                    "rectangular" => -1.0,
                    _ => v
                        .parse::<f64>()
                        .ok()
                        .filter(|a| (0.0..=1.0).contains(a))
                        .ok_or_else(bad)?,
                }
            }
            "span_khz" => {
                let s: f64 = v.parse().map_err(|_| bad())?;
                if !(0.0..=1e4).contains(&s) {
                    return Err(bad());
                }
                c.span_hz = if s > 0.0 { (s * 1e3).max(100.0) } else { 0.0 };
            }
            "snap" => c.snap = flag()?,
            "diff" => {
                c.diff = match v {
                    "none" => Diff::None,
                    "DPSK" => Diff::Dpsk,
                    "NRZ-M" => Diff::NrzM,
                    "NRZ-S" => Diff::NrzS,
                    _ => return Err(bad()),
                }
            }
            "scrambler" => {
                c.scr = match v {
                    "none" => Scrambler::None,
                    "G3RUH" => Scrambler::G3ruh,
                    "CCSDS" => Scrambler::Ccsds,
                    _ => return Err(bad()),
                }
            }
            "sync" => {
                if !v.is_empty() && parse_bits_or_hex(v).is_empty() || v.len() > 256 {
                    return Err(bad());
                }
                c.sync = v.to_string();
            }
            "invert" => c.invert = flag()?,
            "follow" => c.follow = flag()?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        *self = PskReceiver::with(self.rate, c);
        Ok(())
    }
}

impl Default for PskGenCfg {
    fn default() -> Self {
        PskGenCfg {
            order: Order::Bpsk,
            baud: 1200.0,
            alpha: 0.35,
            diff: Diff::None,
            scr: Scrambler::None,
            snr_db: 20.0,
            cfo_hz: 0.0,
            doppler: 0.0,
            clock_ppm: 0.0,
        }
    }
}

impl PskGen {
    pub fn new(fs: f64, c: PskGenCfg) -> Self {
        let order = if c.order == Order::Auto {
            Order::Bpsk
        } else {
            c.order
        };
        let baud = if c.baud > 0.0 { c.baud } else { 1200.0 };
        let frames = ((3.0 * baud * order.bits() as f64 / 992.0).ceil() as usize).clamp(4, 4000);
        let g = GenSpec {
            order,
            fs: baud * 8.0,
            baud,
            esn0_db: 300.0,
            alpha: c.alpha.min(1.0),
            diff: c.diff,
            scr: c.scr,
            sync: parse_bits_or_hex("1ACFFC1D"),
            payload_bits: 960,
            frames,
            seed: 7,
            ..Default::default()
        };
        let (mut looped, payloads) = generate(&g);
        let p =
            looped.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / looped.len().max(1) as f64;
        let mut amp = 0.25;
        let mut sig = amp * (fs / baud).sqrt() / 10f64.powf(c.snr_db / 20.0) / 2f64.sqrt();
        if sig * 2f64.sqrt() > 0.3 {
            let s = 0.3 / (sig * 2f64.sqrt());
            amp *= s;
            sig *= s;
        }
        let k = if p > 0.0 {
            (amp / p.sqrt()) as f32
        } else {
            1.0
        };
        looped.iter_mut().for_each(|v| *v *= k);
        PskGen {
            fs,
            looped,
            payloads,
            step: g.fs / fs * (1.0 + c.clock_ppm * 1e-6),
            pos: 0.0,
            cfo: c.cfo_hz,
            dopp: c.doppler,
            ph: 0.0,
            time: 0.0,
            sigma: sig as f32,
            rng: rusty_air_sdr_mode_wxsat::util::Rng::new(12345),
        }
    }
}

impl Generator for PskGen {
    fn mode(&self) -> ModeId {
        ModeId(ID)
    }

    fn generate(&mut self, out: &mut [Cf]) {
        let l = self.looped.len();
        for o in out.iter_mut() {
            let k = self.pos as usize;
            let mu = self.pos - k as f64;
            let v4 = [
                self.looped[(k + l - 1) % l],
                self.looped[k % l],
                self.looped[(k + 1) % l],
                self.looped[(k + 2) % l],
            ];
            let mut v = interp_cubic(&v4, mu);
            let f = self.cfo + self.dopp * self.time;
            v *= Cf::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph += 2.0 * PI * f / self.fs;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            *o = v + self.rng.cgauss(self.sigma);
            self.pos += self.step;
            if self.pos >= l as f64 {
                self.pos -= l as f64;
            }
            self.time += 1.0 / self.fs;
            if self.dopp != 0.0 && self.time > 60.0 {
                self.time = -60.0;
            }
        }
    }
}
