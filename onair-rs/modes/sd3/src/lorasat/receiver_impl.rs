// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRa satellites (port of core/src/lorasat): LoRa frames from (and to) satellites on 137 - 440 MHz and 868 / 915 MHz. The LoRa
// physical layer of the mesh crate with what a satellite adds: a Doppler shift of up to +-10 kHz at 436 MHz and +-20 kHz at 868
// MHz, so the channel filter is widened by the largest shift of a pass, every spreading factor (and both common sync words) is
// searched unless a preset says otherwise, and each good frame gives a point of the pass's Doppler curve.
//
// The presets are public knowledge only, written from what the operators and the community ground-station networks publish
// (TinyGS, SatNOGS DB). NOTHING HERE WAS CHECKED AGAINST A REAL SIGNAL: every entry carries how sure we are.

use super::*;

impl Receiver for LoraSatReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let clean: Vec<Complex32> = iq
            .iter()
            .map(|&x| {
                if x.re.is_finite() && x.im.is_finite() && x.norm_sqr() < 1e30 {
                    x
                } else {
                    Complex32::default()
                }
            })
            .collect();
        let p: f64 = clean.iter().map(|x| x.norm_sqr() as f64).sum::<f64>() / clean.len() as f64;
        self.level = (10.0 * (p + 1e-20).log10()) as f32;
        for ci in 0..self.chans.len() {
            let c = &mut self.chans[ci];
            c.scratch.clear();
            c.ch.process(&clean, &mut c.scratch);
            let fs = c.ch.out_rate();
            let new = c.scratch.at(0).to_vec();
            let n0 = c.n;
            c.n += new.len() as i64;
            for hi in 0..self.chans[ci].hyps.len() {
                let h = &mut self.chans[ci].hyps[hi];
                if h.rate == 0.0 {
                    h.buf.append(&new);
                } else {
                    let ramped: Vec<Complex32> = new
                        .iter()
                        .enumerate()
                        .map(|(k, &v)| {
                            let dt = (n0 + k as i64 - h.nref) as f64 / fs;
                            let ph = -std::f64::consts::PI * h.rate * dt * dt;
                            v * Complex32::from_polar(
                                1.0,
                                ph.rem_euclid(std::f64::consts::TAU) as f32,
                            )
                        })
                        .collect();
                    h.buf.append(&ramped);
                }
                let mut keep = h.buf.end();
                for di in 0..h.decs.len() {
                    let h = &mut self.chans[ci].hyps[hi];
                    self.frames.clear();
                    h.decs[di].process(&h.buf, &mut self.frames);
                    keep = keep.min(h.decs[di].oldest_needed());
                    let sf = h.decs[di].params().sf;
                    let (rate, nref) = (h.rate, h.nref);
                    let frames = std::mem::take(&mut self.frames);
                    for f in &frames {
                        // the ramp took rate * dt out of the carrier at the frame's start
                        let mut f2 = f.clone();
                        f2.cfo_hz += rate * (f.start_sample - nref as f64) / fs;
                        self.on_frame(ci, &f2, sf, rate, out);
                    }
                    self.frames = frames;
                }
                let h = &mut self.chans[ci].hyps[hi];
                h.buf.trim(keep);
                // start the ramp again while no frame is being received, before it runs out of the filter
                let n_now = n0 + new.len() as i64;
                let dt = (n_now - h.nref) as f64 / fs;
                if h.rate != 0.0 && (h.rate * dt).abs() > 2e3 && !h.decs.iter().any(|d| d.busy()) {
                    h.nref = n_now;
                }
            }
        }
        self.n_proc += iq.len() as i64;
        if self.dirty_table {
            self.dirty_table = false;
            out.tables.push(TableOut {
                key: "doppler".into(),
                title: "Doppler curve of the pass (one point per good frame)".into(),
                columns: ["time s", "Doppler Hz", "SF", "SNR dB"]
                    .iter()
                    .map(|s| s.to_string())
                    .collect(),
                rows: self
                    .doppler
                    .iter()
                    .rev()
                    .take(100)
                    .map(|p| {
                        vec![
                            format!("{:.2}", p.t),
                            format!("{:+.0}", p.hz),
                            p.sf.to_string(),
                            format!("{:.1}", p.snr),
                        ]
                    })
                    .collect(),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let heard = self.ok > 0 && self.now() - self.last_good < 8.0;
        let mut text = if heard {
            format!("{} frames, Doppler {:+.0} Hz", self.ok, self.last_cfo)
        } else {
            "listening".into()
        };
        if self.bad > 0 {
            text += &format!(", {} CRC failed", self.bad);
        }
        text += &format!(" - {}", self.plan);
        if let Some(p) = self.preset {
            text += &format!(
                " (preset {}{})",
                PRESETS[p].conf.name(),
                if PRESETS[p].uplink_only {
                    ", uplink: ground devices"
                } else {
                    ""
                }
            );
        }
        RxStatus {
            locked: heard,
            level_db: self.level,
            snr_db: heard.then_some(self.last_snr as f32),
            text,
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.n_proc = 0;
        self.last_good = -1e9;
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "follow_dial",
                "Use the preset of the tuned frequency",
                self.cfg.follow_dial,
            ),
            Param::choice(
                "sf",
                "Spreading factor",
                &self.cfg.sf.map(|s| s.to_string()).unwrap_or("auto".into()),
                &["auto", "7", "8", "9", "10", "11", "12"],
            ),
            Param::choice(
                "bw",
                "Bandwidth kHz",
                self.cfg.bw.map(bw_name).unwrap_or("auto"),
                &["auto", "41.7", "62.5", "125", "250", "500"],
            ),
            Param::choice(
                "sync",
                "Sync word",
                &self
                    .cfg
                    .sync
                    .map(|s| format!("0x{s:02X}"))
                    .unwrap_or("auto".into()),
                &["auto", "0x12", "0x34"],
            ),
            Param::int(
                "preamble",
                "Preamble symbols",
                self.cfg.preamble as i64,
                6,
                65,
            ),
            Param::float(
                "doppler_max",
                "Largest Doppler shift Hz (0: from the frequency)",
                self.cfg.doppler_max,
                0.0,
                60e3,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\": not valid for {key}"));
        let mut c = self.cfg.clone();
        match key {
            "follow_dial" => c.follow_dial = value.parse().map_err(|_| bad())?,
            "sf" => {
                c.sf = if value == "auto" {
                    None
                } else {
                    Some(
                        value
                            .parse::<u32>()
                            .ok()
                            .filter(|s| (5..=12).contains(s))
                            .ok_or_else(bad)?,
                    )
                }
            }
            "bw" => {
                c.bw = if value == "auto" {
                    None
                } else {
                    Some(bw_of(value).ok_or_else(bad)?)
                }
            }
            "sync" => {
                c.sync = match value {
                    "auto" => None,
                    v => Some(
                        u8::from_str_radix(v.trim_start_matches("0x"), 16).map_err(|_| bad())?,
                    ),
                }
            }
            "preamble" => {
                c.preamble = value
                    .parse::<u32>()
                    .ok()
                    .filter(|p| (6..=65).contains(p))
                    .ok_or_else(bad)?
            }
            "doppler_max" => {
                c.doppler_max = value
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite() && (0.0..=60e3).contains(v))
                    .ok_or_else(bad)?
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        if c != self.cfg {
            self.cfg = c;
            self.rebuild();
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 && (f - self.dial_hz).abs() > 1.0 {
            self.dial_hz = f;
            self.rebuild();
        }
    }
}

impl Pass {
    pub fn doppler(&self, t: f64) -> f64 {
        let a = self.closest_km * 1e3 / self.speed;
        let d = t - self.tca;
        self.carrier_mhz * 1e6 * (self.speed / C) * (-d) / (d * d + a * a).sqrt()
    }
    pub fn rate(&self, t: f64) -> f64 {
        let a = self.closest_km * 1e3 / self.speed;
        let d = t - self.tca;
        let u = d * d + a * a;
        -self.carrier_mhz * 1e6 * (self.speed / C) * a * a / (u * u.sqrt())
    }
}

impl Default for LoraSatGenCfg {
    fn default() -> Self {
        LoraSatGenCfg {
            sf: 11,
            bw_hz: 125e3,
            sync: 0x12,
            snr_db: 5.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            period: 3.0,
            pass: Pass {
                carrier_mhz: 436.8,
                speed: 7560.0,
                closest_km: 600.0,
                tca: 300.0,
            },
            pass_start: 200.0,
            rate_on: true,
            seed: 1,
        }
    }
}

impl LoraSatGen {
    pub fn new(rate: f64, c: LoraSatGenCfg) -> Self {
        let amp = 0.3f32;
        // SNR in the LoRa bandwidth: noise power in rate = n0 * rate, in bw = n0 * bw
        let n_bw = (amp * amp) as f64 / 10f64.powf(c.snr_db / 10.0);
        let sigma = (n_bw * rate / c.bw_hz / 2.0).sqrt() as f32;
        LoraSatGen {
            rate,
            pos: 0,
            next_t: 0.1,
            n: 0,
            active: Vec::new(),
            rng: Rng::new(c.seed),
            sigma,
            amp,
            tmp: Vec::new(),
            c,
        }
    }

    pub(super) fn schedule(&mut self, until: f64) {
        while self.next_t <= until {
            let t = self.next_t;
            self.next_t += self.c.period;
            let p = Params {
                sf: self.c.sf,
                bw_hz: self.c.bw_hz,
                cr: 8,
                preamble: 8,
                sync_word: self.c.sync,
                more_sync: Vec::new(),
                ldro: auto_ldro(self.c.sf, self.c.bw_hz),
                crc: true,
                implicit_len: None,
            };
            let msg = format!("SAT-BCN #{:04} bat=3.{:02}V", self.n, 60 + self.n % 20);
            self.n += 1;
            let tp = self.c.pass_start + t;
            let dop = self.c.pass.doppler(tp);
            let frame = TxFrame {
                data: encode(&p, msg.as_bytes()),
                p,
                start_sec: t,
                freq_hz: self.c.cfo_hz + dop,
                sro_ppm: self.c.sro_ppm - 1e6 * dop / (self.c.pass.carrier_mhz * 1e6),
                amp: self.amp,
                phase0: self.rng.uniform(),
            };
            let rate = if self.c.rate_on {
                self.c.pass.rate(tp)
            } else {
                0.0
            };
            self.active.push((frame, rate));
        }
    }
}

impl Generator for LoraSatGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let t0 = self.pos as f64 / self.rate;
        let t1 = (self.pos + out.len() as u64) as f64 / self.rate;
        self.schedule(t1);
        for o in out.iter_mut() {
            *o = self.rng.cgauss(self.sigma);
        }
        self.tmp.resize(out.len(), Complex32::default());
        for (f, drift) in &self.active {
            if f.start_sec > t1 || f.end_sec() < t0 {
                continue;
            }
            self.tmp.fill(Complex32::default());
            f.render(&mut self.tmp, t0, self.rate);
            for (k, (o, v)) in out.iter_mut().zip(&self.tmp).enumerate() {
                let dt = t0 + k as f64 / self.rate - f.start_sec;
                // the Doppler rate: a frequency ramp through the frame
                let ph = std::f64::consts::PI * drift * dt * dt;
                *o += *v * Complex32::from_polar(1.0, ph as f32);
            }
        }
        self.active.retain(|(f, _)| f.end_sec() >= t1);
        self.pos += out.len() as u64;
    }
}
