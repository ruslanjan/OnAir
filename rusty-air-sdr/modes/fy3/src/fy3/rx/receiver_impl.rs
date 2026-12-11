// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FY-3 AHRPT and MPT receiver (port of core/src/fy3/fy3_rx.cpp). The channel coding and the
// instrument frame layouts follow SatDump's fengyun3 plug-in (GPL-3.0-or-later); see THIRD_PARTY.md.
//
// Chain: the symbol rate measured when it is not set (the line at the symbol rate in the spectrum of
// the signal's power), the QPSK demodulator (crate::demod), two independent K = 7 Viterbi decoders
// whose pair alignment and polarity are found from the path metrics, the differential decoder, the
// sync word under the eight arrangements of the rails (all eight keep watching, so a quarter-turn
// slip of the carrier costs a few frames), Reed-Solomon, virtual channels, instruments, pictures.

use super::*;

impl Receiver for Fy3Receiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !self.rate_fits() {
            self.n_in += iq.len() as u64;
            return;
        }
        let mut syms = Vec::new();
        let step = self.sec(SUP_SEC).clamp(1, 1 << 16) as usize;
        let mut at = 0;
        while at < iq.len() {
            // up to the next supervision point, so the result does not depend on the block size
            let to_sup = (self.next_sup.saturating_sub(self.n_in) as usize).max(1);
            let k = to_sup.min(iq.len() - at);
            let n0 = self.n_in;
            // the rate meter may finish inside the chunk: the rest goes to the demodulator
            if self.meter.is_some() {
                let mut used = 0;
                if let Some(m) = &mut self.meter {
                    for &x in &iq[at..at + k] {
                        used += 1;
                        if m.push(crate::util::finite(x)) {
                            break;
                        }
                    }
                }
                self.n_in = n0 + used as u64;
                if self.meter.as_ref().is_some_and(|m| m.blocks >= RATE_BLOCKS) {
                    self.rate_done();
                }
                at += used;
            } else {
                self.feed_block(&iq[at..at + k], &mut syms);
                self.n_in = n0 + k as u64;
                at += k;
            }
            if self.n_in >= self.next_sup {
                self.next_sup = self.n_in + step as u64;
                self.supervise();
            }
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + self.sec(PUB_SEC).max(1);
                self.publish(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let name = if self.product == 1 {
            "FY-3 MPT"
        } else {
            "FY-3 AHRPT"
        };
        let sat = self.satellite().unwrap_or("FY-3");
        let text = match self.state() {
            3 => format!(
                "{sat} {}: {} rows, {} frames ({} failed)",
                if self.product == 1 { "MPT" } else { "AHRPT" },
                self.lines,
                self.frames_ok,
                self.frames_bad
            ),
            2 => format!("{name}: frame sync, frames failing"),
            1 => format!(
                "{name}: carrier, {}",
                if self.rail_locked {
                    "code locked, no frame sync"
                } else {
                    "no code lock"
                }
            ),
            _ => format!("searching ({name}): {}", self.why_not()),
        };
        RxStatus {
            locked: self.frame_lock,
            level_db: 20.0 * self.dem.agc.max(1e-6).log10(),
            snr_db: self.dem.acquired.then(|| self.dem.snr_db()),
            text,
            decodes: self.frames_ok,
        }
    }
    fn reset(&mut self) {
        self.n_in = 0;
        self.next_pub = 0;
        self.next_sup = 0;
        self.last_good = None;
        self.auto_idx = 0;
        self.streams.clear();
        self.restart();
    }
    fn params(&self) -> Vec<Param> {
        let ps = presets(self.product);
        let mut opts = vec!["Automatic".to_string()];
        opts.extend(ps.iter().map(|p| p.label.to_string()));
        let refs: Vec<&str> = opts.iter().map(|s| s.as_str()).collect();
        let mut views = vec!["colour".to_string()];
        let maxch = self
            .imgs
            .values()
            .map(|i| i.pic.channels)
            .max()
            .unwrap_or(10)
            .max(10);
        views.extend((1..=maxch).map(|c| c.to_string()));
        let vrefs: Vec<&str> = views.iter().map(|s| s.as_str()).collect();
        let view = if views.contains(&self.view) {
            self.view.clone()
        } else {
            "colour".into()
        };
        vec![
            Param::choice(
                "satellite",
                "Satellite",
                &opts[self.preset.min(ps.len())],
                &refs,
            ),
            Param::float(
                "symbol_rate",
                "Symbol rate (Hz, 0: the preset's or measured)",
                self.rs_user,
                0.0,
                100e6,
            ),
            Param::choice("view", "Picture view (colour or a channel)", &view, &vrefs),
            Param::bool("clear", "New pictures", false),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "satellite" => {
                let ps = presets(self.product);
                let i = if value == "Automatic" {
                    0
                } else {
                    ps.iter()
                        .position(|p| p.label == value)
                        .map(|i| i + 1)
                        .ok_or_else(|| Error::Format(format!("unknown satellite \"{value}\"")))?
                };
                if i != self.preset {
                    self.preset = i;
                    self.auto_idx = 0;
                    self.restart();
                }
                Ok(())
            }
            "symbol_rate" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !v.is_finite() || !(0.0..=100e6).contains(&v) {
                    return Err(Error::Format(format!("{v}: 0 .. 100e6")));
                }
                if v != self.rs_user {
                    self.rs_user = v;
                    self.restart();
                }
                Ok(())
            }
            "view" => {
                let ok = value == "colour"
                    || value.parse::<usize>().is_ok_and(|c| (1..=32).contains(&c));
                if !ok {
                    return Err(Error::Format(format!(
                        "\"{value}\": colour or a channel number"
                    )));
                }
                self.view = value.into();
                for i in self.imgs.values_mut() {
                    i.pic.dirty = true;
                }
                Ok(())
            }
            "clear" => {
                if crate::util::parse_bool(value)? {
                    self.imgs.clear();
                    self.lines = 0;
                    for s in self.streams.values_mut() {
                        s.mersi = None;
                        s.sync = None;
                    }
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
