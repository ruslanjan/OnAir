// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat (all carriers): one wide capture, every Aero P channel and Inmarsat-C channel in it decoded at once, the results merged
//! into one carrier table, one message list and one aircraft list. Port of `core/src/inmsat` (manager, detector, generator).
//!
//! The C++ groups the carriers into windows of about 160 kHz, cuts them out of the capture with one shared FFT channeliser and runs a
//! full Aero receiver (and an Inmarsat-C receiver) per window, under a CPU budget. Here the Aero band search runs on the whole capture
//! and every carrier gets its own mixer and decimator (the Aero receiver's own design), and an Inmarsat-C decoder is started on each
//! carrier of the width of an Inmarsat-C channel. That costs a mixer per carrier at the full rate, which is cheap at 2.4 Msps.

pub mod synth;

#[cfg(test)]
mod tests;

use crate::aero::AeroCore;
use crate::inmc::InmcCore;
use crate::util::clean;
use rusty_air_sdr_core::{Complex32 as C, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut};

pub const ID: ModeId = ModeId("inmarsat_all_carriers");
pub const RATE: f64 = 2.4e6;
pub const DEFAULT_HZ: f64 = 1545.57e6;
const MAX_INMC: usize = 4;
/// an Inmarsat-C channel is 1.2 to 1.8 kHz wide at 10 dB under its peak; a 600 bit/s Aero carrier is about 0.7 kHz, 10500 bit/s about 10 kHz
const INMC_MIN_WIDTH: f64 = 900.0;
const INMC_MAX_WIDTH: f64 = 4500.0;

struct Tried {
    freq: f64,
    until: f64,
}

pub struct InmsatRx {
    aero: AeroCore,
    inmc: InmcCore,
    rate: f64,
    written: u64,
    next_report: u64,
    last_search: i64,
    pending: Vec<f64>,
    tried: Vec<Tried>,
    level_db: f32,
    buf: Vec<C>,
    center_hz: f64,
}

impl Default for InmsatRx {
    fn default() -> Self {
        Self::new()
    }
}

impl InmsatRx {
    pub fn new() -> InmsatRx {
        let mut aero = AeroCore::new(ID, "inmsat_aero", RATE);
        aero.max_channels = 16;
        InmsatRx {
            aero,
            inmc: InmcCore::new(ID, "inmsat_inmc", RATE),
            rate: RATE,
            written: 0,
            next_report: RATE as u64,
            last_search: 0,
            pending: Vec::new(),
            tried: Vec::new(),
            level_db: -100.0,
            buf: Vec::new(),
            center_hz: DEFAULT_HZ,
        }
    }

    pub fn aero(&self) -> &AeroCore {
        &self.aero
    }
    pub fn inmc(&self) -> &InmcCore {
        &self.inmc
    }

    /// after each band search: Inmarsat-C decoders for the medium carriers, and the bookkeeping between the two decoders
    fn plan(&mut self) {
        let now = self.aero.now();
        let aero_held: Vec<f64> = self
            .aero
            .channel_list()
            .iter()
            .filter(|c| c.2 >= 2)
            .map(|c| c.0)
            .collect();
        // Inmarsat-C channels that never decoded a frame, or went quiet, or sit on a carrier an Aero channel holds
        let mut drop = Vec::new();
        for (no, c) in &self.inmc.chans {
            let never = c.age_sec > 70.0 && c.stats.frames_ok == 0;
            let quiet = c.stats.frames_ok > 0 && c.since_good > 100.0;
            let aero = aero_held
                .iter()
                .any(|&f| (f - c.carrier_hz()).abs() < 3000.0);
            if never || quiet || aero {
                drop.push((*no, c.offset_hz));
            }
        }
        for (no, f) in drop {
            self.inmc.remove_channel(no);
            self.tried.push(Tried {
                freq: f,
                until: now + 300.0,
            });
        }
        self.tried.retain(|t| t.until > now);
        let regions = self.aero.regions.clone();
        let mut pending = Vec::new();
        for r in regions
            .iter()
            .filter(|r| (INMC_MIN_WIDTH..INMC_MAX_WIDTH).contains(&r.width))
        {
            let near = |f: f64, d: f64| (f - r.freq).abs() < d;
            if self
                .inmc
                .chans
                .iter()
                .any(|c| near(c.1.carrier_hz(), 4000.0) || near(c.1.offset_hz, 4000.0))
                || aero_held.iter().any(|&f| near(f, 3000.0))
                || self.tried.iter().any(|t| near(t.freq, 3000.0))
            {
                continue;
            }
            pending.push(r.freq);
            // seen in two searches in a row
            if !self.pending.iter().any(|&p| near(p, 1500.0)) || self.inmc.chans.len() >= MAX_INMC {
                continue;
            }
            self.inmc.add_channel(r.freq);
        }
        self.pending = pending;
        // the carriers an Inmarsat-C decoder holds are not tried as Aero channels
        self.aero.exclude = self
            .inmc
            .chans
            .iter()
            .filter(|c| c.1.state() == 2)
            .map(|c| c.1.carrier_hz())
            .collect();
    }

    fn carriers_table(&self, out: &mut RxOutput) {
        let aero = self.aero.channel_list();
        let mut rows = Vec::new();
        for r in &self.aero.regions {
            let class = if r.width < 1500.0 {
                "narrow"
            } else if r.width < INMC_MAX_WIDTH {
                "medium"
            } else {
                "wide"
            };
            let reach = (r.width / 2.0 + 1500.0).max(3000.0);
            let mut kind = String::new();
            let mut rate = String::new();
            let mut state = 0u8;
            let mut ebn0 = String::new();
            let mut frames = 0u64;
            let mut extra = String::new();
            for a in aero.iter().filter(|a| (a.0 - r.freq).abs() < reach) {
                if a.2 > state {
                    state = a.2;
                    if a.2 >= 2 {
                        kind = "Aero P".into();
                    }
                    rate = if a.1 > 0 {
                        a.1.to_string()
                    } else {
                        String::new()
                    };
                    ebn0 = format!("{:.1}", a.3);
                    frames = a.4;
                }
            }
            for (_, c) in self
                .inmc
                .chans
                .iter()
                .filter(|c| (c.1.carrier_hz() - r.freq).abs() < reach)
            {
                if c.state() > state || (c.state() == 2 && kind.is_empty()) {
                    state = c.state().max(state);
                    if c.state() >= 2 {
                        kind = "Inmarsat-C".into();
                    }
                    rate = "1200".into();
                    ebn0 = c.ebn0_db().map(|v| format!("{v:.1}")).unwrap_or_default();
                    frames = c.stats.frames_ok;
                    if c.parser.ncs.valid {
                        extra = format!(
                            "{}, {}",
                            crate::inmc::pkt::sat_name(c.parser.ncs.sat),
                            crate::inmc::pkt::les_name(c.parser.ncs.sat, c.parser.ncs.les_id)
                        );
                    }
                }
            }
            if rate.is_empty() && class == "narrow" {
                rate = "600?".into();
            } else if rate.is_empty() && class == "wide" && (6000.0..=16000.0).contains(&r.width) {
                rate = "10500?".into();
            }
            rows.push(vec![
                format!("{:.4}", (self.center_hz + r.freq) / 1e6),
                format!("{:+.3}", r.freq / 1000.0),
                format!("{:.1}", r.width / 1000.0),
                format!("{:.1}", r.peak_db),
                class.into(),
                kind,
                rate,
                ["seen", "locked", "frame sync", "data"][state as usize].into(),
                ebn0,
                frames.to_string(),
                extra,
            ]);
        }
        out.tables.push(TableOut {
            key: "inmsat_carriers".into(),
            title: "Inmarsat carriers".into(),
            columns: [
                "MHz",
                "offset kHz",
                "width kHz",
                "SNR dB",
                "class",
                "type",
                "bit/s",
                "state",
                "Eb/N0 dB",
                "frames",
                "region / station",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
    }
}

impl Receiver for InmsatRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[C], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            // pieces end at the report boundaries and the band-search boundaries, so that the decoders start at the same sample
            // whatever the block size
            let mut m = ((self.next_report - self.written) as usize).min(iq.len() - i);
            m = m.min(16384);
            self.buf.clear();
            self.buf.extend(iq[i..i + m].iter().map(|&x| clean(x)));
            if m > 0 {
                let p = self.buf.iter().map(|x| x.norm_sqr() as f64).sum::<f64>() / m as f64;
                self.level_db = 0.99 * self.level_db + 0.01 * (10.0 * p.max(1e-12).log10()) as f32;
            }
            let buf = std::mem::take(&mut self.buf);
            // the Aero core cuts its own input at its search boundaries; the plan runs right after a search, before the Inmarsat-C
            // decoders see the samples after it
            let mut k = 0;
            while k < buf.len() {
                let before = self.aero.searches();
                let step = self.aero.samples_to_boundary().min(buf.len() - k);
                self.aero.process(&buf[k..k + step], out);
                self.inmc.process(&buf[k..k + step], out);
                k += step;
                if self.aero.searches() != before && self.aero.searches() != self.last_search {
                    self.last_search = self.aero.searches();
                    self.plan();
                }
            }
            self.buf = buf;
            self.written += m as u64;
            i += m;
            if self.written >= self.next_report {
                self.next_report += self.rate as u64;
                self.carriers_table(out);
                self.aero.tables(out);
                self.inmc.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let snr = match (self.aero.best_ebn0(), self.inmc.best_ebn0()) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, b) => a.or(b),
        };
        RxStatus {
            locked: self.aero.locked() || self.inmc.locked(),
            level_db: self.level_db,
            snr_db: snr,
            text: format!(
                "{} carriers; Aero: {}; Inmarsat-C: {} channels, {} messages",
                self.aero.regions.len(),
                self.aero.status_text(),
                self.inmc.chans.len(),
                self.inmc.decodes
            ),
            decodes: self.aero.decodes + self.inmc.decodes,
        }
    }

    fn reset(&mut self) {
        self.aero.reset_signal();
        let nos: Vec<u32> = self.inmc.chans.iter().map(|c| c.0).collect();
        for n in nos {
            self.inmc.remove_channel(n);
        }
        self.pending.clear();
        self.tried.clear();
        self.aero.exclude.clear();
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        if c.is_finite() && c > 0.0 {
            self.center_hz = c;
        }
        self.aero.dc_hz = (offset.is_finite() && offset.abs() < 0.45 * RATE).then_some(-offset);
    }
}
