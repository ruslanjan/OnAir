// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DvbCore {
    pub fn new(mode: ModeId) -> Self {
        let fs = native_rate(8.0);
        DvbCore {
            mode,
            standard: 0,
            bw: 0,
            lp: false,
            plp: -1,
            rs: None,
            rbuf: Vec::new(),
            t: DvbtDemod::new(fs),
            t2: T2Demod::new(fs),
            fe: TvFrontEnd::new(mode),
            out: Vec::new(),
            which: None,
            level: -120.0,
            announced: String::new(),
            clean: Vec::new(),
            unlocked_for: 0.0,
            own_decodes: 0,
            probe: BandMeter::default(),
            narrow: None,
            narrow_vote: (None, 0),
            probe_since: 0.0,
            narrow_seen: 0.0,
            band_known: false,
            dc: Complex32::new(0.0, 0.0),
        }
    }

    pub(super) fn bw_mhz(&self) -> f64 {
        [8.0, 7.0, 6.0][self.bw.min(2)]
    }

    /// Change the channel bandwidth (0 8 MHz, 1 7 MHz, 2 6 MHz).
    pub fn set_bandwidth(&mut self, bw: usize) {
        self.bw = bw.min(2);
        let fs = native_rate(self.bw_mhz());
        self.rs = if self.bw == 0 {
            None
        } else {
            Some(Resampler::with_passband(RATE, fs, 0.95))
        };
        self.t = DvbtDemod::new(fs);
        self.t.set_low_priority(self.lp);
        self.t2 = T2Demod::new(fs);
        self.t2.set_plp((self.plp >= 0).then_some(self.plp as u32));
        self.t.set_narrow(self.narrow.is_some());
        self.t2.set_narrow(self.narrow);
        self.which = None;
    }

    pub fn bandwidth(&self) -> usize {
        self.bw
    }

    pub fn reset(&mut self) {
        let bw = self.bw;
        self.set_bandwidth(bw);
        self.fe.reset();
        self.out.clear();
        self.announced.clear();
        self.unlocked_for = 0.0;
        self.probe.reset();
        self.probe_since = 0.0;
        self.narrow_vote = (None, 0);
    }

    /// True while a standard is locked (its signalling decodes).
    pub fn locked(&self) -> bool {
        self.t.locked() || self.t2_found()
    }

    /// DVB-T2 found: L1 decoded, or on a partial band three P1s in a row.
    pub(super) fn t2_found(&self) -> bool {
        self.t2.locked() || self.t2.narrow_found()
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.clean.clear();
        self.clean.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e12 && v.im.abs() < 1e12 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        let db = level_db(&self.clean);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        self.watch_band();
        self.block_dc();
        let mut x = std::mem::take(&mut self.clean);
        if let Some(rs) = self.rs.as_mut() {
            rs.process(&x, &mut self.rbuf);
            std::mem::swap(&mut x, &mut self.rbuf);
        }
        let run_t2 = self.standard != 2 && self.which != Some(false);
        let run_t = self.standard != 1 && self.which != Some(true);
        if run_t2 {
            self.t2.feed(&x, &mut self.out);
        }
        if run_t {
            self.t.feed(&x, &mut self.out);
        }
        self.clean = x;
        // follow the one that locked; both again when it is lost
        if self.which.is_none() {
            if self.t2_found() {
                self.which = Some(true);
                self.t.reset();
            } else if self.t.locked() {
                self.which = Some(false);
                self.t2.reset();
            }
        } else if !self.locked() {
            self.which = None;
        }
        if self.locked() {
            self.unlocked_for = 0.0;
        } else {
            self.unlocked_for += iq.len() as f64 / RATE;
        }
        for o in self.out.drain(..) {
            match o {
                FecOut::Packet(p) => self.fe.push_packet(&p),
                FecOut::Loss => self.fe.mark_loss(),
            }
        }
        let d = self.describe();
        if self.band_known && self.ready_to_announce() && !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            out.decodes.push(self.signal_decode(&d));
            self.own_decodes += 1;
        }
        self.fe.advance(iq.len() as f64 / RATE);
        self.fe.output(out);
    }

    /// One line on the signal's parameters (empty until a standard is locked).
    pub fn describe(&self) -> String {
        if self.narrow.is_some() && self.t2_found() && !self.t2.locked() {
            return self.describe_p1();
        }
        if self.which == Some(true) || (self.which.is_none() && self.t2.locked()) {
            let s = self.t2.status();
            let mut d = format!("DVB-T2 {}", s.fft_name);
            if let Some(p) = &s.pre {
                d += &format!(
                    " GI {} PP{}{}",
                    t2_guard_name(p.guard_interval as u8),
                    p.pilot_pattern + 1,
                    if p.bwt_ext != 0 { " ext" } else { "" }
                );
            }
            if let Some(f) = s.plp {
                d += &format!(
                    ", PLP {} {} {}{}{}",
                    s.plp_id.unwrap_or(0),
                    t2_mod_name(f.modulation),
                    t2_rate_name(f.rate),
                    if f.rotation { " rotated" } else { "" },
                    if f.short { " 16K" } else { "" }
                );
            }
            return d;
        }
        if self.which == Some(false) || self.t.locked() {
            let s = self.t.status();
            if let Some(p) = s.params {
                // on a partial band the cell id is one of the few things there is to tell
                return match s.cell_id.filter(|_| self.narrow.is_some()) {
                    Some(c) => format!("{}, cell id {c}", dvbt_name(&p)),
                    None => dvbt_name(&p),
                };
            }
        }
        String::new()
    }

    pub(super) fn signal_decode(&self, d: &str) -> Decode {
        let mut dec =
            Decode::new(self.mode, format!("Signal: {d}")).field("bandwidth_mhz", self.bw_mhz());
        dec = self.narrow_fields(dec);
        if self.which == Some(true) {
            let s = self.t2.status();
            dec = dec.field("standard", "DVB-T2").field("fft", s.fft_name);
            if let Some(p) = &s.pre {
                dec = dec
                    .field("guard", t2_guard_name(p.guard_interval as u8))
                    .field("pilot_pattern", format!("PP{}", p.pilot_pattern + 1))
                    .field("cell_id", p.cell_id)
                    .field("network_id", p.network_id)
                    .field("t2_system_id", p.system_id);
            }
            if let Some(post) = &s.post {
                dec = dec.field("plps", post.num_plp);
            }
        } else {
            let s = self.t.status();
            dec = dec.field("standard", "DVB-T");
            if let Some(p) = s.params {
                dec = dec
                    .field("fft", mode_name(p.mode))
                    .field("guard", guard_name(p.guard))
                    .field("modulation", mod_name(p.modulation))
                    .field("code_rate", rate_name(p.cr_hp));
            }
            if let Some(c) = s.cell_id {
                dec = dec.field("cell_id", c);
            }
        }
        dec
    }

    pub fn status(&self) -> RxStatus {
        let fe = self.fe.status();
        let mut text = String::new();
        let (locked_sig, snr) = if self.which == Some(true)
            || (self.which.is_none() && self.t2.level_hint() > self.t.status().level)
        {
            let s = self.t2.status();
            match s.level {
                0 => text += "searching for DVB-T2 / DVB-T",
                1 => {
                    text += &format!(
                        "DVB-T2 P1 found{}",
                        if s.note.is_empty() {
                            String::new()
                        } else {
                            format!(" ({})", s.note)
                        }
                    )
                }
                _ => {
                    text += &format!(
                        "{} | LDPC {}/{} blocks",
                        self.describe(),
                        s.blocks_ok,
                        s.blocks_ok + s.blocks_failed
                    )
                }
            }
            (s.level >= 3, (s.level >= 2).then_some(s.snr_db))
        } else {
            let s = self.t.status();
            match s.level {
                0 => {
                    text += if self.standard == 1 {
                        "searching for DVB-T2"
                    } else {
                        "searching for DVB-T2 / DVB-T"
                    }
                }
                1 => text += "DVB-T: guard interval found, reading TPS",
                _ => {
                    text += &format!(
                        "{} | RS {} ok, {} failed",
                        self.describe(),
                        s.packets,
                        s.rs_failed
                    );
                }
            }
            (s.level >= 3, (s.level >= 2).then_some(s.snr_db))
        };
        if locked_sig {
            text += " | ";
            text += &fe.text;
        }
        if self.narrow.is_some() {
            text = self.narrow_status(&text);
        }
        RxStatus {
            locked: locked_sig && fe.locked,
            level_db: self.level,
            snr_db: snr,
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    pub fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::choice("standard", "Standard", STANDARDS[self.standard], &STANDARDS),
            Param::choice(
                "bandwidth",
                "Channel bandwidth",
                BANDWIDTHS[self.bw],
                &BANDWIDTHS,
            ),
            Param::int("plp", "DVB-T2 PLP id (-1: the first)", self.plp, -1, 255),
            Param::bool(
                "low_priority",
                "DVB-T hierarchical: low-priority stream",
                self.lp,
            ),
        ];
        v.extend(self.fe.params());
        v
    }

    pub fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        match key {
            "standard" => {
                self.standard = STANDARDS
                    .iter()
                    .position(|s| *s == v)
                    .ok_or_else(|| Error::Format(format!("\"{v}\": not a standard")))?;
                self.reset();
            }
            "bandwidth" => {
                let b = BANDWIDTHS
                    .iter()
                    .position(|s| *s == v)
                    .ok_or_else(|| Error::Format(format!("\"{v}\": not a bandwidth")))?;
                self.set_bandwidth(b);
                self.fe.reset();
            }
            "plp" => {
                let n: i64 = v
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{v}\": not a PLP id")))?;
                if !(-1..=255).contains(&n) {
                    return Err(Error::Format(format!("\"{v}\": PLP id out of range")));
                }
                self.plp = n;
                self.t2.set_plp((n >= 0).then_some(n as u32));
            }
            "low_priority" => {
                self.lp = match v {
                    "true" => true,
                    "false" => false,
                    _ => return Err(Error::Format(format!("\"{v}\": not true / false"))),
                };
                self.t.set_low_priority(self.lp);
            }
            _ => return self.fe.set_param(key, value),
        }
        Ok(())
    }
}

impl Receiver for TvAutoReceiver {
    fn mode(&self) -> ModeId {
        TV_AUTO
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.meter.push(iq);
        self.core.process(iq, out);
        if self.core.locked() {
            self.since = 0.0;
            self.plan = Some(Vec::new());
            self.reported = false;
            return;
        }
        self.since += iq.len() as f64 / RATE;
        if self.since < MEASURE_SECONDS {
            return;
        }
        self.measured = self.meter.occupied(RATE);
        let guess = self.measured.and_then(Self::guess_bw);
        if self.plan.is_none() {
            // the spectrum's bandwidth first, then the others
            let cur = self.core.bandwidth();
            let mut plan: Vec<usize> = match guess {
                Some(g) => [g, 0, 1, 2].into_iter().filter(|&b| b != cur).collect(),
                None => Vec::new(),
            };
            plan.dedup();
            if let Some(g) = guess
                && g != cur
            {
                plan.remove(0);
                self.core.set_bandwidth(g);
                self.since = MEASURE_SECONDS;
            }
            self.plan = Some(plan);
            return;
        }
        // a partial band needs longer: the band is measured first, and a P1 is believed after three frames
        let try_for = if self.core.narrow().is_some() {
            2.0 * TRY_SECONDS
        } else {
            TRY_SECONDS
        };
        if self.since < try_for {
            return;
        }
        self.since = MEASURE_SECONDS;
        let narrow = self.core.narrow().is_some();
        let cur = self.core.bandwidth();
        let next = match (&mut self.plan, guess) {
            (Some(p), Some(_)) if !p.is_empty() => Some(p.remove(0)),
            (Some(p), None) if narrow => {
                // a partial band tells nothing of the channel width: try the others once
                if !self.narrow_plan {
                    self.narrow_plan = true;
                    *p = [0, 1, 2].into_iter().filter(|&b| b != cur).collect();
                }
                (!p.is_empty()).then(|| p.remove(0))
            }
            _ => None,
        };
        match next {
            Some(b) => self.core.set_bandwidth(b),
            None => self.report(out),
        }
    }

    fn status(&self) -> RxStatus {
        let mut s = self.core.status();
        if !self.core.locked() {
            if let Some(b) = self.measured {
                s.text += &format!(" | occupied bandwidth {:.2} MHz", b / 1e6);
            }
            if self.reported {
                s.text = format!(
                    "not recognised (DVB-T / DVB-T2 not found){}",
                    self.measured.map_or(String::new(), |b| format!(
                        ", occupied bandwidth {:.2} MHz",
                        b / 1e6
                    ))
                );
            }
        }
        s
    }

    fn reset(&mut self) {
        self.core.reset();
        self.meter.reset();
        self.measured = None;
        self.plan = None;
        self.reported = false;
        self.narrow_plan = false;
        self.since = 0.0;
    }

    fn params(&self) -> Vec<Param> {
        self.core.params()
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        self.core.set_param(key, value)
    }
}
