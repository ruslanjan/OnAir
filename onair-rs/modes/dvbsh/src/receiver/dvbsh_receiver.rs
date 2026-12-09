// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl DvbshReceiver {
    pub fn new() -> Self {
        let mut r = DvbshReceiver {
            fixed_bw: 0,
            bw_idx: 0,
            lp: false,
            waveform: 0,
            use_tdm: false,
            gold: 0,
            tdm_rate: 0.0,
            offset: 0.0,
            mixer: None,
            rs: None,
            ofdm: OfdmReceiver::new(sample_rate(5.0)),
            tdm: TdmReceiver::new(RATE, 5.0),
            fe: TvFrontEnd::new(ID),
            ev: Vec::new(),
            clean: Vec::new(),
            rbuf: Vec::new(),
            search_secs: 0.0,
            phase_tries: 0,
            level: -120.0,
            announced: String::new(),
            own_decodes: 0,
            table_secs: 0.0,
        };
        r.setup();
        r
    }

    pub(super) fn bw(&self) -> f64 {
        if self.fixed_bw > 0 {
            WIDTHS[self.fixed_bw - 1]
        } else {
            WIDTHS[self.bw_idx]
        }
    }

    pub(super) fn setup(&mut self) {
        let bw = self.bw();
        let fs = sample_rate(bw);
        self.rs = if (fs - RATE).abs() < 1.0 {
            None
        } else {
            Some(Resampler::with_passband(RATE, fs, 0.95))
        };
        self.ofdm = OfdmReceiver::new(fs);
        self.ofdm.set_low_priority(self.lp);
        if self.waveform != 0 {
            self.use_tdm = self.waveform == 2;
        }
        self.tdm = TdmReceiver::new(RATE, bw);
        self.tdm.set_gold_code(self.gold);
        if self.tdm_rate > 0.0 {
            self.tdm.set_symbol_rate(self.tdm_rate);
        }
        self.search_secs = 0.0;
    }

    /// Automatic: every width as OFDM first, then every width as TDM, then OFDM again.
    pub(super) fn next_try(&mut self) {
        self.search_secs = 0.0;
        if self.waveform == 0 {
            self.phase_tries += 1;
            if self.phase_tries >= if self.fixed_bw > 0 { 1 } else { WIDTHS.len() } {
                self.phase_tries = 0;
                self.use_tdm = !self.use_tdm;
            }
        }
        if self.fixed_bw == 0 {
            self.bw_idx = (self.bw_idx + 1) % WIDTHS.len();
        }
        self.setup();
    }

    pub(super) fn locked(&self) -> bool {
        if self.use_tdm {
            self.tdm.status().level >= 3
        } else {
            self.ofdm.status().level >= 2
        }
    }

    /// One line on the signal (empty until locked).
    pub fn describe(&self) -> String {
        if self.use_tdm {
            let s = self.tdm.status();
            match (s.level >= 3, s.modulation, s.sf) {
                (true, Some(m), Some(sf)) => format!(
                    "DVB-SH TDM {} {:.4} Msym/s rate {}, {} CU frames",
                    tdm_mod_name(m),
                    s.nominal_rate / 1e6,
                    rate_name(sf.pat),
                    sf.frame_width_cu
                ),
                _ => String::new(),
            }
        } else {
            match self.ofdm.status().params {
                Some(p) => {
                    let mut d = format!(
                        "DVB-SH {} {}{} GI {} rate {}",
                        mode_name(p.mode),
                        if p.modulation == QAM16 {
                            "16-QAM"
                        } else {
                            "QPSK"
                        },
                        if p.hier != 0 { " hierarchical" } else { "" },
                        guard_name(p.guard),
                        rate_name(p.pat_hp)
                    );
                    if p.hier != 0 {
                        d += &format!(
                            " (alpha {}, LP rate {})",
                            [1, 1, 2, 4][p.hier as usize & 3],
                            rate_name(p.pat_lp)
                        );
                    }
                    d + &format!(", {} MHz", self.bw())
                }
                None => String::new(),
            }
        }
    }

    pub(super) fn ti_seconds(&self) -> f64 {
        if self.use_tdm {
            let s = self.tdm.status();
            match s.modulation {
                Some(m) if s.symbol_rate > 0.0 => {
                    s.ti_lmax as f64 * 48.0 * crate::fec::IU_BITS as f64
                        / (s.symbol_rate
                            * crate::tdm::tdm_bits_per_symbol(m) as f64
                            * crate::tdm::SLOT_DATA as f64
                            / crate::tdm::SLOT_SYMBOLS as f64)
                }
                _ => 0.0,
            }
        } else {
            let s = self.ofdm.status();
            match s.params {
                Some(p) => {
                    let sym = (ofdm::fft_n(p.mode) + ofdm::guard_samples(p.mode, p.guard)) as f64
                        / sample_rate(self.bw());
                    let iu = sym
                        / (ofdm::stream_bits_per_symbol(&p) as f64 / crate::fec::IU_BITS as f64);
                    s.ti_lmax as f64 * 48.0 * iu
                }
                None => 0.0,
            }
        }
    }

    pub(super) fn signal_decode(&self, d: &str) -> Decode {
        let mut dec = Decode::new(ID, format!("Signal: {d}")).field("bandwidth_mhz", self.bw());
        if self.use_tdm {
            let s = self.tdm.status();
            dec = dec
                .field("waveform", "TDM (SH-B)")
                .field("symbol_rate", format!("{:.0}", s.symbol_rate));
            if let Some(m) = s.modulation {
                dec = dec.field("modulation", tdm_mod_name(m));
            }
            if let Some(sf) = s.sf {
                dec = dec
                    .field("code_rate", rate_name(sf.pat))
                    .field("frame_cu", sf.frame_width_cu)
                    .field("ti_common_multiplier", sf.ti.common_multiplier)
                    .field("ti_late_taps", sf.ti.late_taps);
            }
        } else if let Some(p) = self.ofdm.status().params {
            dec = dec
                .field("waveform", "OFDM (SH-A)")
                .field("fft", mode_name(p.mode))
                .field("guard", guard_name(p.guard))
                .field(
                    "modulation",
                    if p.modulation == QAM16 {
                        "16-QAM"
                    } else {
                        "QPSK"
                    },
                )
                .field("hierarchy", p.hier)
                .field("code_rate", rate_name(p.pat_hp))
                .field("cell_id", p.cell_id)
                .field("ti_common_multiplier", p.ti.common_multiplier)
                .field("ti_late_taps", p.ti.late_taps);
            if p.hier != 0 {
                dec = dec.field("code_rate_lp", rate_name(p.pat_lp));
            }
        }
        dec.field("interleaver_s", format!("{:.2}", self.ti_seconds()))
    }
}

impl Receiver for DvbshReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut x = std::mem::take(&mut self.clean);
        x.clear();
        x.extend(iq.iter().map(|v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e12 && v.im.abs() < 1e12 {
                *v
            } else {
                Complex32::new(0.0, 0.0)
            }
        }));
        let p = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
        let db = (10.0 * p.max(1e-12).log10()) as f32;
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        if let Some(m) = self.mixer.as_mut() {
            m.process_in_place(&mut x);
        }
        let secs = x.len() as f64 / RATE;
        let level0 = if self.use_tdm {
            self.tdm.feed(&x, &mut self.ev);
            self.tdm.status().level == 0
        } else {
            let y = match self.rs.as_mut() {
                Some(rs) => {
                    rs.process(&x, &mut self.rbuf);
                    &self.rbuf
                }
                None => &x,
            };
            self.ofdm.feed(y, &mut self.ev);
            self.ofdm.status().level == 0
        };
        self.clean = x;
        if level0 {
            self.search_secs += secs;
            let lim = if self.use_tdm { TDM_TRY } else { OFDM_TRY };
            if self.search_secs > lim && (self.waveform == 0 || self.fixed_bw == 0) {
                self.next_try();
            }
        } else {
            self.search_secs = 0.0;
        }
        for e in self.ev.drain(..) {
            match e {
                TsEvent::Packet(p) => self.fe.push_packet(&p),
                TsEvent::Loss => self.fe.mark_loss(),
            }
        }
        let d = self.describe();
        if !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            out.decodes.push(self.signal_decode(&d));
            self.own_decodes += 1;
        }
        self.table_secs += secs;
        if self.table_secs >= 1.0 {
            self.table_secs = 0.0;
            out.tables.push(self.signal_table());
        }
        self.fe.advance(secs);
        self.fe.output(out);
    }

    fn status(&self) -> RxStatus {
        let fe = self.fe.status();
        let mut text;
        let (sig, snr) = if self.use_tdm {
            let s = self.tdm.status();
            text = match s.level {
                0 => format!("DVB-SH: searching ({} MHz channel, TDM)", self.bw()),
                1 => format!(
                    "DVB-SH TDM: PL slots found ({:.4} Msym/s), waiting for a frame",
                    s.symbol_rate / 1e6
                ),
                2 => format!(
                    "DVB-SH TDM {}: frames found, waiting for the signalling field",
                    s.modulation.map_or("?", tdm_mod_name)
                ),
                _ => format!(
                    "{}, interleaver {:.2} s{}, code words {} ok {} bad, Es/N0 {:.1} dB, clock {:+.0} ppm",
                    self.describe(),
                    self.ti_seconds(),
                    if s.ti_too_large {
                        " (too long for this receiver)"
                    } else {
                        ""
                    },
                    s.stats.codewords_ok,
                    s.stats.codewords_bad,
                    s.snr_db,
                    s.clock_ppm
                ),
            };
            (s.level >= 4, (s.level >= 1).then_some(s.snr_db as f32))
        } else {
            let s = self.ofdm.status();
            text = match s.level {
                0 => format!("DVB-SH: searching ({} MHz channel, OFDM)", self.bw()),
                1 => "DVB-SH: OFDM symbols found, waiting for the TPS".to_owned(),
                _ => format!(
                    "{}, interleaver {:.2} s{}, code words {} ok {} bad, SNR {:.1} dB, CFO {:.0} Hz",
                    self.describe(),
                    self.ti_seconds(),
                    if s.ti_too_large {
                        " (too long for this receiver)"
                    } else {
                        ""
                    },
                    s.stats.codewords_ok,
                    s.stats.codewords_bad,
                    s.snr_db,
                    s.cfo_hz
                ),
            };
            (s.level >= 3, (s.level >= 2).then_some(s.snr_db as f32))
        };
        if sig {
            text += " | ";
            text += &fe.text;
        }
        RxStatus {
            locked: sig && self.locked(),
            level_db: self.level,
            snr_db: snr.filter(|v| v.is_finite()),
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    fn reset(&mut self) {
        self.setup();
        self.fe.reset();
        self.announced.clear();
        self.ev.clear();
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::choice(
                "bandwidth",
                "Channel bandwidth",
                BANDWIDTHS[self.fixed_bw],
                &BANDWIDTHS,
            ),
            Param::choice("waveform", "Waveform", WAVEFORMS[self.waveform], &WAVEFORMS),
            Param::bool(
                "low_priority",
                "Hierarchical 16-QAM: low-priority stream",
                self.lp,
            ),
            Param::int(
                "tdm_gold_code",
                "TDM: PL scrambling code number",
                self.gold as i64,
                0,
                262_142,
            ),
            Param::float(
                "tdm_symbol_rate",
                "TDM: symbol rate (0: automatic)",
                self.tdm_rate,
                0.0,
                12e6,
            ),
        ];
        v.extend(self.fe.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        match key {
            "bandwidth" => {
                self.fixed_bw = BANDWIDTHS
                    .iter()
                    .position(|s| *s == v)
                    .ok_or_else(|| Error::Format(format!("\"{v}\": not a bandwidth")))?;
                self.setup();
                self.fe.reset();
            }
            "waveform" => {
                self.waveform = WAVEFORMS
                    .iter()
                    .position(|s| *s == v)
                    .ok_or_else(|| Error::Format(format!("\"{v}\": not a waveform")))?;
                self.phase_tries = 0;
                self.setup();
            }
            "low_priority" => {
                self.lp = parse_bool(v)?;
                self.ofdm.set_low_priority(self.lp);
            }
            "tdm_gold_code" => {
                let n: u32 = v
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{v}\": not a code number")))?;
                if n > 262_142 {
                    return Err(Error::Format(format!("\"{v}\": out of range")));
                }
                self.gold = n;
                self.tdm.set_gold_code(n);
            }
            "tdm_symbol_rate" => {
                let r: f64 = v
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{v}\": not a number")))?;
                if !(r.is_finite() && (0.0..=12e6).contains(&r)) {
                    return Err(Error::Format(format!("\"{v}\": out of range")));
                }
                self.tdm_rate = r;
                self.tdm.set_symbol_rate(r);
            }
            _ => return self.fe.set_param(key, value),
        }
        Ok(())
    }

    fn set_tuning(&mut self, _center: f64, offset: f64) {
        self.offset = if offset.is_finite() && offset.abs() < RATE / 2.0 {
            offset
        } else {
            0.0
        };
        self.mixer = (self.offset != 0.0).then(|| Mixer::new(RATE, -self.offset));
    }
}
