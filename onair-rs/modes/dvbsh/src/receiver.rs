// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-SH mode, port of `core/src/dvbsh/dvbsh_engine.cpp`: the SH-A receiver behind a resampler from the mode rate
//! to the OFDM rate of the channel, the automatic channel width (5, 8, 7, 6 and 1.7 MHz tried in turn), the SH-B (TDM)
//! receiver (on automatic each width is tried as OFDM and then as TDM), the TV front end of `onair-mode-tvcore` behind
//! both, and the test signal.

use crate::fec::{TiConfig, rate_name};
use crate::ofdm::{self, Params, QAM16, guard_name, mode_name, sample_rate};
use crate::ofdm_gen::{OfdmGenerator, PacketSource};
use crate::rx::{OfdmReceiver, TsEvent};
use crate::tdm::{TdmParams, TdmReceiver, TdmSignal, tdm_mod_name};
use onair_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use onair_dsp::nco::Mixer;
use onair_dsp::resample::Resampler;
use onair_mode_tvcore::frontend::TvFrontEnd;
use onair_mode_tvcore::ts::TsSink;
use onair_mode_tvcore::tsgen::{TsGen, TsGenConfig};

/// The input rate: the OFDM rate of an 8 MHz channel (every narrower channel is resampled inside).
pub const RATE: f64 = 64e6 / 7.0;
pub const ID: ModeId = ModeId("dvb_sh");

/// The automatic order of the channel widths (MHz).
const WIDTHS: [f64; 5] = [5.0, 8.0, 7.0, 6.0, 1.7];
const BANDWIDTHS: [&str; 6] = ["auto", "5 MHz", "8 MHz", "7 MHz", "6 MHz", "1.7 MHz"];
const WAVEFORMS: [&str; 3] = ["auto", "OFDM (SH-A)", "TDM (SH-B)"];
/// Seconds without OFDM symbols before the next width (or the TDM form) is tried.
const OFDM_TRY: f64 = 0.3;
/// The same for TDM (its own search runs over the symbol rates of table 5.13).
const TDM_TRY: f64 = 1.3;

fn parse_bool(v: &str) -> Result<bool> {
    match v {
        "true" | "1" | "on" => Ok(true),
        "false" | "0" | "off" => Ok(false),
        _ => Err(Error::Format(format!("\"{v}\": not true / false"))),
    }
}

/// The DVB-SH receiver.
pub struct DvbshReceiver {
    /// 0 automatic, else 1 + index into WIDTHS.
    fixed_bw: usize,
    bw_idx: usize,
    lp: bool,
    /// 0 automatic, 1 OFDM, 2 TDM.
    waveform: usize,
    use_tdm: bool,
    gold: u32,
    tdm_rate: f64,
    offset: f64,
    mixer: Option<Mixer>,
    rs: Option<Resampler>,
    ofdm: OfdmReceiver,
    tdm: TdmReceiver,
    fe: TvFrontEnd,
    ev: Vec<TsEvent>,
    clean: Vec<Complex32>,
    rbuf: Vec<Complex32>,
    search_secs: f64,
    phase_tries: usize,
    level: f32,
    announced: String,
    own_decodes: u64,
    table_secs: f64,
}

impl Default for DvbshReceiver {
    fn default() -> Self {
        Self::new()
    }
}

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

    fn bw(&self) -> f64 {
        if self.fixed_bw > 0 {
            WIDTHS[self.fixed_bw - 1]
        } else {
            WIDTHS[self.bw_idx]
        }
    }

    fn setup(&mut self) {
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
    fn next_try(&mut self) {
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

    fn locked(&self) -> bool {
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

    fn ti_seconds(&self) -> f64 {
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

    fn signal_decode(&self, d: &str) -> Decode {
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

impl DvbshReceiver {
    /// The signal screen of the C++ app as a table.
    pub fn signal_table(&self) -> TableOut {
        let mut rows: Vec<(String, String)> =
            vec![("channel width".into(), format!("{} MHz", self.bw()))];
        let ti = |t: &TiConfig, secs: f64, big: bool| {
            format!(
                "common multiplier {}, late taps {}, slices {}, slice distance {}, non-late increment {}: {:.2} s{}",
                t.common_multiplier,
                t.late_taps,
                t.slices,
                t.slice_distance,
                t.non_late_increment,
                secs,
                if big {
                    " (more memory than allowed)"
                } else {
                    ""
                }
            )
        };
        let stats;
        if self.use_tdm {
            let s = self.tdm.status();
            stats = s.stats;
            rows.push(("waveform".into(), "TDM (SH-B)".into()));
            rows.push(("carrier offset".into(), format!("{:+.1} Hz", s.cfo_hz)));
            rows.push(("Es/N0".into(), format!("{:.1} dB", s.snr_db)));
            if let Some(m) = s.modulation {
                rows.push((
                    "TDM".into(),
                    format!(
                        "{}, {:.4} Msym/s, clock {:+.1} ppm, {} frames",
                        tdm_mod_name(m),
                        s.symbol_rate / 1e6,
                        s.clock_ppm,
                        s.frames
                    ),
                ));
            }
            if let Some(sf) = s.sf.filter(|_| s.level >= 3) {
                rows.push((
                    "code rate".into(),
                    format!(
                        "{} (pattern {}), frame width {} CU",
                        rate_name(sf.pat),
                        sf.pat,
                        sf.frame_width_cu
                    ),
                ));
                rows.push((
                    "time interleaver".into(),
                    ti(&sf.ti, self.ti_seconds(), s.ti_too_large),
                ));
                if sf.ll_present {
                    rows.push((
                        "low latency".into(),
                        "signalled; the low latency bursts (annex B) are not separated".into(),
                    ));
                }
            }
        } else {
            let s = self.ofdm.status();
            stats = s.stats;
            rows.push(("waveform".into(), "OFDM (SH-A)".into()));
            rows.push(("carrier offset".into(), format!("{:+.1} Hz", s.cfo_hz)));
            rows.push(("SNR".into(), format!("{:.1} dB", s.snr_db)));
            if let Some(p) = s.params {
                rows.push((
                    "OFDM".into(),
                    format!(
                        "{}, guard {}, {}{}",
                        mode_name(p.mode),
                        guard_name(p.guard),
                        if p.modulation == QAM16 {
                            "16-QAM"
                        } else {
                            "QPSK"
                        },
                        [
                            "",
                            ", hierarchical alpha 1",
                            ", hierarchical alpha 2",
                            ", hierarchical alpha 4"
                        ][p.hier as usize & 3]
                    ),
                ));
                let mut cr = format!("HP {} (pattern {})", rate_name(p.pat_hp), p.pat_hp);
                if p.hier != 0 {
                    cr += &format!(", LP {}", rate_name(p.pat_lp));
                }
                rows.push(("code rate".into(), cr));
                rows.push((
                    "time interleaver".into(),
                    ti(&p.ti, self.ti_seconds(), s.ti_too_large),
                ));
                rows.push(("cell id".into(), format!("0x{:04X}", p.cell_id)));
            }
            rows.push(("TPS frames".into(), s.tps_frames.to_string()));
        }
        rows.push((
            "code words".into(),
            format!(
                "{} good, {} bad, {:.2} turbo iterations",
                stats.codewords_ok,
                stats.codewords_bad,
                stats.avg_iterations()
            ),
        ));
        rows.push((
            "packets".into(),
            format!(
                "{} good, {} with CRC errors",
                stats.packets_ok, stats.packets_bad
            ),
        ));
        TableOut {
            key: "dvbsh".into(),
            title: "DVB-SH signal".into(),
            columns: vec!["parameter".into(), "value".into()],
            rows: rows.into_iter().map(|(a, b)| vec![a, b]).collect(),
        }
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

// ---------------------------------------------------------------------- test signal
/// The test signal's settings.
#[derive(Clone, Copy, Debug)]
pub struct GenConfig {
    /// SH-A parameters (the channel width is `ofdm.bw_mhz`).
    pub ofdm: Params,
    /// Some: the TDM form with these parameters instead.
    pub tdm: Option<TdmParams>,
    /// Output sample rate.
    pub rate: f64,
    /// Es/N0 or carrier to noise (dB); >= 150 no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Transmitter clock error.
    pub sro_ppm: f64,
    pub seed: u64,
}

impl Default for GenConfig {
    /// The C++ default: 5 MHz, 2K, QPSK, rate 1/3, GI 1/8, interleaver {4, 48, 1, 0, 0}, 25 dB.
    fn default() -> Self {
        GenConfig {
            ofdm: Params {
                ti: TiConfig {
                    common_multiplier: 4,
                    ..Default::default()
                },
                ..Default::default()
            },
            tdm: None,
            rate: RATE,
            snr_db: 25.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            seed: 7,
        }
    }
}

/// A transport stream source: the tvcore test multiplex at `rate` bit/s.
pub fn test_ts(rate: f64) -> PacketSource {
    let mut g = TsGen::new(TsGenConfig {
        mux_rate: rate,
        ..Default::default()
    });
    Box::new(move || g.next_packet())
}

enum Kind {
    Ofdm {
        g: Box<OfdmGenerator>,
        rs: Box<Resampler>,
        sym: Vec<Complex32>,
        q: Vec<Complex32>,
        head: usize,
    },
    Tdm(Box<TdmSignal>),
}

/// The DVB-SH test signal generator.
pub struct DvbshGen {
    kind: Kind,
    sigma: f32,
    ph: f64,
    dph: f64,
    noise: u64,
}

impl DvbshGen {
    pub fn new(c: GenConfig) -> Self {
        let rate = if c.rate.is_finite() && c.rate > 0.0 {
            c.rate
        } else {
            RATE
        };
        let kind = match c.tdm {
            Some(t) => {
                let net = t.net_bitrate();
                Kind::Tdm(Box::new(TdmSignal::new(
                    t,
                    test_ts(net * 0.95),
                    rate,
                    c.snr_db,
                    c.cfo_hz,
                    c.sro_ppm,
                    0.22,
                    c.seed,
                )))
            }
            None => {
                let mut p = c.ofdm;
                if p.bw_mhz < 3.0 {
                    p.mode = ofdm::MODE_1K; // the 1.7 MHz channel is defined for 1K only
                }
                let fs = sample_rate(p.bw_mhz);
                let net = ofdm::net_bitrate(&p, fs, false);
                let lp = (p.hier != 0).then(|| test_ts(ofdm::net_bitrate(&p, fs, true) * 0.95));
                let g = OfdmGenerator::new(p, test_ts(net * 0.95), lp);
                Kind::Ofdm {
                    g: Box::new(g),
                    rs: Box::new(Resampler::with_passband(
                        fs,
                        rate * (1.0 + c.sro_ppm * 1e-6),
                        0.95,
                    )),
                    sym: Vec::new(),
                    q: Vec::new(),
                    head: 0,
                }
            }
        };
        let ofdm = matches!(kind, Kind::Ofdm { .. });
        DvbshGen {
            kind,
            sigma: if ofdm && c.snr_db < 150.0 {
                (0.22 * (10f64.powf(-c.snr_db / 10.0) / 2.0).sqrt()) as f32
            } else {
                0.0
            },
            ph: 0.0,
            dph: if ofdm {
                std::f64::consts::TAU * c.cfo_hz / rate
            } else {
                0.0
            },
            noise: c.seed.wrapping_mul(0x2545_F491_4F6C_DD1D) | 1,
        }
    }
}

impl Generator for DvbshGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let n = out.len();
        match &mut self.kind {
            Kind::Tdm(t) => {
                t.generate(out);
                return;
            }
            Kind::Ofdm {
                g,
                rs,
                sym,
                q,
                head,
            } => {
                let mut tmp = Vec::new();
                while q.len() - *head < n {
                    g.next_symbol(sym);
                    if *head > 0 {
                        q.drain(..*head);
                        *head = 0;
                    }
                    rs.process(sym, &mut tmp);
                    q.extend_from_slice(&tmp);
                }
                out.copy_from_slice(&q[*head..*head + n]);
                *head += n;
            }
        }
        for v in out.iter_mut() {
            *v *= 0.22 * Complex32::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph = (self.ph + self.dph) % std::f64::consts::TAU;
            if self.sigma > 0.0 {
                *v += crate::rx::gauss_pair(&mut self.noise) * self.sigma;
            }
        }
    }
}
