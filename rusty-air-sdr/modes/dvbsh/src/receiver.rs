// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DVB-SH mode, port of `core/src/dvbsh/dvbsh_engine.cpp`: the SH-A receiver behind a resampler from the mode rate
//! to the OFDM rate of the channel, the automatic channel width (5, 8, 7, 6 and 1.7 MHz tried in turn), the SH-B (TDM)
//! receiver (on automatic each width is tried as OFDM and then as TDM), the TV front end of `rusty-air-sdr-mode-tvcore` behind
//! both, and the test signal.
use crate::fec::{TiConfig, rate_name};
use crate::ofdm::{self, Params, QAM16, guard_name, mode_name, sample_rate};
use crate::ofdm_gen::{OfdmGenerator, PacketSource};
use crate::rx::{OfdmReceiver, TsEvent};
use crate::tdm::{TdmParams, TdmReceiver, TdmSignal, tdm_mod_name};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_dsp::nco::Mixer;
use rusty_air_sdr_dsp::resample::Resampler;
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::TsSink;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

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

mod dvbsh_receiver;
