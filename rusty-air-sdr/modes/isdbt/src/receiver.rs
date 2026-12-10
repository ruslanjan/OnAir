// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The ISDB-T and ISDB-TSB modes: [`IsdbtRx`] behind the `Receiver` trait, the transport stream into the TV front
//! end of `rusty-air-sdr-mode-tvcore` (services, guide, player, recording), ARIB service names, and the test signals.

use crate::arib::SdtNames;
use crate::isdbt::core::*;
use crate::isdbt::resample::TrackingResampler;
use crate::isdbt::rx::IsdbtRx;
use crate::isdbt::tx::{Generator as Tx, null_packet};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};
use rusty_air_sdr_mode_tvcore::frontend::TvFrontEnd;
use rusty_air_sdr_mode_tvcore::ts::TsSink;
use rusty_air_sdr_mode_tvcore::tsgen::{TsGen, TsGenConfig};

pub const ISDB_T: ModeId = ModeId("isdb_t");
pub const ISDB_TSB: ModeId = ModeId("isdb_tsb");
/// Input rate of ISDB-T: the IFFT rate of a 6 MHz channel.
pub const RATE_T: f64 = SAMPLE_RATE;
/// Input rate of ISDB-TSB (three segments of a 6 MHz raster are 1.29 MHz wide).
pub const RATE_TSB: f64 = 2.048e6;

const LAYERS: [&str; 4] = ["all", "A", "B", "C"];
const TSB_SEG: [&str; 3] = ["auto", "1", "3"];

/// The receiver of both modes.
pub struct IsdbtReceiver {
    mode: ModeId,
    rx: IsdbtRx,
    fe: TvFrontEnd,
    names: SdtNames,
    layers: usize,
    tsb_set: usize,
    last_sig: Option<(Params, u8)>,
    own_decodes: u64,
    level: f32,
}

impl IsdbtReceiver {
    pub fn new(mode: ModeId) -> Self {
        let rx = if mode == ISDB_TSB {
            IsdbtRx::new(RATE_TSB, 6, 255)
        } else {
            IsdbtRx::new(RATE_T, 6, 0)
        };
        IsdbtReceiver {
            mode,
            rx,
            fe: TvFrontEnd::new(mode),
            names: SdtNames::default(),
            layers: 0,
            tsb_set: 0,
            last_sig: None,
            own_decodes: 0,
            level: -100.0,
        }
    }

    fn rebuild(&mut self) {
        if self.mode == ISDB_TSB {
            let t = [255, 1, 3][self.tsb_set.min(2)];
            self.rx.configure(RATE_TSB, 6, t);
        } else {
            self.rx.reset();
        }
        self.fe.reset();
        self.names = SdtNames::default();
        self.last_sig = None;
    }

    fn describe(&self) -> String {
        let p = self.rx.params();
        let mut s = if p.tsb != 0 {
            format!(
                "ISDB-TSB {} segment{}",
                p.tsb,
                if p.tsb > 1 { "s" } else { "" }
            )
        } else {
            "ISDB-T".to_string()
        };
        s += &format!(", mode {}, GI {}", p.mode, guard_name(p.guard));
        if p.partial {
            s += ", partial reception";
        }
        for (i, l) in p.layer.iter().enumerate() {
            if l.used() {
                s += &format!(
                    ", {}: {} seg {} {} I{}",
                    ["A", "B", "C"][i],
                    l.segments,
                    mod_name(l.modulation),
                    rate_name(l.rate),
                    interleaving_length(p.mode, l.ti)
                );
            }
        }
        s
    }
}

/// The service names of the front end (decodes from `from`, the services table) replaced by their ARIB decoding.
pub fn replace_names(names: &SdtNames, out: &mut RxOutput, from: usize) {
    if names.names.is_empty() {
        return;
    }
    for d in out.decodes[from..].iter_mut() {
        let sid = d
            .fields
            .iter()
            .find(|f| f.0 == "service_id")
            .and_then(|f| f.1.parse::<u16>().ok());
        let Some((prov, name)) = sid.and_then(|s| names.names.get(&s)) else {
            continue;
        };
        let old = d
            .fields
            .iter()
            .find(|f| f.0 == "name")
            .map(|f| f.1.clone())
            .unwrap_or_default();
        if !old.is_empty() {
            d.summary = d.summary.replacen(&old, name, 1);
        }
        for f in d.fields.iter_mut() {
            match f.0.as_str() {
                "name" => f.1 = name.clone(),
                "provider" => f.1 = prov.clone(),
                _ => {}
            }
        }
    }
    for t in out.tables.iter_mut().filter(|t| t.key == "services") {
        for r in t.rows.iter_mut() {
            if let Some((prov, name)) = r
                .get(1)
                .and_then(|s| s.parse::<u16>().ok())
                .and_then(|s| names.names.get(&s))
                && r.len() > 3
            {
                r[2] = name.clone();
                r[3] = prov.clone();
            }
        }
    }
}

impl Receiver for IsdbtReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            let mut p = 0.0f64;
            for v in iq {
                let e = v.norm_sqr() as f64;
                if e.is_finite() {
                    p += e;
                }
            }
            let db = (10.0 * (p / iq.len() as f64).max(1e-12).log10()) as f32;
            self.level = if self.level <= -99.0 {
                db
            } else {
                0.9 * self.level + 0.1 * db
            };
        }
        self.rx.feed(iq);
        let pk = std::mem::take(&mut self.rx.packets);
        for p in &pk {
            if self.layers != 0 && p.layer + 1 != self.layers {
                continue;
            }
            if p.ok {
                self.names.push_packet(&p.data);
                self.fe.push_packet(&p.data);
            } else {
                self.fe.mark_loss();
            }
        }
        if self.rx.tmcc_ok() {
            let key = (*self.rx.params(), self.rx.tmcc().switching);
            if self
                .last_sig
                .is_none_or(|k| !k.0.same(&key.0) || k.0.tsb != key.0.tsb)
            {
                self.last_sig = Some(key);
                self.own_decodes += 1;
                let p = key.0;
                let mut d = Decode::new(self.mode, format!("Signal: {}", self.describe()))
                    .field("mode", p.mode)
                    .field("guard", guard_name(p.guard))
                    .field("partial", p.partial)
                    .field("segments", p.total_segments())
                    .field("emergency", self.rx.tmcc().emergency);
                for (i, l) in p.layer.iter().enumerate() {
                    if l.used() {
                        d = d.field(
                            format!("layer_{}", ["a", "b", "c"][i]),
                            format!(
                                "{} seg {} {} I={} {:.3} Mbit/s",
                                l.segments,
                                mod_name(l.modulation),
                                rate_name(l.rate),
                                interleaving_length(p.mode, l.ti),
                                layer_bitrate(&p, i) / 1e6
                            ),
                        );
                    }
                }
                out.decodes.push(d);
            }
        }
        let dt = self.rx.take_time();
        self.fe.advance(if dt > 0.0 {
            dt
        } else {
            iq.len() as f64
                / if self.mode == ISDB_TSB {
                    RATE_TSB
                } else {
                    RATE_T
                }
        });
        let from = out.decodes.len();
        self.fe.output(out);
        replace_names(&self.names, out, from);
    }

    fn status(&self) -> RxStatus {
        let fe = self.fe.status();
        let mut text;
        let locked = self.rx.tmcc_ok();
        match self.rx.detect {
            0 => {
                text = if self.rx.rate_ok() {
                    "searching".into()
                } else {
                    "input rate too low".into()
                }
            }
            1 => {
                let (m, g) = self.rx.mode_guard();
                text = format!(
                    "guard interval found (mode {m}, GI {}), looking for the TMCC",
                    guard_name(g)
                );
            }
            _ => {
                text = self.describe();
                for i in 0..3 {
                    if self.rx.params().layer[i].used() {
                        let s = self.rx.layer_stats(i);
                        text += &format!(
                            " | {}: RS {} ok {} failed",
                            ["A", "B", "C"][i],
                            s.rs_clean + s.rs_corrected,
                            s.rs_failed
                        );
                    }
                }
                text += &format!(" | CFO {:.1} kHz", self.rx.cfo_hz() / 1e3);
            }
        }
        if locked {
            text += " | ";
            text += &fe.text;
        }
        RxStatus {
            locked: locked && fe.locked,
            level_db: self.level,
            snr_db: locked.then_some(self.rx.snr_db() as f32),
            text,
            decodes: fe.decodes + self.own_decodes,
        }
    }

    fn reset(&mut self) {
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![Param::choice(
            "layers",
            "Layers to the TV front end",
            LAYERS[self.layers],
            &LAYERS,
        )];
        if self.mode == ISDB_TSB {
            v.push(Param::choice(
                "tsb_segments",
                "Segments",
                TSB_SEG[self.tsb_set],
                &TSB_SEG,
            ));
        }
        v.extend(self.fe.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "layers" => {
                let i = LAYERS
                    .iter()
                    .position(|&x| x == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not one of the choices")))?;
                if i != self.layers {
                    self.layers = i;
                    self.fe.reset();
                }
                Ok(())
            }
            "tsb_segments" if self.mode == ISDB_TSB => {
                let i = TSB_SEG
                    .iter()
                    .position(|&x| x == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not one of the choices")))?;
                if i != self.tsb_set {
                    self.tsb_set = i;
                    self.rebuild();
                }
                Ok(())
            }
            _ => self.fe.set_param(key, value),
        }
    }
}

// ---------------------------------------------------------------------- test signals

/// The test transport stream in `layer`, null packets in the others; the multiplex rate is the layer's rate.
fn single_layer_source(p: &Params, layer: usize) -> crate::isdbt::tx::PacketSource {
    let mut g = TsGen::new(TsGenConfig {
        mux_rate: layer_bitrate(p, layer),
        ..TsGenConfig::default()
    });
    Box::new(move |l, pkt| {
        if l == layer {
            *pkt = g.next_packet();
        } else {
            null_packet(pkt);
        }
    })
}

/// A transmitter's frames as a sample stream, resampled to `rate`.
pub struct TxStream {
    mode: ModeId,
    tx: Option<Tx>,
    rs: Option<TrackingResampler>,
    frame: Vec<Complex32>,
    buf: Vec<Complex32>,
    pos: usize,
}

impl TxStream {
    pub fn new(mode: ModeId, p: Params, layer: usize, rate: f64) -> TxStream {
        let src = single_layer_source(&p, layer);
        let tx = Tx::new(p, src);
        let rs = tx.as_ref().and_then(|t| {
            let fs = t.sample_rate();
            ((fs - rate).abs() > 1e-6).then(|| {
                let mut r = TrackingResampler::default();
                r.configure(fs, rate);
                r
            })
        });
        TxStream {
            mode,
            tx,
            rs,
            frame: Vec::new(),
            buf: Vec::new(),
            pos: 0,
        }
    }
}

impl Generator for TxStream {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.buf.len() {
                self.buf.clear();
                self.pos = 0;
                let Some(tx) = self.tx.as_mut() else {
                    out[i..].fill(Complex32::new(0.0, 0.0));
                    return;
                };
                self.frame.clear();
                tx.next_frame(&mut self.frame);
                match self.rs.as_mut() {
                    Some(r) => r.process(&self.frame, &mut self.buf),
                    None => std::mem::swap(&mut self.buf, &mut self.frame),
                }
                if self.buf.is_empty() {
                    out[i..].fill(Complex32::new(0.0, 0.0));
                    return;
                }
            }
            let n = (out.len() - i).min(self.buf.len() - self.pos);
            out[i..i + n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
            i += n;
            self.pos += n;
        }
    }
}

/// ISDB-T test signal (as the C++ synthetic source): mode 3, GI 1/8, a one-segment layer A (QPSK 2/3, I = 2,
/// null packets) and a twelve-segment layer B (64-QAM 3/4, I = 1) that carries the test programme.
pub fn isdbt_params() -> Params {
    Params {
        mode: 3,
        guard: GI8,
        partial: true,
        layer: [
            Layer::new(1, QPSK, R23, 2),
            Layer::new(12, QAM64, R34, 1),
            Layer::default(),
        ],
        ..Params::default()
    }
}

/// ISDB-TSB test signal: three segments, the one-segment layer A (QPSK 2/3) and a two-segment layer B (16-QAM 1/2)
/// that carries the test programme.
pub fn isdbtsb_params() -> Params {
    Params {
        mode: 3,
        guard: GI8,
        partial: true,
        layer: [
            Layer::new(1, QPSK, R23, 2),
            Layer::new(2, QAM16, R12, 1),
            Layer::default(),
        ],
        tsb: 3,
        ..Params::default()
    }
}

pub fn isdbt_generator() -> Box<dyn Generator> {
    Box::new(TxStream::new(ISDB_T, isdbt_params(), 1, RATE_T))
}

pub fn isdbtsb_generator() -> Box<dyn Generator> {
    Box::new(TxStream::new(ISDB_TSB, isdbtsb_params(), 1, RATE_TSB))
}
