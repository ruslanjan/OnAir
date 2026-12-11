// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver and the test signal of the CIS HF kinds (port of core/src/cishf/cishf_rx.cpp): one receiver for the seven
//! kinds, the kind says which decoder or identifier runs. Input: complex baseband at 12 kHz, the dial (upper sideband) at 0 Hz.

use crate::dsp::{Decoder, RATE, Sink, Status, kv};
use crate::r#gen::{self as g, BeeMsg, GenOpts};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use rusty_air_sdr_mode_hfutil::common::{LoopGen, LoopOpt, clean, level_db, push_text};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Bee,
    Cis14,
    Cis12,
    Cis36,
    Hdr,
    C128,
    C3000,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Bee => "CIS-36-50 / 50-50 (BEE)",
            Kind::Cis14 => "CIS-14",
            Kind::Cis12 => "CIS-12 (MS5)",
            Kind::Cis36 => "CIS-36",
            Kind::Hdr => "CIS OFDM HDR",
            Kind::C128 => "CIS-128",
            Kind::C3000 => "CIS-3000",
        }
    }
    /// The FSK kinds take a forced speed and shift.
    pub fn is_fsk(self) -> bool {
        matches!(self, Kind::Bee | Kind::Cis14)
    }
    pub fn identify_only(self) -> bool {
        matches!(self, Kind::Cis36 | Kind::Hdr | Kind::C128 | Kind::C3000)
    }
}

pub fn make_decoder(kind: Kind) -> Box<dyn Decoder> {
    match kind {
        Kind::Bee => Box::new(crate::bee::BeeDecoder::new()),
        Kind::Cis14 => Box::new(crate::cis14::Cis14Decoder::new()),
        Kind::Cis12 => Box::new(crate::cis12::Cis12Decoder::new()),
        Kind::Cis36 => Box::new(crate::cis36::Cis36Decoder::new()),
        Kind::Hdr => Box::new(crate::ofdm::OfdmDecoder::new(true)),
        Kind::C128 => Box::new(crate::ofdm::OfdmDecoder::new(false)),
        Kind::C3000 => Box::new(crate::cis3000::Cis3000Decoder::new()),
    }
}

/// Samples per call into a decoder: a huge input block is cut so the decoders' buffers stay small.
const CHUNK: usize = 2048;
/// The parameter table is refreshed every half second.
const TABLE_EVERY: usize = 6000;
/// Most running text per call (a decoder never writes more, but bounded anyway).
const TEXT_MAX: usize = 20_000;

pub struct CisReceiver {
    id: ModeId,
    kind: Kind,
    dec: Box<dyn Decoder>,
    sink: Sink,
    buf: Vec<Complex32>,
    level: f32,
    decodes: u64,
    forced_baud: f64,
    forced_shift: f64,
    since_table: usize,
    last_table: Vec<(String, String)>,
}

impl CisReceiver {
    pub fn new(id: ModeId, kind: Kind) -> Self {
        CisReceiver {
            id,
            kind,
            dec: make_decoder(kind),
            sink: Sink::default(),
            buf: Vec::with_capacity(CHUNK),
            level: -200.0,
            decodes: 0,
            forced_baud: 0.0,
            forced_shift: 0.0,
            since_table: 0,
            last_table: Vec::new(),
        }
    }

    fn flush(&mut self, out: &mut RxOutput) {
        if !self.sink.text.is_empty() {
            let mut t = std::mem::take(&mut self.sink.text);
            if t.len() > TEXT_MAX {
                rusty_air_sdr_mode_hfutil::common::keep_tail(&mut t, TEXT_MAX);
            }
            push_text(out, "rx", &t);
        }
        for e in self.sink.events.drain(..) {
            let mut d = Decode::new(self.id, e.summary.clone());
            if e.fields.is_empty() {
                d = d.field("event", &e.summary);
            }
            for (k, v) in e.fields {
                d = d.field(k, v);
            }
            out.decodes.push(d);
            self.decodes += 1;
        }
    }

    fn table(&mut self, st: &Status, out: &mut RxOutput) {
        let mut rows = vec![kv(
            "found",
            if st.mode.is_empty() {
                "searching".to_owned()
            } else {
                st.mode.clone()
            },
        )];
        rows.extend(st.params.iter().cloned());
        if rows == self.last_table {
            return;
        }
        self.last_table = rows.clone();
        out.tables.push(TableOut {
            key: "params".into(),
            title: format!("{}: measured", self.kind.name()),
            columns: vec!["parameter".into(), "value".into()],
            rows: rows.into_iter().map(|(k, v)| vec![k, v]).collect(),
        });
    }
}

impl Receiver for CisReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level = level_db(iq);
        for chunk in iq.chunks(CHUNK) {
            self.buf.clear();
            self.buf.extend(chunk.iter().map(|&v| clean(v)));
            self.dec.push(&self.buf, &mut self.sink);
            self.flush(out);
            self.since_table += chunk.len();
            if self.since_table >= TABLE_EVERY {
                self.since_table = 0;
                let st = self.dec.status();
                self.table(&st, out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let st = self.dec.status();
        let snr = (st.state > 0 && st.snr_db.is_finite()).then_some(st.snr_db as f32);
        RxStatus {
            locked: st.state >= 1,
            level_db: self.level,
            snr_db: snr,
            text: format!(
                "{}: {}",
                self.kind.name(),
                if st.mode.is_empty() {
                    "searching"
                } else {
                    &st.mode
                }
            ),
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.sink = Sink::default();
        self.last_table.clear();
        self.since_table = 0;
    }
    fn params(&self) -> Vec<Param> {
        if !self.kind.is_fsk() {
            return Vec::new();
        }
        vec![
            Param::float(
                "baud",
                "Speed, Bd (0 = automatic)",
                self.forced_baud,
                0.0,
                1200.0,
            ),
            Param::float(
                "shift",
                "Shift, Hz (0 = automatic)",
                self.forced_shift,
                0.0,
                4000.0,
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if !self.kind.is_fsk() || (key != "baud" && key != "shift") {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| Error::Format(format!("{key}: not a number: {value}")))?;
        let (lo, hi) = if key == "baud" {
            (0.0, 1200.0)
        } else {
            (0.0, 4000.0)
        };
        if !v.is_finite() || v < lo || v > hi || (key == "baud" && v > 0.0 && v < 5.0) {
            return Err(Error::Format(format!("{key}: out of range: {value}")));
        }
        if key == "baud" {
            self.forced_baud = v;
        } else {
            self.forced_shift = v;
        }
        self.dec.set_forced(self.forced_baud, self.forced_shift);
        Ok(())
    }
}

// ---------------------------------------------------------------- test signal

/// The engine test burst of a kind (as the C++ CisSynth). `variant`: BEE 1 = 100 Bd traffic (CIS-50-50); CIS-12 1 = DBPSK;
/// CIS-36 the tone rate (0 20 Bd, 1 10 Bd, 2 40 Bd); OFDM HDR 0 .. 3.
pub fn test_burst(kind: Kind, variant: i32) -> Vec<Complex32> {
    let mut o = GenOpts {
        seed: 11,
        lead_sec: 0.5,
        tail_sec: 0.5,
        ..Default::default()
    };
    match kind {
        Kind::Bee => {
            if variant == 1 {
                o.idle_baud = 50.0;
                o.traffic_baud = 100.0;
                o.shift_hz = 250.0;
            }
            g::gen_bee(&o, &[bee_test_msg(5, 120)])
        }
        Kind::Cis14 => {
            o.invert = true; // 1 = the higher tone, as the decoder shows it
            g::gen_cis14(&o, &cis14_test_frames(600))
        }
        Kind::Cis12 => {
            o.variant = i32::from(variant == 1);
            o.symbols = 1200;
            g::gen_cis12(&o, None)
        }
        Kind::Cis36 => {
            o.traffic_baud = match variant {
                1 => 10.0,
                2 => 40.0,
                _ => 20.0,
            };
            o.symbols = (o.traffic_baud * 30.0) as usize;
            g::gen_cis36(&o)
        }
        Kind::Hdr => {
            o.variant = variant.clamp(0, 3);
            o.symbols = 1200;
            g::gen_ofdm(true, &o)
        }
        Kind::C128 => {
            o.symbols = 600;
            g::gen_ofdm(false, &o)
        }
        Kind::C3000 => {
            o.symbols = 3000 * 20;
            g::gen_cis3000(&o)
        }
    }
}

/// A BEE message of `n` random 3:4 characters and a random key (LCG seeded by `seed`).
pub fn bee_test_msg(seed: u32, n: usize) -> BeeMsg {
    let valid = g::bee_alphabet();
    let mut r = seed;
    let mut next = || {
        r = r.wrapping_mul(1_103_515_245).wrapping_add(12345);
        valid[((r >> 8) as usize) % valid.len()]
    };
    let key = (0..10).map(|_| next()).collect();
    let chars = (0..n).map(|_| next()).collect();
    BeeMsg {
        sync: 0,
        key,
        chars,
        with_start: true,
    }
}

pub fn cis14_test_frames(n: usize) -> Vec<u16> {
    (0..n)
        .map(|i| g::cis14_frame(2, (i % 32) as u16, ((i * 7) % 32) as u16, (i & 3) as u16))
        .collect()
}

pub struct CisGen {
    id: ModeId,
    lg: LoopGen,
}

impl CisGen {
    pub fn new(id: ModeId, kind: Kind) -> Self {
        Self::with(id, test_burst(kind, 0), 0.0, 0.0, Some(30.0), 1234)
    }
    /// A burst looped with a frequency offset, a clock offset (ppm) and noise for an SNR in 3 kHz.
    pub fn with(
        id: ModeId,
        burst: Vec<Complex32>,
        cfo_hz: f64,
        ppm: f64,
        snr_db: Option<f64>,
        seed: u64,
    ) -> Self {
        let opt = LoopOpt {
            rate: RATE,
            cfo_hz,
            ppm,
            snr_db,
            amp: 0.2,
            gap_sec: 0.5,
            seed,
        };
        CisGen {
            id,
            lg: LoopGen::new(burst, &opt),
        }
    }
    pub fn period(&self) -> usize {
        self.lg.period()
    }
}

impl Generator for CisGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.lg.generate(out);
    }
}
