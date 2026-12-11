// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The FSK / MFSK rows as `Receiver` and `Generator` (the FSK part of core/src/hfutil/hfutil_rx.cpp).

use crate::common::{
    LoopGen, LoopOpt, RATE24, TEXT_MAX, event_decode, keep_tail, level_db, push_text,
};
use crate::fsk::{FskGenCfg, FskKind, FskRx, gen_fsk};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};

/// The text of the test signals (as the C++ `HfuSynth`).
pub const TEST_TEXT: &str =
    "ONAIR HF UTILITY TEST SIGNAL 12345 THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

pub struct FskReceiver {
    id: ModeId,
    rx: FskRx,
    text: String,
    level: f32,
    decodes: u64,
}

impl FskReceiver {
    pub fn new(id: ModeId, kind: FskKind) -> Self {
        FskReceiver {
            id,
            rx: FskRx::new(kind),
            text: String::new(),
            level: -200.0,
            decodes: 0,
        }
    }
    /// The running text received so far (the last few thousand characters).
    pub fn text(&self) -> &str {
        &self.text
    }
}

impl Receiver for FskReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        self.rx.push(iq);
        let ev = self.rx.take();
        push_text(out, "rx", &ev.text);
        self.text.push_str(&ev.text);
        keep_tail(&mut self.text, TEXT_MAX);
        let kind = self.rx.kind();
        // EFR telegrams and G-TOR frames are messages; the rest of the event lines are the log
        let mut efr = ev.efr.into_iter();
        let mut gtor = ev.gtor.into_iter();
        for e in &ev.events {
            let d = if kind == FskKind::Efr && e.starts_with("EFR telegram") {
                match efr.next() {
                    Some(t) => Decode::new(self.id, e.clone())
                        .field("message", t.message)
                        .field("address 1", t.addr1)
                        .field("address 2", t.addr2)
                        .field("data", crate::common::hex(&t.data)),
                    None => event_decode(self.id, e),
                }
            } else if kind == FskKind::GTor && e.starts_with("G-TOR") && !e.contains("call field") {
                match gtor.next() {
                    Some(f) => Decode::new(self.id, e.clone())
                        .field("baud", f.baud)
                        .field("command", f.command)
                        .field("block", f.block)
                        .field("golay", f.golay)
                        .field("inverted", f.inverted)
                        .field("text", f.text),
                    None => event_decode(self.id, e),
                }
            } else {
                event_decode(self.id, e)
            };
            self.decodes += 1;
            out.decodes.push(d);
        }
    }
    fn status(&self) -> RxStatus {
        let s = self.rx.status();
        let name = self.rx.kind().name();
        let text = if s.state == 0 {
            format!("{name}: searching")
        } else if s.baud > 0.0 && s.shift_hz > 0.0 {
            format!(
                "{name}: {:.1} Bd, {:.0} Hz shift{}{}",
                s.baud,
                s.shift_hz,
                if s.detail.is_empty() { "" } else { ", " },
                s.detail
            )
        } else if s.detail.is_empty() {
            format!("{name}: signal found")
        } else {
            format!("{name}: {}", s.detail)
        };
        RxStatus {
            locked: s.state >= 2,
            level_db: self.level,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        self.rx.reset();
        self.text.clear();
    }
    fn params(&self) -> Vec<Param> {
        if matches!(self.rx.kind(), FskKind::Piccolo6 | FskKind::Coquelet8) {
            return Vec::new();
        }
        let (b, s) = self.rx.forced();
        vec![
            Param::float("baud", "Baud (0 = automatic)", b, 0.0, 1000.0),
            Param::float("shift", "Shift, Hz (0 = automatic)", s, 0.0, 2000.0),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self.params().into_iter().find(|p| p.key == key);
        let Some(p) = p else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        };
        p.kind.check(value)?;
        let v: f64 = value.trim().parse().unwrap_or(0.0);
        if key == "baud" {
            self.rx.set_baud(v);
        } else {
            self.rx.set_shift(v);
        }
        Ok(())
    }
}

/// The test signal of a row: the C++ synth's settings (96 Bd, 400 Hz shift; 68.5 Bd for AUTOSPEC / SPREAD).
pub fn test_cfg(kind: FskKind) -> FskGenCfg {
    let mut c = FskGenCfg::new(kind);
    c.baud = if matches!(kind, FskKind::Autospec | FskKind::Spread) {
        68.5
    } else {
        96.0
    };
    c.shift = 400.0;
    c
}

pub struct FskGen {
    id: ModeId,
    g: LoopGen,
}

impl FskGen {
    pub fn new(id: ModeId, cfg: &FskGenCfg, opt: &LoopOpt) -> Self {
        FskGen {
            id,
            g: LoopGen::new(gen_fsk(cfg, TEST_TEXT), opt),
        }
    }
}

impl Generator for FskGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.g.generate(out);
    }
}

pub fn default_gen(id: ModeId, kind: FskKind) -> Box<dyn Generator> {
    let o = LoopOpt {
        rate: RATE24,
        snr_db: Some(20.0),
        ..LoopOpt::default()
    };
    Box::new(FskGen::new(id, &test_cfg(kind), &o))
}
