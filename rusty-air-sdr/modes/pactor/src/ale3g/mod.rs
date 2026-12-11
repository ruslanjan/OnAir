// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! 3G-ALE (MIL-STD-188-141B Appendix C, the link setup of STANAG 4538), receive only: BW0 bursts (LE_Call,
//! LE_Handshake, LE_Notification, LE_Broadcast) and the traffic bursts BW1 to BW4 with datagram reassembly (port of
//! core/src/hfutil/hfu_ale3g.cpp and hfu_ale3gbw.cpp). Input: complex baseband at 24 kHz, the dial at 0 Hz, the 8-PSK
//! sub-carrier at +1800 Hz.

pub mod bw0;
pub mod common;
pub mod tables;
pub mod traffic;

use bw0::{Bw0Rx, Pdu};
use common::{Cf, FS, Front};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_mode_hfutil::common::{
    LoopGen, LoopOpt, RATE24, TEXT_MAX, keep_tail, level_db, push_text,
};
use traffic::TrafficRx;

pub const ID: ModeId = ModeId("3g_ale");
const EVENTS_MAX: usize = 200;

pub struct Ale3gReceiver {
    front: Front,
    y: Vec<Cf>,
    bw0: Bw0Rx,
    traffic: TrafficRx,
    level: f32,
    text: String,
    events: Vec<Vec<String>>,
    cfo: f64,
    snr: f64,
    n: u64,
    /// The lock: bursts with a good CRC, held for some seconds of input.
    lock_hold: rusty_air_sdr_core::lock::LockHold,
}

impl Default for Ale3gReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Ale3gReceiver {
    pub fn new() -> Self {
        Ale3gReceiver {
            front: Front::new(),
            y: Vec::new(),
            bw0: Bw0Rx::new(),
            traffic: TrafficRx::new(),
            level: -200.0,
            text: String::new(),
            events: Vec::new(),
            cfo: 0.0,
            snr: 0.0,
            n: 0,
            lock_hold: rusty_air_sdr_core::lock::LockHold::new(10.0),
        }
    }

    fn report(&mut self, p: Pdu, out: &mut RxOutput) {
        let line = format!(
            "{}{}: {} (SNR {:.0} dB, {:+.1} Hz)",
            p.typ,
            if p.crc_ok { "" } else { " (CRC bad)" },
            p.text,
            p.snr_db,
            p.cfo_hz
        );
        self.events.insert(
            0,
            vec![
                format!("{:.2}", self.n as f64 / FS),
                format!("BW{}", p.waveform),
                line,
            ],
        );
        self.events.truncate(EVENTS_MAX);
        self.cfo = p.cfo_hz;
        self.snr = p.snr_db;
        if !p.crc_ok {
            return;
        }
        let t = format!("{}: {}\n", p.typ, p.text);
        push_text(out, "rx", &t);
        self.text.push_str(&t);
        keep_tail(&mut self.text, TEXT_MAX);
        let mut d = Decode::new(ID, format!("{}: {}", p.typ, p.text))
            .field("type", &p.typ)
            .field("waveform", format!("BW{}", p.waveform))
            .field("text", &p.text)
            .field("snr_db", format!("{:.1}", p.snr_db))
            .field("cfo_hz", format!("{:+.1}", p.cfo_hz));
        if p.bits != 0 {
            d = d.field("bits_hex", format!("{:X}", p.bits));
        }
        if !p.data.is_empty() {
            d = d.field("data_hex", rusty_air_sdr_mode_hfutil::common::hex(&p.data));
        }
        out.decodes.push(d);
    }
}

impl Receiver for Ale3gReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.lock_hold.count(self.bw0.good + self.traffic.good, iq.len() as f64 / RATE24);
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        let mut changed = false;
        for c in iq.chunks(4096) {
            self.y.clear();
            self.front.process(c, &mut self.y);
            self.n += c.len() as u64;
            self.bw0.push(&self.y);
            self.traffic.push(&self.y);
            // BW0 and traffic bursts do not overlap, so their results come in the order of the bursts
            let mut v = std::mem::take(&mut self.bw0.out);
            v.append(&mut self.traffic.out);
            for p in v {
                self.report(p, out);
                changed = true;
            }
        }
        if changed {
            out.tables.push(TableOut {
                key: "events".into(),
                title: "3G-ALE bursts and PDUs (newest first)".into(),
                columns: vec!["time s".into(), "burst".into(), "PDU".into()],
                rows: self.events.clone(),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let bursts = self.bw0.bursts + self.traffic.bursts;
        let good = self.bw0.good + self.traffic.good;
        RxStatus {
            locked: self.lock_hold.locked(),
            level_db: self.level,
            snr_db: (bursts > 0).then_some(self.snr as f32),
            text: if bursts > 0 {
                format!("3G-ALE: {bursts} bursts, {good} PDUs, {:+.1} Hz", self.cfo)
            } else {
                "3G-ALE: searching".into()
            },
            decodes: good,
        }
    }

    fn reset(&mut self) {
        let events = std::mem::take(&mut self.events);
        *self = Ale3gReceiver {
            events,
            ..Ale3gReceiver::new()
        };
    }
}

pub const TEST_TEXT: &str =
    "ONAIR HF UTILITY TEST SIGNAL 12345 THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

/// The C++ test sequence: a call, the handshake and its answer, then traffic management and a short LDL transfer
/// (TM_REQUEST, TM_CONFIRM, LDL_DATA, LDL_ACK, TM_TERM), with gaps.
pub fn test_burst() -> Vec<Cf> {
    let mut x = Vec::new();
    for pdu in [
        bw0::le_call(5, 2, 17, 3),
        bw0::le_handshake(bw0::link_id((17 << 5) | 3, (5 << 5) | 3), 2, 12),
        bw0::le_notification(0, 5, 3),
    ] {
        x.extend(bw0::gen_bw0(pdu, 0.2, 0.2));
    }
    let d = &TEST_TEXT.as_bytes()[..TEST_TEXT.len().min(64)];
    let a = (5 << 5) | 3;
    let b = (17 << 5) | 3;
    for s in [
        traffic::gen_bw1(traffic::tm_pdu(0, 2, a, b, 7), 0.2, 0.2),
        traffic::gen_bw1(traffic::tm_pdu(1, 3, b, a, 7), 0.2, 0.2),
        traffic::gen_bw3(
            &traffic::ldl_packet(d, 64, traffic::seq_only(d.len() as u32)),
            64,
            0,
            0.2,
            0.2,
        ),
        traffic::gen_bw4(3, 0.2, 0.2),
        traffic::gen_bw1(traffic::tm_pdu(2, 3, b, a, 0), 0.2, 0.2),
    ] {
        x.extend(s);
    }
    x
}

pub struct Ale3gGen(LoopGen);

impl Ale3gGen {
    pub fn new(opt: &LoopOpt) -> Self {
        Ale3gGen(LoopGen::new(test_burst(), opt))
    }
}

impl Generator for Ale3gGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

pub fn default_opt() -> LoopOpt {
    LoopOpt {
        rate: RATE24,
        snr_db: Some(20.0),
        gap_sec: 0.5,
        ..LoopOpt::default()
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(Ale3gReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(Ale3gGen::new(&default_opt()))
}

#[cfg(test)]
mod tests;
