// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SITOR: CCIR 476 / ITU-R M.476 100 Bd FSK teletype with 170 Hz shift. SITOR-B (FEC, collective broadcast, NAVTEX)
//! text as it is received and NAVTEX messages; SITOR-A / AMTOR (ARQ) links monitored: both stations, the selective
//! call, repeats dropped by following the control signals, changes of direction. The tones, the polarity and the
//! character phase are found automatically. Port of core/src/sitor and the NAVTEX decoder of core/src/marine.
//! Input: 12 kHz complex; the FSK pair is searched anywhere in +-5 kHz (USB audio or a centred channel).

pub mod arq;
pub mod ccir476;
pub mod fsk;
pub mod navtex;

#[cfg(test)]
mod tests;

use crate::common::{RATE, Rng, add_noise, clean, db, push_text};
use rusty_air_sdr_core::{Complex32, Decode, Generator, ModeId, Receiver, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("sitor");

pub struct SitorReceiver {
    front: fsk::FskFront,
    fec: [navtex::FecDecoder; 2],
    arq: [arq::ArqMonitor; 2],
    bits: Vec<f32>,
    level: f32,
    decodes: u64,
    arq_text: String,
}

impl Default for SitorReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl SitorReceiver {
    pub fn new() -> SitorReceiver {
        SitorReceiver {
            front: fsk::FskFront::new(RATE, 170.0, 100.0),
            fec: [
                navtex::FecDecoder::new(false),
                navtex::FecDecoder::new(true),
            ],
            arq: [arq::ArqMonitor::new(false), arq::ArqMonitor::new(true)],
            bits: Vec::new(),
            level: -200.0,
            decodes: 0,
            arq_text: String::new(),
        }
    }

    fn navtex_decode(m: &navtex::NavtexMessage) -> Decode {
        let first = m
            .text
            .lines()
            .find(|l| !l.trim().is_empty())
            .unwrap_or("")
            .trim();
        Decode::new(ID, format!("NAVTEX {}: {}", m.header, first))
            .field("kind", "SITOR-B / NAVTEX")
            .field("header", &m.header)
            .field("station", m.station())
            .field("subject", navtex::subject_name(m.subject()))
            .field("complete", m.complete)
            .field("errors", m.errors)
            .field("text", &m.text)
    }
}

impl Receiver for SitorReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| clean(*v)).collect();
        let p = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
        self.level = db(p) as f32;
        self.bits.clear();
        self.front.process(&x, &mut self.bits);
        for &b in &self.bits {
            for d in self.fec.iter_mut() {
                d.push_bit(b);
            }
            for a in self.arq.iter_mut() {
                a.push_bit(b);
            }
        }
        // SITOR-B: the wrong polarity reads no valid words, so both go out (in the order of the polarities)
        for k in 0..2 {
            let chars = std::mem::take(&mut self.fec[k].chars);
            let s: String = chars
                .iter()
                .filter(|&&c| c != b'\r')
                .map(|&c| c as char)
                .collect();
            push_text(out, "SITOR-B", &s);
            for m in std::mem::take(&mut self.fec[k].messages) {
                out.decodes.push(Self::navtex_decode(&m));
                self.decodes += 1;
            }
        }
        // SITOR-A: FEC text also forms valid blocks now and then: the monitor is not heard while a SITOR-B decoder is locked
        let fec_on = self.fec.iter().any(|d| d.locked());
        for k in 0..2 {
            if fec_on {
                self.arq[k].text.clear();
                self.arq[k].events.clear();
                continue;
            }
            let t = std::mem::take(&mut self.arq[k].text);
            push_text(out, "SITOR-A", &t);
            self.arq_text.push_str(&t);
            crate::common::keep_tail(&mut self.arq_text, 4000);
            for e in std::mem::take(&mut self.arq[k].events) {
                push_text(out, "SITOR-A", &format!("\n[{e}]\n"));
                if e.contains("call to")
                    || e.contains("end of communication")
                    || e.contains("link lost")
                {
                    let mut d = Decode::new(ID, e.clone()).field("kind", "SITOR-A");
                    if !self.arq[k].selcall.is_empty() {
                        d = d.field("selcall", &self.arq[k].selcall);
                    }
                    if !e.contains("call to") && !self.arq_text.is_empty() {
                        d = d.field("text", std::mem::take(&mut self.arq_text));
                    }
                    out.decodes.push(d);
                    self.decodes += 1;
                }
            }
        }
    }
    fn status(&self) -> RxStatus {
        let k = if self.fec[1].valid_chars > self.fec[0].valid_chars {
            1
        } else {
            0
        };
        let q = if self.arq[1].stats.blocks > self.arq[0].stats.blocks {
            1
        } else {
            0
        };
        let a = &self.arq[q].stats;
        let info = self.front.info;
        RxStatus {
            locked: self.fec[k].locked() || a.locked,
            level_db: self.level,
            snr_db: info.found.then_some(info.snr_db as f32),
            text: if a.locked {
                format!(
                    "SITOR-A {}: {} blocks, {} new, {} repeats{}",
                    if q == 1 { "inverted" } else { "normal" },
                    a.blocks,
                    a.new_blocks,
                    a.repeats,
                    if self.arq[q].selcall.is_empty() {
                        String::new()
                    } else {
                        format!(", call {}", self.arq[q].selcall)
                    }
                )
            } else if info.found {
                format!(
                    "FSK at {:+.0} Hz; SITOR-B {} chars ({} valid, {} bad){}",
                    info.centre_hz,
                    self.fec[k].chars_out,
                    self.fec[k].valid_chars,
                    self.fec[k].bad_chars,
                    if k == 1 { ", inverted" } else { "" }
                )
            } else {
                "searching for 170 Hz FSK".into()
            },
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = SitorReceiver::new();
    }
}

/// NAVTEX demo messages (as the C++ marine test signal).
pub const NAVTEX_TEXT: &str = "ZCZC AA01\r\n260630 UTC OCT 26\r\nNAVAREA I WARNING 331\r\nBRITISH ISLES. ENGLISH CHANNEL.\r\nOFF DOVER TRAFFIC SEPARATION SCHEME\r\nDERELICT FISHING VESSEL ADRIFT IN 50-52.3N 001-24.8E.\r\nMARINERS ARE REQUESTED TO KEEP A SHARP LOOKOUT.\r\nNNNN\r\n";

/// Bits of a SITOR-B transmission: phasing, the text, phasing.
pub fn fec_bits(text: &str, idle_sec: f64) -> Vec<u8> {
    let idle = ((idle_sec * 100.0 / 14.0).round() as usize).max(20);
    let mut tok: Vec<Option<u8>> = vec![None; idle];
    tok.extend(ccir476::encode(text).into_iter().map(Some));
    tok.extend([None; 12]);
    ccir476::codes_to_bits(&ccir476::sitor_b_slots(&tok))
}

/// Continuous phase FSK of bits at 100 Bd (1 = the higher tone).
pub fn fsk_samples(bits: &[u8], rate: f64, centre: f64, amp: f32) -> Vec<Complex32> {
    let spb = rate / 100.0;
    let n = (bits.len() as f64 * spb) as usize;
    let mut ph = 0f64;
    (0..n)
        .map(|i| {
            let k = ((i as f64 / spb) as usize).min(bits.len() - 1);
            let f = centre + if bits[k] == 1 { 85.0 } else { -85.0 };
            ph = (ph + 2.0 * std::f64::consts::PI * f / rate) % (2.0 * std::f64::consts::PI);
            Complex32::new(amp * ph.cos() as f32, amp * ph.sin() as f32)
        })
        .collect()
}

/// The test signal: a NAVTEX message in SITOR-B, a pause, a SITOR-A link, a pause, again. FSK centred at 1700 Hz of
/// the upper sideband, 15 dB over the noise in 500 Hz.
pub struct SitorGen {
    loop_: Vec<Complex32>,
    pos: usize,
    noise: Rng,
    sigma: f32,
}

impl SitorGen {
    pub fn new(snr_db_500: f64, seed: u64) -> SitorGen {
        let amp = 0.1f32;
        let mut v = fsk_samples(&fec_bits(NAVTEX_TEXT, 3.0), RATE, 1700.0, amp);
        v.extend(vec![Complex32::default(); RATE as usize]);
        let cfg = arq::ArqGenCfg::default();
        v.extend(
            arq::gen_sitor_arq(&cfg, "QTC 1 MSG FOR MV NORTHERN STAR\nTKS 73\n")
                .iter()
                .map(|x| *x * amp),
        );
        v.extend(vec![Complex32::default(); RATE as usize]);
        SitorGen {
            loop_: v,
            pos: 0,
            noise: Rng::new(seed),
            sigma: crate::common::sigma_for((amp * amp) as f64, snr_db_500, 500.0, RATE),
        }
    }
}

impl Generator for SitorGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.loop_[self.pos];
            self.pos = (self.pos + 1) % self.loop_.len();
        }
        add_noise(out, self.sigma, &mut self.noise);
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(SitorReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(SitorGen::new(15.0, 1))
}
