// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAPP receiver for the engine (`core/src/kapp/kapp_live.cpp`): bursts from the burst receiver, the message layer per callsign, one decode per
//! complete message (repeats within 120 s dropped). It only listens: it sends no acknowledgement.

use super::burst::{BurstRx, RxBurst};
use super::frame::{self, Assembly, RATE};
use num_complex::Complex32;
use rusty_air_sdr_core::{Decode, ImageOut, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::BTreeMap;

pub const ID: ModeId = ModeId("kapp");
const PARTIAL_TIMEOUT_S: f64 = 30.0;
const REPEAT_WINDOW_S: f64 = 120.0;
const MAX_PARTIAL: usize = 16;

struct Partial {
    asm: Assembly,
    last: f64,
}

pub struct KappRx {
    rx: BurstRx,
    samples: u64,
    partial: BTreeMap<String, Partial>,
    done: Vec<(u64, f64)>,
    status: RxStatus,
    last_burst: f64,
    profile_bursts: [u64; 9],
    messages: u64,
    acks: u64,
    repeats: u64,
    bursts: Vec<RxBurst>,
}

impl Default for KappRx {
    fn default() -> Self {
        Self::new()
    }
}

fn fnv(call: &str, m: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in call.as_bytes().iter().chain([0u8].iter()).chain(m) {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x100_0000_01b3);
    }
    h
}

/// Printable preview of up to 160 bytes and whether the content looks binary.
pub fn preview(m: &[u8]) -> (String, bool) {
    let n = m.len().min(160);
    let mut odd = 0;
    let s = m[..n]
        .iter()
        .map(|&c| match c {
            0x20..0x7F => c as char,
            b'\n' | b'\r' | b'\t' => ' ',
            _ => {
                odd += 1;
                '.'
            }
        })
        .collect();
    (s, n > 0 && odd * 10 > n)
}

/// A constellation picture of equalised symbols.
pub fn constellation(key: &str, title: String, syms: &[Complex32]) -> ImageOut {
    const W: usize = 160;
    let mut rgba = vec![0u8; W * W * 4];
    for px in rgba.chunks_mut(4) {
        px.copy_from_slice(&[16, 16, 24, 255]);
    }
    for i in 0..W {
        for &(x, y) in &[(i, W / 2), (W / 2, i)] {
            rgba[(y * W + x) * 4..(y * W + x) * 4 + 3].copy_from_slice(&[60, 60, 70]);
        }
    }
    let sc = W as f32 / 3.2;
    for s in syms {
        let x = (W as f32 / 2.0 + s.re * sc).round();
        let y = (W as f32 / 2.0 - s.im * sc).round();
        if x >= 0.0 && y >= 0.0 && (x as usize) < W && (y as usize) < W {
            let o = (y as usize * W + x as usize) * 4;
            rgba[o..o + 3].copy_from_slice(&[255, 200, 90]);
        }
    }
    ImageOut {
        key: key.into(),
        title,
        width: W as u32,
        height: W as u32,
        rgba,
        partial: false,
    }
}

impl KappRx {
    pub fn new() -> Self {
        KappRx {
            rx: BurstRx::new(),
            samples: 0,
            partial: BTreeMap::new(),
            done: Vec::new(),
            status: RxStatus::default(),
            last_burst: -1e9,
            profile_bursts: [0; 9],
            messages: 0,
            acks: 0,
            repeats: 0,
            bursts: Vec::new(),
        }
    }

    fn now(&self) -> f64 {
        self.samples as f64 / RATE
    }

    fn on_burst(&mut self, b: &RxBurst, out: &mut RxOutput) {
        let t = self.now();
        self.last_burst = t;
        let Some(p) = frame::profile(b.profile) else {
            return;
        };
        self.status.snr_db = Some(b.snr_db);
        self.status.text = format!(
            "{} from {}: {} of {} blocks, Es/N0 {:.1} dB, offset {:+.0} Hz",
            p.describe(),
            b.callsign,
            b.blocks_ok(),
            b.n_blocks,
            b.snr_db,
            b.cfo_hz
        );
        out.images.push(constellation(
            "kapp_constellation",
            format!("KAPP {} constellation", p.describe()),
            &b.symbols,
        ));
        if b.is_ack() {
            self.acks += 1;
            if let Some((snr, ok)) = b
                .block_ok
                .first()
                .filter(|&&o| o)
                .and_then(|_| frame::decode_ack_payload(&b.payload))
            {
                self.status.decodes += 1;
                out.decodes.push(
                    Decode::new(
                        ID,
                        format!(
                            "ACK from {} for burst {}: {ok} blocks, SNR {snr:.0} dB",
                            b.callsign, b.seq
                        ),
                    )
                    .field("type", "ack")
                    .field("from", &b.callsign)
                    .field("seq", b.seq),
                );
            }
            return;
        }
        self.profile_bursts[b.profile] += 1;
        if b.blocks_ok() == 0 {
            return;
        }
        if !self.partial.contains_key(&b.callsign) && self.partial.len() >= MAX_PARTIAL {
            // the oldest partial message makes room
            if let Some(k) = self
                .partial
                .iter()
                .min_by(|a, c| a.1.last.total_cmp(&c.1.last))
                .map(|(k, _)| k.clone())
            {
                self.partial.remove(&k);
            }
        }
        let e = self
            .partial
            .entry(b.callsign.clone())
            .or_insert_with(|| Partial {
                asm: Assembly::default(),
                last: t,
            });
        e.last = t;
        let bp = p.payload_bytes;
        for (i, ok) in b.block_ok.iter().enumerate() {
            if !ok || (i + 1) * bp > b.payload.len() {
                continue;
            }
            if let Some((off, last, d)) = frame::unpack_arq_block(&b.payload[i * bp..(i + 1) * bp])
            {
                e.asm.add(off, last, d);
            }
        }
        if !e.asm.complete() {
            return;
        }
        let msg = e.asm.message().to_vec();
        self.partial.remove(&b.callsign);
        let h = fnv(&b.callsign, &msg);
        self.done.retain(|d| t - d.1 <= REPEAT_WINDOW_S);
        if self.done.iter().any(|d| d.0 == h) {
            self.repeats += 1;
            return;
        }
        self.done.push((h, t));
        self.messages += 1;
        self.status.decodes += 1;
        let (text, binary) = preview(&msg);
        out.decodes.push(
            Decode::new(
                ID,
                format!(
                    "{}: {}",
                    b.callsign,
                    if binary {
                        format!("{} bytes (binary)", msg.len())
                    } else {
                        text.clone()
                    }
                ),
            )
            .field("type", "message")
            .field("from", &b.callsign)
            .field("bytes", msg.len())
            .field("profile", p.describe())
            .field("snr_db", format!("{:.1}", b.snr_db))
            .field("offset_hz", format!("{:+.0}", b.cfo_hz))
            .field("text", text),
        );
        self.table(out);
    }

    fn table(&self, out: &mut RxOutput) {
        let s = &self.rx.stats;
        let rows = vec![
            vec!["Preamble detections".into(), s.detections.to_string()],
            vec![
                "Headers OK / failed".into(),
                format!("{} / {}", s.header_ok, s.header_fail),
            ],
            vec!["Bursts".into(), s.bursts.to_string()],
            vec![
                "Blocks OK / bad".into(),
                format!("{} / {}", s.blocks_ok, s.blocks_bad),
            ],
            vec![
                "Messages / repeats".into(),
                format!("{} / {}", self.messages, self.repeats),
            ],
            vec!["ACK bursts".into(), self.acks.to_string()],
            vec!["Partial messages".into(), self.partial.len().to_string()],
        ];
        out.tables.push(TableOut {
            key: "kapp_stats".into(),
            title: "KAPP".into(),
            columns: vec!["Count".into(), "Value".into()],
            rows,
        });
    }
}

impl Receiver for KappRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let p: f32 = iq.iter().map(|v| v.norm_sqr()).sum::<f32>() / iq.len() as f32;
        if p.is_finite() {
            self.status.level_db = 10.0 * p.max(1e-12).log10();
        }
        self.samples += iq.len() as u64;
        let mut bursts = std::mem::take(&mut self.bursts);
        self.rx.feed(iq, &mut bursts);
        for b in bursts.drain(..) {
            self.on_burst(&b, out);
        }
        self.bursts = bursts;
        let t = self.now();
        self.partial.retain(|_, v| t - v.last <= PARTIAL_TIMEOUT_S);
        self.status.locked = t - self.last_burst <= 5.0;
    }

    fn status(&self) -> RxStatus {
        self.status.clone()
    }

    fn reset(&mut self) {
        let d = self.status.decodes;
        *self = KappRx::new();
        self.status.decodes = d;
    }
}
