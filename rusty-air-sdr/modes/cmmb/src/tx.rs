// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CMMB (GY/T 220.1-2006): the transmitter model, for the test signal. Payload bytes -> RS and byte
//! interleaving (5.1) -> LDPC (5.2) -> bit interleaving (5.3) -> constellation mapping (5.4) -> the carriers
//! of the slot with the pilots (5.5) -> scrambler (5.6) -> OFDM (5.7) -> the beacon and the 53 symbols (4.3).

use crate::defs::*;
use crate::fec::{bit_il_pos, byte_interleave, rs_encode};
use crate::ldpc::LdpcCode;
use rusty_air_sdr_core::Complex32;
use rayon::prelude::*;
use rustfft::FftPlanner;

/// A source of payload bytes: appends some bytes (for example one 188 byte TS packet) on every call.
pub type PayloadSource = Box<dyn FnMut(&mut Vec<u8>) + Send>;

fn inverse_transform(a: &mut [Complex32]) {
    let n = a.len();
    let mut p = FftPlanner::<f32>::new();
    p.plan_fft_inverse(n).process(a);
    let s = 1.0 / n as f32;
    for v in a.iter_mut() {
        *v *= s;
    }
}

/// The window of (9): rising cosine over the leading guard interval, falling over the trailing one.
fn window_at(t: usize, len: usize) -> f32 {
    use std::f64::consts::PI;
    if t <= GI {
        (0.5 * (1.0 - (PI * t as f64 / GI as f64).cos())) as f32
    } else if t >= len - GI {
        (0.5 * (1.0 - (PI * (len - t) as f64 / GI as f64).cos())) as f32
    } else {
        1.0
    }
}

/// 4.3.4: one windowed segment (leading guard ++ cyclic prefix ++ body ++ trailing guard) added into the slot.
fn add_segment(slot: &mut [Complex32], start: usize, body: &[Complex32], cp: usize, len: usize) {
    let t0 = body.len();
    let lead = t0 - cp - GI;
    for t in 0..len {
        let v = if t < GI {
            body[lead + t]
        } else if t < GI + cp {
            body[t0 - cp + t - GI]
        } else if t < GI + cp + t0 {
            body[t - GI - cp]
        } else {
            body[t - GI - cp - t0]
        };
        slot[start + t] += v * window_at(t, len);
    }
}

/// Builds the 250000 samples (10 MHz) of every slot.
pub struct FrameTx {
    cfg: TxConfig,
    src: PayloadSource,
    payload: Vec<u8>,
    block: Vec<u8>,
    half: usize,
    slot_index: usize,
    tail: [Complex32; GI],
    txid_body: Vec<Complex32>,
    sync_body: Vec<Complex32>,
    fft: std::sync::Arc<dyn rustfft::Fft<f32>>,
    /// The 53 * 3076 carriers of the last slot, before the scrambler.
    pub carriers: Vec<Complex32>,
}

impl FrameTx {
    pub fn new(cfg: TxConfig, src: PayloadSource) -> FrameTx {
        let txid = txid_sequence(cfg.txid);
        let mut txid_body = vec![Complex32::new(0.0, 0.0); TXID_BODY];
        for (i, v) in txid_body.iter_mut().enumerate() {
            let x = if (1..=95).contains(&i) {
                1.0 - 2.0 * txid[i - 1] as f32
            } else if i >= 160 {
                1.0 - 2.0 * txid[i - 65] as f32
            } else {
                0.0
            };
            *v = Complex32::new(x, 0.0);
        }
        inverse_transform(&mut txid_body);
        let mut xb: Vec<Complex32> = sync_sequence()
            .iter()
            .map(|&c| Complex32::new(c as f32, 0.0))
            .collect();
        inverse_transform(&mut xb);
        let mut sync_body = xb.clone();
        sync_body.extend_from_slice(&xb);
        FrameTx {
            cfg,
            src,
            payload: Vec::new(),
            block: Vec::new(),
            half: 0,
            slot_index: 0,
            tail: [Complex32::new(0.0, 0.0); GI],
            txid_body,
            sync_body,
            fft: FftPlanner::<f32>::new().plan_fft_inverse(FFT),
            carriers: Vec::new(),
        }
    }

    pub fn config(&self) -> &TxConfig {
        &self.cfg
    }

    /// 5.1: the byte interleaver block (MI x 240): the payload fills the information region column by
    /// column, every row is one RS codeword, the block leaves column by column.
    fn build_block(&mut self) {
        let mi = self.cfg.mi();
        let k = self.cfg.rs.info_bytes();
        let need = mi * k;
        let mut guard = 0;
        while self.payload.len() < need {
            let before = self.payload.len();
            (self.src)(&mut self.payload);
            if self.payload.len() == before {
                guard += 1;
                if guard > 4 {
                    self.payload.resize(need, 0);
                }
            }
        }
        let mut rows = vec![0u8; mi * 240];
        let mut info = vec![0u8; k];
        for r in 0..mi {
            for (j, b) in info.iter_mut().enumerate() {
                *b = self.payload[j * mi + r];
            }
            let mut cw = [0u8; 240];
            rs_encode(self.cfg.rs, &info, &mut cw);
            rows[r * 240..(r + 1) * 240].copy_from_slice(&cw);
        }
        self.payload.drain(..need);
        self.block = vec![0u8; mi * 240];
        byte_interleave(mi, &rows, &mut self.block);
    }

    /// The samples of the next slot (250000 of them).
    pub fn next_slot(&mut self, out: &mut Vec<Complex32>) {
        let cfg = self.cfg;
        let bps = cfg.modulation.bits();
        let slot_bytes = cfg.slot_bytes();
        if self.half == 0 {
            self.build_block();
        }
        let bytes = &self.block[self.half * slot_bytes..(self.half + 1) * slot_bytes];
        self.half ^= 1;

        // 5.2: 15 * bps codewords; the bits of a byte are taken least significant first
        let k = cfg.rate.info_bits();
        let code = LdpcCode::get(cfg.rate);
        let ncw = cfg.codewords();
        let mut coded = vec![0u8; ncw * LDPC_N];
        coded
            .par_chunks_mut(LDPC_N)
            .enumerate()
            .for_each(|(c, cw)| {
                let info: Vec<u8> = (0..k)
                    .map(|j| {
                        let i = c * k + j;
                        (bytes[i >> 3] >> (i & 7)) & 1
                    })
                    .collect();
                code.encode(&info, cw);
            });
        // 5.3: bps blocks of 384 x 360 bits
        let mut il = vec![0u8; coded.len()];
        for b in 0..bps {
            let base = b * PAYLOAD_CARRIERS;
            for i in 0..PAYLOAD_CARRIERS {
                il[base + bit_il_pos(i)] = coded[base + i];
            }
        }
        // 5.4
        let pts = cfg.modulation.points();
        let symbols: Vec<Complex32> = (0..PAYLOAD_CARRIERS)
            .map(|s| {
                let mut l = 0usize;
                for kk in 0..bps {
                    l |= (il[s * bps + kk] as usize) << kk;
                }
                pts[l]
            })
            .collect();
        // 5.5.1: the transmission indication information
        let info_bits = TxInfo {
            slot_number: ((cfg.first_slot + self.slot_index) % FRAME_SLOTS) as u8,
            byte_interleaver_sync: self.slot_index.is_multiple_of(2),
            config_change: false,
        }
        .to_bits();
        // 5.5: the carriers
        let map = carrier_map();
        let bpsk = Modulation::Bpsk.points();
        self.carriers.clear();
        self.carriers
            .resize(SLOT_CARRIERS, Complex32::new(0.0, 0.0));
        for n in 0..SYMBOLS {
            let kind = &map.kind[n % 2];
            let mut data = 0;
            for i in 0..VALID {
                let v = match kind[i] {
                    1 => Complex32::new(1.0, 0.0),
                    2 => {
                        let b = map.txinfo_bit[i];
                        bpsk[(b >= 0 && info_bits[b as usize]) as usize]
                    }
                    _ => {
                        let p = n * DATA_PER_SYMBOL + data;
                        data += 1;
                        if p < PAYLOAD_CARRIERS {
                            symbols[p]
                        } else {
                            Complex32::new(0.0, 0.0)
                        }
                    }
                };
                self.carriers[n * VALID + i] = v;
            }
        }
        // 4.3.4: the slot
        let mut slot = vec![Complex32::new(0.0, 0.0); SLOT_SAMPLES + GI + 8];
        for i in 0..GI {
            slot[i] += self.tail[i];
        }
        add_segment(&mut slot, 0, &self.txid_body, TXID_CP, TXID_WINDOW);
        add_segment(&mut slot, TXID_WINDOW - GI, &self.sync_body, 0, SYNC_WINDOW);
        // 5.6 and 5.7
        let pn = scrambler(cfg.scrambler);
        let mut bins = vec![Complex32::new(0.0, 0.0); FFT];
        for n in 0..SYMBOLS {
            bins.fill(Complex32::new(0.0, 0.0));
            for i in 0..VALID {
                let j = n * VALID + i;
                bins[carrier_bin(i)] = self.carriers[j] * pn[j];
            }
            self.fft.process(&mut bins);
            for v in bins.iter_mut() {
                *v *= 1.0 / FFT as f32;
            }
            add_segment(
                &mut slot,
                FIRST_SYMBOL + OFDM_STEP * n,
                &bins,
                OFDM_CP,
                OFDM_WINDOW,
            );
        }
        self.tail
            .copy_from_slice(&slot[SLOT_SAMPLES..SLOT_SAMPLES + GI]);
        out.extend_from_slice(&slot[..SLOT_SAMPLES]);
        self.slot_index += 1;
    }
}
