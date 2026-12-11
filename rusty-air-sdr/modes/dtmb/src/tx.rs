// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMB transmitter model (symbol rate): transport stream packets -> scrambler -> BCH -> LDPC -> mapping (and interleaver) ->
//! frame body (system information, carrier interleaver, 3780 point inverse FFT) -> PN header. Used by the test signal and the
//! tests; nothing is transmitted.

use crate::defs::*;
use crate::fft::Fft;
use crate::ldpc::{ConvInterleaver, LdpcCode, Scrambler, bch_encode, ldpc_code};
use crate::map::map_symbols;
use rusty_air_sdr_core::Complex32;

/// Fills one 188 byte packet.
pub type TsSource = Box<dyn FnMut(&mut [u8; 188]) + Send>;

#[derive(Clone, Copy, Debug)]
pub struct TxConfig {
    pub header: Header,
    /// 3780: multi-carrier (OFDM body); 1: single carrier (the body is time domain: 36 system information symbols, then the data).
    pub carriers: usize,
    pub profile: Profile,
    /// PN phase rotation inside the super-frame (PN420, PN945).
    pub phase_rotate: bool,
    /// Frame number inside the super-frame at which the stream starts.
    pub first_frame: usize,
    /// Run the transmitter until the interleaver is full before the first frame that is returned.
    pub warm_up: bool,
}

impl Default for TxConfig {
    fn default() -> Self {
        TxConfig {
            header: Header::Pn945,
            carriers: 3780,
            profile: Profile::default(),
            phase_rotate: true,
            first_frame: 0,
            warm_up: true,
        }
    }
}

pub struct FrameTx {
    cfg: TxConfig,
    ts: TsSource,
    ldpc: &'static LdpcCode,
    fft: Fft,
    scr: Scrambler,
    pk_count: usize,
    frame: usize,
    coded: Vec<u8>,
    coded0: usize,
    sym_il: ConvInterleaver<Complex32>,
    bit_il: ConvInterleaver<u8>,
    carriers: Vec<Complex32>,
    si: [u8; SI_SYMBOLS],
}

impl FrameTx {
    pub fn new(cfg: TxConfig, ts: TsSource) -> Self {
        let mut cfg = cfg;
        if !profile_valid(&cfg.profile) {
            cfg.profile.rate = Rate::R08;
        }
        let d = interleaver_delay(&cfg.profile);
        let mut t = FrameTx {
            cfg,
            ts,
            ldpc: ldpc_code(cfg.profile.rate),
            fft: Fft::new(BODY),
            scr: Scrambler::default(),
            pk_count: 0,
            frame: cfg.first_frame,
            coded: Vec::new(),
            coded0: 0,
            sym_il: ConvInterleaver::new(d, false),
            bit_il: ConvInterleaver::new(d, false),
            carriers: vec![Complex32::new(0.0, 0.0); BODY],
            si: si_chips(si_index(&cfg.profile).unwrap_or(3)),
        };
        if cfg.warm_up {
            let frames = (51 * BRANCHES * d).div_ceil(DATA_SYMBOLS) + 1;
            let mut tmp = Vec::new();
            for _ in 0..frames {
                t.next_frame(&mut tmp);
            }
        }
        t
    }

    pub fn config(&self) -> &TxConfig {
        &self.cfg
    }

    pub fn frame_length(&self) -> usize {
        frame_length(self.cfg.header)
    }

    /// The 3780 carriers (physical order) of the frame produced last; for C=1 the 3780 body symbols.
    pub fn last_carriers(&self) -> &[Complex32] {
        &self.carriers
    }

    fn super_index(&self) -> usize {
        self.frame % self.cfg.header.info().frames_per_super
    }

    /// One LDPC codeword: its packets are scrambled (restarting every signal frame's worth of packets), cut into BCH blocks and
    /// encoded.
    fn encode_codeword(&mut self) {
        let p = self.cfg.profile;
        let n_pk = payload_bits(p.rate) / TS_BITS;
        let per_frame = packets_per_frame(&p);
        let mut payload = vec![0u8; payload_bits(p.rate)];
        let mut pkt = [0u8; 188];
        for k in 0..n_pk {
            (self.ts)(&mut pkt);
            if self.pk_count.is_multiple_of(per_frame) {
                self.scr.reset();
            }
            self.pk_count += 1;
            for i in 0..188 {
                for b in 0..8 {
                    payload[k * TS_BITS + i * 8 + b] =
                        ((pkt[i] >> (7 - b)) & 1) ^ self.scr.next_bit();
                }
            }
        }
        let nb = bch_blocks(p.rate);
        let mut info = vec![0u8; ldpc_info_bits(p.rate)];
        for b in 0..nb {
            bch_encode(&payload[b * BCH_K..], &mut info[b * BCH_N..(b + 1) * BCH_N]);
        }
        let sent = self.ldpc.encode(&info);
        if self.coded0 > LDPC_SENT * 4 {
            self.coded.drain(..self.coded0);
            self.coded0 = 0;
        }
        self.coded.extend_from_slice(&sent);
    }

    /// Replaces `out` with the symbols of the next signal frame: the header, then the 3780 body symbols (time domain).
    pub fn next_frame(&mut self, out: &mut Vec<Complex32>) {
        let map = self.cfg.profile.map;
        let nr = map == Mapping::Qam4Nr;
        let bps = bits_per_symbol(map);
        let need = if nr { DATA_SYMBOLS } else { DATA_SYMBOLS * bps };
        while self.coded.len() - self.coded0 < need {
            self.encode_codeword();
        }
        let bits = &self.coded[self.coded0..self.coded0 + need];
        let mut data = vec![Complex32::new(0.0, 0.0); DATA_SYMBOLS];
        if nr {
            // bit interleaver, then eight bits -> 16 bits (x0..x7, y0..y7) -> eight 4QAM symbols
            let mut il = vec![0u8; DATA_SYMBOLS];
            self.bit_il.process(bits, &mut il);
            let mut nb = vec![0u8; 2 * DATA_SYMBOLS];
            for g in 0..DATA_SYMBOLS / 8 {
                let mut x = 0u8;
                for i in 0..8 {
                    x = (x << 1) | il[g * 8 + i];
                }
                let y = nr_parity(x);
                for i in 0..8 {
                    nb[g * 16 + i] = (x >> (7 - i)) & 1;
                    nb[g * 16 + 8 + i] = (y >> (7 - i)) & 1;
                }
            }
            map_symbols(Mapping::Qam4, &nb, &mut data);
        } else {
            let mut mapped = vec![Complex32::new(0.0, 0.0); DATA_SYMBOLS];
            map_symbols(map, bits, &mut mapped);
            self.sym_il.process(&mapped, &mut data);
        }
        self.coded0 += need;
        let r = std::f32::consts::FRAC_1_SQRT_2;
        let hi = self.cfg.header.info();
        out.clear();
        out.resize(hi.length + BODY, Complex32::new(0.0, 0.0));
        let si_sym = |c: u8| {
            if c != 0 {
                Complex32::new(r, r)
            } else {
                Complex32::new(-r, -r)
            }
        };
        {
            let body = &mut out[hi.length..];
            if self.cfg.carriers == 1 {
                for s in 0..SI_SYMBOLS {
                    body[s] = si_sym(self.si[s]);
                }
                body[SI_SYMBOLS..].copy_from_slice(&data);
                self.carriers.copy_from_slice(body);
            } else {
                let pos = si_positions();
                let mut logical = vec![Complex32::new(0.0, 0.0); BODY];
                let mut is_si = vec![false; BODY];
                for (s, &p) in pos.iter().enumerate() {
                    is_si[p] = true;
                    logical[p] = si_sym(self.si[s]);
                }
                let mut di = 0;
                for l in 0..BODY {
                    if !is_si[l] {
                        logical[l] = data[di];
                        di += 1;
                    }
                }
                let cm = carrier_map();
                for l in 0..BODY {
                    self.carriers[cm[l] as usize] = logical[l];
                }
                body.copy_from_slice(&self.carriers);
                self.fft.inverse(body);
                let g = 1.0 / (BODY as f32).sqrt();
                body.iter_mut().for_each(|v| *v *= g);
            }
        }
        let phase = if self.cfg.phase_rotate {
            pn_phase(self.cfg.header, self.super_index())
        } else {
            0
        };
        let mut chips = [0i8; 945];
        pn_header(self.cfg.header, phase, &mut chips);
        let a = (hi.power_ratio / 2.0).sqrt() as f32;
        for n in 0..hi.length {
            out[n] = Complex32::new(a * chips[n] as f32, a * chips[n] as f32);
        }
        self.frame += 1;
    }
}
