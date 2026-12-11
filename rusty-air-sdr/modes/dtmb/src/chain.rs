// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMB channel decoder: the data symbols of every signal frame in, transport stream packets out.
//! de-interleaver (symbols, or bits for 4QAM-NR) -> soft demapper (-> NR decoder) -> codeword alignment -> LDPC -> BCH ->
//! descrambler. The codewords waiting are decoded in parallel (rayon) and come out in order.

use crate::defs::*;
use crate::ldpc::{
    ConvInterleaver, LdpcCode, LdpcDecoder, Scrambler, bch_decode, ldpc_code, nr_soft_decode,
};
use crate::map::demap_block;
use rusty_air_sdr_core::Complex32;
use rayon::prelude::*;

const MAX_ITER: u32 = 60;
const SEARCH_ITER: u32 = 20;
const SEARCH_EVERY: u32 = 16;
const THROTTLE_AFTER: u32 = 24;
const PROBE_EVERY: u64 = 8;
const ALPHA: f32 = 0.6;
/// Codewords that wait before they are decoded at the latest.
pub const BATCH: usize = 96;

#[derive(Clone, Copy, Debug, Default)]
pub struct ChainStats {
    /// Codewords decoded, failed (LDPC, BCH or sync bytes), not tried (after a long run of failures only every eighth is).
    pub cw_ok: u64,
    pub cw_bad: u64,
    pub cw_skipped: u64,
    pub packets: u64,
    pub iter_sum: u64,
    pub bch_corrected: u64,
    pub last_iter_avg: f64,
}

struct Job {
    llr: Vec<f32>,
    group_index: usize,
    skipped: bool,
}

#[derive(Default)]
struct Outcome {
    ok: bool,
    skipped: bool,
    iterations: u32,
    bch_corrected: u32,
    packets: Vec<u8>,
}

#[derive(Clone, Copy, Default)]
struct SymVar {
    s: Complex32,
    v: f32,
}

pub struct FecChain {
    prof: Profile,
    code: &'static LdpcCode,
    per_frame: usize,
    pk_cw: usize,
    cw_per_group: usize,
    secs_per_cw: f64,
    descr: Vec<u8>,
    frames: u64,
    primed: u64,
    aligned: bool,
    search_wait: u32,
    fail_run: u32,
    llr: Vec<f32>,
    llr0: usize,
    cw_index: u64,
    bit_de: ConvInterleaver<f32>,
    sym_de: ConvInterleaver<SymVar>,
    sync_dec: LdpcDecoder,
    jobs: Vec<Job>,
    decoders: Vec<LdpcDecoder>,
    st: ChainStats,
    pending_secs: f64,
    scratch_in: Vec<SymVar>,
    scratch_de: Vec<SymVar>,
}

impl FecChain {
    pub fn new(p: Profile, h: Header, sym_rate: f64) -> FecChain {
        let code = ldpc_code(p.rate);
        let d = interleaver_delay(&p);
        let per_frame = packets_per_frame(&p);
        let mut s = Scrambler::default();
        let descr = (0..per_frame * TS_BITS).map(|_| s.next_bit()).collect();
        let sym_de = ConvInterleaver::new(d, true);
        let primed = sym_de.total_delay().div_ceil(DATA_SYMBOLS) as u64;
        let mut c = FecChain {
            prof: p,
            code,
            per_frame,
            pk_cw: payload_bits(p.rate) / TS_BITS,
            cw_per_group: codewords_per_group(p.map),
            secs_per_cw: frame_seconds(h, sym_rate) * frames_per_group(p.map) as f64
                / codewords_per_group(p.map) as f64,
            descr,
            frames: 0,
            primed,
            aligned: false,
            search_wait: 0,
            fail_run: 0,
            llr: Vec::new(),
            llr0: 0,
            cw_index: 0,
            bit_de: ConvInterleaver::new(d, true),
            sym_de,
            sync_dec: LdpcDecoder::new(code),
            jobs: Vec::new(),
            decoders: Vec::new(),
            st: ChainStats::default(),
            pending_secs: 0.0,
            scratch_in: Vec::new(),
            scratch_de: Vec::new(),
        };
        c.reset();
        c
    }

    pub fn profile(&self) -> Profile {
        self.prof
    }

    pub fn stats(&self) -> ChainStats {
        self.st
    }

    pub fn aligned(&self) -> bool {
        self.aligned
    }

    /// Frames until the de-interleaver has let its start-up contents through.
    pub fn frames_until_primed(&self) -> u64 {
        self.primed.saturating_sub(self.frames)
    }

    /// Forget the stream.
    pub fn reset(&mut self) {
        self.jobs.clear();
        self.pending_secs = 0.0;
        self.sym_de.reset(SymVar {
            s: Complex32::new(0.0, 0.0),
            v: 1e30,
        });
        self.bit_de.reset(0.0);
        self.frames = 0;
        self.aligned = false;
        self.search_wait = 0;
        self.fail_run = 0;
        self.llr.clear();
        self.llr0 = 0;
        self.cw_index = 0;
    }

    fn llr_frame(&mut self, sym: &[Complex32], var: &[f32]) -> Vec<f32> {
        let m = self.prof.map;
        if m == Mapping::Qam4Nr {
            let mut raw = vec![0f32; 2 * DATA_SYMBOLS];
            demap_block(Mapping::Qam4, sym, var, &mut raw);
            let mut info = vec![0f32; DATA_SYMBOLS];
            for g in 0..DATA_SYMBOLS / 8 {
                nr_soft_decode(&raw[g * 16..g * 16 + 16], &mut info[g * 8..g * 8 + 8]);
            }
            let mut out = vec![0f32; DATA_SYMBOLS];
            self.bit_de.process(&info, &mut out);
            return out;
        }
        self.scratch_in.clear();
        self.scratch_in
            .extend(sym.iter().zip(var.iter()).map(|(&s, &v)| SymVar { s, v }));
        self.scratch_de.resize(DATA_SYMBOLS, SymVar::default());
        self.sym_de.process(&self.scratch_in, &mut self.scratch_de);
        let xs: Vec<Complex32> = self.scratch_de.iter().map(|x| x.s).collect();
        let vs: Vec<f32> = self.scratch_de.iter().map(|x| x.v).collect();
        let mut out = vec![0f32; DATA_SYMBOLS * bits_per_symbol(m)];
        demap_block(m, &xs, &vs, &mut out);
        out
    }

    fn append(&mut self, l: Vec<f32>) {
        if self.llr0 > 0 && self.llr0 > self.llr.len() / 2 {
            self.llr.drain(..self.llr0);
            self.llr0 = 0;
        }
        self.llr.extend_from_slice(&l);
    }

    /// The 3744 data symbols of a signal frame in transmit order (unit power scale) with the noise variance of each.
    pub fn push_frame(&mut self, sym: &[Complex32], var: &[f32]) {
        if sym.len() < DATA_SYMBOLS || var.len() < DATA_SYMBOLS {
            return;
        }
        let l = self.llr_frame(&sym[..DATA_SYMBOLS], &var[..DATA_SYMBOLS]);
        self.frames += 1;
        if self.frames <= self.primed {
            return;
        }
        self.append(l);
        if !self.aligned {
            self.try_search();
        }
        if self.aligned {
            self.dispatch();
        }
    }

    /// A frame went missing: erasures through the de-interleaver.
    pub fn skip_frame(&mut self) {
        let s = vec![Complex32::new(0.0, 0.0); DATA_SYMBOLS];
        let v = vec![1e30f32; DATA_SYMBOLS];
        let l = self.llr_frame(&s, &v);
        self.frames += 1;
        if self.frames <= self.primed {
            return;
        }
        self.append(l);
        if self.aligned {
            self.dispatch();
        }
    }

    /// 4QAM, 16QAM, 64QAM: a codeword boundary is a frame boundary. 4QAM-NR and 32QAM: a group of two frames holds whole
    /// codewords, and which frame starts a group is found by decoding at both positions.
    fn try_search(&mut self) {
        let frame_bits = if self.prof.map == Mapping::Qam4Nr {
            DATA_SYMBOLS
        } else {
            DATA_SYMBOLS * bits_per_symbol(self.prof.map)
        };
        if frames_per_group(self.prof.map) == 1 {
            self.aligned = true;
            return;
        }
        let have = self.llr.len() - self.llr0;
        if have < frame_bits + LDPC_SENT {
            return;
        }
        if self.search_wait > 0 {
            self.search_wait -= 1;
            self.llr0 += frame_bits;
            return;
        }
        self.search_wait = SEARCH_EVERY;
        let mut info = vec![0u8; self.code.info_bits()];
        for phase in 0..2 {
            let off = self.llr0 + phase * frame_bits;
            if self.llr.len() < off + LDPC_SENT {
                continue;
            }
            let r = self.sync_dec.decode(
                &self.llr[off..off + LDPC_SENT],
                &mut info,
                SEARCH_ITER,
                ALPHA,
            );
            if r.ok {
                self.llr0 = off;
                self.aligned = true;
                self.cw_index = 0;
                return;
            }
        }
        self.llr0 += frame_bits;
    }

    fn dispatch(&mut self) {
        while self.llr.len() - self.llr0 >= LDPC_SENT {
            let idx = self.cw_index;
            self.cw_index += 1;
            let skipped = self.fail_run >= THROTTLE_AFTER && !idx.is_multiple_of(PROBE_EVERY);
            let llr = if skipped {
                Vec::new()
            } else {
                self.llr[self.llr0..self.llr0 + LDPC_SENT].to_vec()
            };
            self.llr0 += LDPC_SENT;
            self.jobs.push(Job {
                llr,
                group_index: (idx % self.cw_per_group as u64) as usize,
                skipped,
            });
        }
    }

    /// Codewords waiting to be decoded.
    pub fn pending(&self) -> usize {
        self.jobs.len()
    }

    fn after_ldpc(&self, group_index: usize, info: &mut [u8], r: &mut Outcome) {
        let nb = bch_blocks(self.prof.rate);
        let mut bits = vec![0u8; nb * BCH_K];
        for b in 0..nb {
            let w = &mut info[b * BCH_N..(b + 1) * BCH_N];
            let s = bch_decode(w);
            if s < 0 {
                return;
            }
            r.bch_corrected += s as u32;
            bits[b * BCH_K..(b + 1) * BCH_K].copy_from_slice(&w[..BCH_K]);
        }
        let mut packets = vec![0u8; self.pk_cw * 188];
        for k in 0..self.pk_cw {
            let gi = group_index * self.pk_cw + k;
            let base = (gi % self.per_frame) * TS_BITS;
            let p = &mut packets[k * 188..(k + 1) * 188];
            for i in 0..188 {
                let mut v = 0u8;
                for b in 0..8 {
                    v = (v << 1) | (bits[k * TS_BITS + i * 8 + b] ^ self.descr[base + i * 8 + b]);
                }
                p[i] = v;
            }
            if p[0] != 0x47 {
                return;
            }
        }
        r.packets = packets;
        r.ok = true;
    }

    fn decode_job(&self, j: &Job, dec: &mut LdpcDecoder) -> Outcome {
        let mut r = Outcome {
            skipped: j.skipped,
            ..Default::default()
        };
        if j.skipped {
            return r;
        }
        let mut info = vec![0u8; self.code.info_bits()];
        let lr = dec.decode(&j.llr, &mut info, MAX_ITER, ALPHA);
        r.iterations = lr.iterations;
        if lr.ok {
            self.after_ldpc(j.group_index, &mut info, &mut r);
        }
        r
    }

    /// Decodes the waiting codewords (in parallel) and returns them in order: the packets of a good one, None for one that
    /// failed or was not tried.
    pub fn flush(&mut self) -> Vec<Option<Vec<u8>>> {
        let mut out = Vec::new();
        if self.jobs.is_empty() {
            return out;
        }
        let jobs = std::mem::take(&mut self.jobs);
        let mut decs = std::mem::take(&mut self.decoders);
        let k = rayon::current_num_threads().clamp(1, 16);
        while decs.len() < k {
            decs.push(LdpcDecoder::new(self.code));
        }
        let chunk = jobs.len().div_ceil(k).max(1);
        let this = &*self;
        let res: Vec<Outcome> = jobs
            .par_chunks(chunk)
            .zip(decs.par_iter_mut())
            .flat_map_iter(|(js, dec)| {
                js.iter()
                    .map(|j| this.decode_job(j, dec))
                    .collect::<Vec<_>>()
            })
            .collect();
        self.decoders = decs;
        for r in res {
            if r.skipped {
                self.st.cw_skipped += 1;
            } else if r.ok {
                self.st.cw_ok += 1;
                self.st.packets += self.pk_cw as u64;
                self.st.iter_sum += r.iterations as u64;
                self.fail_run = 0;
            } else {
                self.st.cw_bad += 1;
                self.st.iter_sum += r.iterations as u64;
                self.fail_run += 1;
            }
            self.st.bch_corrected += r.bch_corrected as u64;
            if !r.skipped {
                self.st.last_iter_avg = 0.9 * self.st.last_iter_avg + 0.1 * r.iterations as f64;
            }
            self.pending_secs += self.secs_per_cw;
            if r.ok {
                out.push(Some(r.packets));
                self.pending_secs = 0.0;
            } else {
                out.push(None);
            }
        }
        out
    }
}
