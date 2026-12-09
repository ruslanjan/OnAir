// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HamdrmGen {
    pub fn new(mut c: TxConfig, file: Vec<u8>) -> Self {
        c.mode = c.mode.min(2);
        c.occ = c.occ.min(1);
        c.qam = c.qam.min(2);
        c.prot = c.prot.min(1);
        c.repeats = c.repeats.max(1);
        let l = Layout::new(c.mode, c.occ, c.qam, c.prot);
        let seg_bytes = l.payload.saturating_sub(GROUP_HEADER + GROUP_CRC).max(1);
        let n_seg = file.len().div_ceil(seg_bytes).min(MAX_SEGMENTS);
        let k = l.g.width();
        HamdrmGen {
            fft: crate::common::FftC::new(l.g.tu),
            amp: (0.35 * (2.0 / k as f64).sqrt()) as f32,
            pending_silence: (c.lead_sec.max(0.0) * RATE) as usize,
            c,
            file,
            l,
            seg_bytes,
            n_seg,
            queue: VecDeque::new(),
            tx_in_round: 0,
            round: 0,
            count: 0,
            n12: 0,
            buf: VecDeque::new(),
        }
    }

    /// The groups of one transmission: the header twice (a receiver may still be locking on), the body, the header again.
    pub(super) fn plan(&mut self) {
        let drop = self.c.drop_every > 0 && self.round == 0;
        let h = Group {
            kind: GROUP_HEADER_SEG,
            tid: self.c.transport_id,
            seg: 0,
            last: 0,
            data: header_data(
                self.file.len(),
                &self.c.mime,
                &self.c.name,
                &self.c.callsign,
            ),
        };
        self.queue.push_back(h.clone());
        self.queue.push_back(h.clone());
        for i in 0..self.n_seg {
            if drop && i % self.c.drop_every == self.c.drop_every - 1 {
                continue;
            }
            let a = i * self.seg_bytes;
            let e = self.file.len().min(a + self.seg_bytes);
            self.queue.push_back(Group {
                kind: GROUP_BODY,
                tid: self.c.transport_id,
                seg: i,
                last: self.n_seg - 1,
                data: self.file[a..e].to_vec(),
            });
        }
        self.queue.push_back(h);
    }

    pub(super) fn next(&mut self) {
        let mut bb = Vec::new();
        if self.pending_silence > 0 {
            let n = self.pending_silence.min(1200);
            bb.resize(n, Complex32::default());
            self.pending_silence -= n;
        } else {
            if self.queue.is_empty() {
                self.plan();
            }
            if let Some(g) = self.queue.pop_front() {
                self.frame(&g, &mut bb);
            }
            if self.queue.is_empty() {
                self.pending_silence = (self.c.pause_sec.max(0.0) * RATE) as usize + 1;
                self.tx_in_round += 1;
                if self.tx_in_round >= self.c.repeats {
                    self.tx_in_round = 0;
                    self.round += 1;
                }
            }
        }
        // up to the audio frequency (the upper sideband as complex baseband)
        let w = 2.0 * PI * (CENTRE_HZ + self.c.offset_hz) / RATE;
        for v in bb {
            let ph = (w * self.n12 as f64) % (2.0 * PI);
            self.n12 += 1;
            self.buf
                .push_back(v * Complex32::new(ph.cos() as f32, ph.sin() as f32));
        }
    }

    pub(super) fn frame(&mut self, grp: &Group, bb: &mut Vec<Complex32>) {
        let g = self.l.g;
        let w = g.width();
        let mut cells = vec![Complex32::default(); g.ns * w];
        let idx = |s: usize, k: i32| s * w + (k - g.kmin) as usize;
        for k in g.kmin..=g.kmax {
            cells[idx(0, k)] = ref_cell(k);
        }
        for s in 1..g.ns {
            for k in g.kmin..=g.kmax {
                if is_pilot(s, k) {
                    cells[idx(s, k)] = pilot_value(s, k);
                }
            }
        }
        let f = Fac {
            mode: self.c.mode,
            occ: self.c.occ,
            qam: self.c.qam,
            prot: self.c.prot,
            count: self.count & 15,
        };
        self.count += 1;
        let mut fc = vec![Complex32::default(); FAC_CELLS];
        fac_code().encode(&fac_bits(&f), &mut fc);
        for (i, &(s, k)) in self.l.fac.iter().enumerate() {
            cells[idx(s, k)] = fc[i];
        }
        let bytes = pack_group(grp, self.l.payload);
        let mut u = vec![0u8; self.l.code.info_bits()];
        for (i, x) in u.iter_mut().enumerate().take(bytes.len() * 8) {
            *x = (bytes[i / 8] >> (7 - i % 8)) & 1;
        }
        scramble(&mut u);
        let n = self.l.msc.len();
        let mut coded = vec![Complex32::default(); n];
        self.l.code.encode(&u, &mut coded);
        for (i, &(s, k)) in self.l.msc.iter().enumerate() {
            cells[idx(s, k)] = coded[self.l.perm[i]];
        }
        let mut x = vec![Complex32::default(); g.tu];
        for s in 0..g.ns {
            x.fill(Complex32::default());
            for k in g.kmin..=g.kmax {
                x[(k + g.tu as i32) as usize % g.tu] = cells[idx(s, k)];
            }
            self.fft.inverse(&mut x);
            bb.extend(x[g.tu - g.tg..].iter().map(|v| v * self.amp));
            bb.extend(x.iter().map(|v| v * self.amp));
        }
    }
}

impl Generator for HamdrmGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        while self.buf.len() < out.len() {
            self.next();
        }
        for o in out {
            *o = self.buf.pop_front().unwrap_or_default();
        }
    }
}

// ---------------------------------------------------------------- receiver

pub(super) const SEARCH_SYMBOLS: usize = 8;
/// Guard interval correlation that counts as a signal (noise: about 0.15).
pub(super) const SEARCH_MIN: f32 = 0.45;
/// The reference symbol found (data symbols: about 0.15) ...
pub(super) const REF_MIN: f32 = 0.6;
/// ... and kept while locked.
pub(super) const REF_KEEP: f32 = 0.35;
pub(super) const LP_TAPS: usize = 127;

#[derive(Default)]
pub(super) struct FileRx {
    pub(super) header: Option<Header>,
    pub(super) last: Option<usize>,
    pub(super) segs: Vec<Option<Vec<u8>>>,
    pub(super) have_n: usize,
    pub(super) transmissions: usize,
    pub(super) heard_in: u64,
    pub(super) done: bool,
    pub(super) order: u64,
}

/// A received file.
#[derive(Clone, Debug)]
pub struct HamdrmFile {
    pub id: u64,
    pub name: String,
    pub callsign: String,
    pub mime: &'static str,
    pub data: Vec<u8>,
    pub transmissions: usize,
}

#[derive(Default, Clone, Copy)]
pub(super) struct Tel {
    pub(super) state: u8,
    pub(super) mode: Option<usize>,
    pub(super) fac: Option<Fac>,
    pub(super) snr_db: f32,
    pub(super) offset_hz: f64,
    pub(super) frames_ok: u64,
    pub(super) frames_bad: u64,
    pub(super) files_done: u64,
}

pub struct HamdrmDecoder {
    pub(super) lp: Vec<f32>,
    pub(super) lp_hist: Vec<Complex32>,
    pub(super) lp_pos: usize,
    pub(super) n_mix: u64,
    pub(super) bb: Vec<Complex32>,
    pub(super) bb_base: i64,
    pub(super) state: u8,
    pub(super) mode: usize,
    pub(super) g: Geometry,
    pub(super) ffts: Vec<crate::common::FftC>,
    pub(super) sym_start: i64,
    pub(super) cfo: f64,
    pub(super) sym_idx: usize,
    pub(super) sync_tries: usize,
    pub(super) misses: usize,
    pub(super) frame: Vec<Vec<Complex32>>,
    pub(super) cp_acc: [Complex32; 5],
    pub(super) lock_no: u64,
    pub(super) heard_this_lock: bool,
    pub(super) layouts: HashMap<usize, Arc<Layout>>,
    pub(super) tel: Tel,
    pub(super) files: BTreeMap<u16, FileRx>,
    pub(super) cur: Option<u16>,
    pub(super) order: u64,
    pub(super) next_file_id: u64,
    /// Messages for the running text.
    pub log: Vec<String>,
    /// Files received since the last look.
    pub finished: Vec<HamdrmFile>,
}

impl Default for HamdrmDecoder {
    fn default() -> Self {
        Self::new()
    }
}
