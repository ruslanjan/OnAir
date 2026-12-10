// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub struct CdrReceiver {
    pub(super) ffts: Ffts,
    pub(super) tel: CdrTelemetry,
    pub(super) n_in: i64,
    pub(super) power: f64,
    pub(super) n_power: u64,
    pub(super) inbuf: Vec<C>,
    pub(super) buf: Vec<C>,
    pub(super) buf0: i64,
    pub(super) bands: SearchBands,
    pub(super) corr: Vec<AutoCorr>,
    pub(super) search_in: Vec<C>,
    pub(super) search_next: i64,
    pub(super) pending: Vec<Candidate>,
    pub(super) locked: bool,
    pub(super) tm: i32,
    pub(super) sm: i32,
    pub(super) lay: Option<Arc<Layout>>,
    pub(super) bs: f64,
    pub(super) cfo: f64,
    pub(super) cfo_lock: f64,
    pub(super) mirror: bool,
    pub(super) bad_beacons: i32,
    pub(super) bad_si: i32,
    pub(super) bad_run: i32,
    pub(super) si_seen: bool,
    pub(super) n_sub: i64,
    pub(super) bs_at_lock: f64,
    pub(super) search_floor: i64,
    pub(super) good_at: f64,
    pub(super) no_data_run: u32,
    pub(super) data_seen: bool,
    pub(super) probation: bool,
    pub(super) no_si_run: u32,
    pub(super) jump_run: i32,
    pub(super) jump_last: f64,
    pub(super) rejected: Vec<(i32, i32, f64, f64)>,
    pub(super) store: [[SubData; 4]; 4],
    pub(super) svc: BTreeMap<u16, ServiceInfo>,
    pub(super) svc_order: Vec<u16>,
    pub(super) snr_avg: f32,
    pub(super) smct: Option<Smct>,
    pub(super) decodes: u64,
    pub(super) next_report: i64,
    // outputs waiting for the caller
    pub(super) out_decodes: Vec<Decode>,
    pub(super) out_log: Vec<String>,
    pub(super) reported_services: BTreeMap<u16, String>,
    pub(super) reported_network: String,
    pub(super) tables_sig: String,
    // analogue FM programme of the hybrid modes
    pub(super) analog_on: bool,
    pub(super) a_rs: Resampler,
    pub(super) a_fm: FmDemod,
    pub(super) a_de: Deemphasis,
    pub(super) a_out: AudioResampler,
    pub(super) a_bb: Vec<C>,
    pub(super) a_x: Vec<f32>,
    pub(super) a_y: Vec<f32>,
    pub(super) pcm: Vec<f32>,
}

impl Default for CdrReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl CdrReceiver {
    pub fn new() -> Self {
        let mut r = CdrReceiver {
            ffts: Ffts::new(),
            tel: CdrTelemetry {
                level_db: -200.0,
                ..Default::default()
            },
            n_in: 0,
            power: 0.0,
            n_power: 0,
            inbuf: Vec::with_capacity(PIECE),
            buf: Vec::new(),
            buf0: 0,
            bands: SearchBands::new(),
            corr: Vec::new(),
            search_in: Vec::new(),
            search_next: 0,
            pending: Vec::new(),
            locked: false,
            tm: 0,
            sm: 0,
            lay: None,
            bs: 0.0,
            cfo: 0.0,
            cfo_lock: 0.0,
            mirror: false,
            bad_beacons: 0,
            bad_si: 0,
            bad_run: 0,
            si_seen: false,
            n_sub: 0,
            bs_at_lock: 0.0,
            search_floor: 0,
            good_at: 0.0,
            no_data_run: 0,
            data_seen: false,
            probation: false,
            no_si_run: 0,
            jump_run: 0,
            jump_last: 0.0,
            rejected: Vec::new(),
            store: Default::default(),
            svc: BTreeMap::new(),
            svc_order: Vec::new(),
            snr_avg: 0.0,
            smct: None,
            decodes: 0,
            next_report: 0,
            out_decodes: Vec::new(),
            out_log: Vec::new(),
            reported_services: BTreeMap::new(),
            reported_network: String::new(),
            tables_sig: String::new(),
            analog_on: true,
            a_rs: Resampler::new(RATE, 192_000.0),
            a_fm: FmDemod::new(192_000.0, 75_000.0),
            a_de: Deemphasis::new(192_000.0, 50e-6),
            a_out: AudioResampler::new(192_000.0, 48_000.0),
            a_bb: Vec::new(),
            a_x: Vec::new(),
            a_y: Vec::new(),
            pcm: Vec::new(),
        };
        r.start_search(0);
        r
    }

    pub fn telemetry(&self) -> &CdrTelemetry {
        &self.tel
    }
    pub fn services(&self) -> Vec<ServiceInfo> {
        self.svc_order
            .iter()
            .filter_map(|id| self.svc.get(id).cloned())
            .collect()
    }

    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }
    pub(super) fn search_sec(&self) -> f64 {
        self.now() - self.good_at
    }
    pub(super) fn say(&mut self, s: impl Into<String>) {
        if self.out_log.len() < 256 {
            self.out_log.push(s.into());
        }
    }

    pub(super) fn start_search(&mut self, from: i64) {
        self.bands = SearchBands::new();
        self.corr.clear();
        for b in 0..2 {
            for lag in [512, 1024] {
                self.corr.push(AutoCorr::new(b, lag));
            }
        }
        self.search_in.clear();
        self.search_next = from;
        self.pending.clear();
    }

    pub(super) fn sample(&self, idx: i64) -> C {
        let i = idx - self.buf0;
        if i < 0 || i >= self.buf.len() as i64 {
            return C::new(0.0, 0.0);
        }
        let v = self.buf[i as usize];
        if self.mirror { v.conj() } else { v }
    }
    pub(super) fn buf_end(&self) -> i64 {
        self.buf0 + self.buf.len() as i64
    }

    /// n samples from absolute index `start`, with the carrier offset taken out (phase referred to the absolute index).
    pub(super) fn grab(&self, start: i64, f: f64, out: &mut [C]) {
        let w = -2.0 * PI * f / FS;
        let ph0 = (w * start as f64) % (2.0 * PI);
        let mut rot = Cd::new(ph0.cos(), ph0.sin());
        let step = Cd::new(w.cos(), w.sin());
        for (i, o) in out.iter_mut().enumerate() {
            *o = self.sample(start + i as i64) * C::new(rot.re as f32, rot.im as f32);
            rot *= step;
            if i & 255 == 255 {
                rot /= rot.norm();
            }
        }
    }

    // ------------------------------------------------------------ search and acquisition

    pub(super) fn run_search(&mut self) {
        let mut inner = vec![C::new(0.0, 0.0); SEARCH_HOP];
        let mut outer = vec![C::new(0.0, 0.0); SEARCH_HOP];
        while self.search_next < self.buf_end() {
            let take =
                (self.buf_end() - self.search_next).min((SEARCH_HOP - self.search_in.len()) as i64);
            for i in 0..take {
                let v = self.sample(self.search_next + i);
                self.search_in.push(v);
            }
            self.search_next += take;
            if self.search_in.len() < SEARCH_HOP {
                break;
            }
            let si = std::mem::take(&mut self.search_in);
            self.bands
                .process(&mut self.ffts, &si, &mut inner, &mut outer);
            self.search_in = si;
            self.search_in.clear();
            let first = self.search_next - SEARCH_HOP as i64 - SEARCH_DELAY as i64;
            for i in 0..SEARCH_HOP {
                if first + (i as i64) < 0 {
                    continue;
                }
                for c in self.corr.iter_mut() {
                    let v = if c.band == 0 { inner[i] } else { outer[i] };
                    if let Some(cand) = c.push(first + i as i64, v)
                        && self.pending.len() < 64
                    {
                        self.pending.push(cand);
                    }
                }
            }
        }
        // the candidates of one beacon are judged together once all their samples are here: the most coherent fit wins
        while !self.pending.is_empty() {
            let first = self.pending.iter().map(|c| c.d_start).min().unwrap_or(0);
            let group: Vec<Candidate> = self
                .pending
                .iter()
                .copied()
                .filter(|c| c.d_start - first < 8192)
                .collect();
            let need = group
                .iter()
                .map(|c| c.d_end + 2 * c.lag as i64 + 8 * 2288 + 4096)
                .max()
                .unwrap_or(0);
            if self.buf_end() < need || self.search_next < first + 8192 + 4096 {
                return;
            }
            self.pending.retain(|c| c.d_start - first >= 8192);
            let mut best = Acq::default();
            for c in &group {
                let a = self.evaluate(c);
                if a.ok && !self.was_rejected(&a) && a.metric > best.metric {
                    best = a;
                }
            }
            if !best.ok {
                // a beacon that fits nothing: perhaps the spectrum is mirrored
                self.mirror = !self.mirror;
                for c in &group {
                    let mut c = *c;
                    c.sum_p = c.sum_p.conj();
                    let a = self.evaluate(&c);
                    if a.ok && !self.was_rejected(&a) && a.metric > best.metric {
                        best = a;
                    }
                }
                if !best.ok {
                    self.mirror = !self.mirror;
                }
            }
            if best.ok {
                self.lock_on(&best);
                self.pending.clear();
                return;
            }
        }
    }

    pub(super) fn pilot_coherence(&mut self, l: &Layout, s1: f64, f: f64) -> f64 {
        let tp = l.tp;
        let mut d = Cd::new(0.0, 0.0);
        let mut nrm = 0f64;
        let mut x = vec![C::new(0.0, 0.0); tp.ns];
        let bo = (tp.tcp / 4).max(2) as i64;
        let ns = tp.ns as i32;
        for a in 1..=6usize {
            let st = s1.round() as i64 + (a * tp.ts) as i64 + tp.tcp as i64 - bo;
            self.grab(st, f, &mut x);
            self.ffts.forward(&mut x);
            let mut prev: Option<usize> = None;
            for c in 0..l.cols {
                if l.kind[a * l.cols + c] != ELEM_PILOT {
                    continue;
                }
                if let Some(pc) = prev
                    && c - pc == 12
                    && l.carrier[c] - l.carrier[pc] == 12
                {
                    let y1 = x[l.carrier[pc].rem_euclid(ns) as usize];
                    let y2 = x[l.carrier[c].rem_euclid(ns) as usize];
                    let p1 = l.pilot[a * l.cols + pc];
                    let p2 = l.pilot[a * l.cols + c];
                    d += cd(y2 * y1.conj() * (p2 * p1.conj()).conj());
                    nrm += (y1.norm() * y2.norm() * p1.norm() * p2.norm()) as f64;
                }
                prev = Some(c);
            }
        }
        if nrm > 0.0 { d.norm() / nrm } else { 0.0 }
    }

    pub(super) fn was_rejected(&self, a: &Acq) -> bool {
        let now = self.now();
        self.rejected
            .iter()
            .any(|r| r.0 == a.tm && r.1 == a.sm && (r.2 - a.f).abs() < 3000.0 && now - r.3 < 25.0)
    }

    pub(super) fn evaluate(&mut self, c: &Candidate) -> Acq {
        let mut r = Acq::default();
        let nb = c.lag;
        let frac = -c.sum_p.arg() * FS / (2.0 * PI * nb as f64);
        let w0 = (c.d_start + c.d_end) / 2;
        let mut y = vec![C::new(0.0, 0.0); nb];
        let mut y2 = vec![C::new(0.0, 0.0); nb];
        self.grab(w0, frac, &mut y);
        self.ffts.forward(&mut y);
        self.grab(w0 + nb as i64, frac, &mut y2);
        self.ffts.forward(&mut y2);
        let mut best = SyncFit::default();
        let mut best_sm = 0;
        let tm_probe = if nb == 512 { 2 } else { 1 };
        let modes: &[i32] = if c.band == 0 {
            &[1, 2]
        } else {
            &[2, 9, 10, 22, 23]
        };
        for &sm2 in modes {
            let Some(l) = layout_for(tm_probe, sm2) else {
                continue;
            };
            for q in -MAX_SHIFT..=MAX_SHIFT {
                let f = sync_correlate(&y, Some(&y2), nb, &l, q);
                // only fits that are coherent compete on energy
                if f.metric >= 0.55 && f.coherent > best.coherent {
                    best = f;
                    best_sm = sm2;
                }
            }
        }
        if best_sm == 0 {
            return r;
        }
        let nbf = nb as f64;
        let tau = -best.phase * nbf / (2.0 * PI);
        let s1c = c.d_end as f64 + 2.0 * nbf;
        let s1 = w0 as f64 + tau + nbf * ((s1c - w0 as f64 - tau) / nbf).round();
        let Some(tpp) = tx_params(tm_probe) else {
            return r;
        };
        let f = frac + best.shift as f64 * tpp.dfb;
        let mut t = tm_probe;
        if nb == 1024 {
            let (Some(l1), Some(l3)) = (layout_for(1, best_sm), layout_for(3, best_sm)) else {
                return r;
            };
            let m1 = self.pilot_coherence(&l1, s1, f);
            let m3 = self.pilot_coherence(&l3, s1, f);
            t = if m3 > m1 { 3 } else { 1 };
        }
        let Some(lt) = layout_for(t, best_sm) else {
            return r;
        };
        r.coh = self.pilot_coherence(&lt, s1, f);
        let need = if self.search_sec() > RELAX_AFTER_SEC {
            MIN_PILOT_COH
        } else {
            SURE_PILOT_COH
        };
        if r.coh < need {
            return r;
        }
        r.ok = true;
        r.metric = best.metric;
        r.s1 = s1;
        r.f = f;
        r.tm = t;
        r.sm = best_sm;
        r.d_end = c.d_end;
        r
    }

    pub(super) fn lock_on(&mut self, r: &Acq) {
        let Some(lay) = layout_for(r.tm, r.sm) else {
            return;
        };
        self.tm = r.tm;
        self.sm = r.sm;
        self.cfo = r.f;
        self.cfo_lock = r.f;
        self.bs = r.s1 - lay.tp.tb as f64;
        while self.bs + ((lay.tp.tbcp / 2) as f64) < self.buf0 as f64 {
            self.bs += SUBFRAME_LEN as f64;
        }
        self.bs_at_lock = self.bs;
        self.search_floor = r.d_end + 1;
        self.locked = true;
        self.probation = r.coh < SURE_PILOT_COH;
        self.tel.locks += 1;
        self.bad_beacons = 0;
        self.bad_run = 0;
        self.bad_si = 0;
        self.n_sub = 0;
        self.si_seen = false;
        self.no_si_run = 0;
        self.jump_run = 0;
        self.no_data_run = 0;
        self.data_seen = false;
        self.tel.tm = self.tm;
        self.tel.sm = self.sm;
        self.tel.ni = lay.ni;
        self.tel.state = self.tel.state.max(1);
        self.tel.mirrored = self.mirror;
        let msg = format!(
            "CDR: beacon found, transmission mode {}, spectrum mode {} ({}), carrier offset {:+.0} Hz{}",
            self.tm,
            self.sm,
            lay.spec.text,
            self.cfo,
            if self.mirror {
                ", mirrored spectrum"
            } else {
                ""
            }
        );
        self.lay = Some(lay);
        self.say(msg);
    }

    pub(super) fn unlock(&mut self, why: &str) {
        self.tel.unlocks += 1;
        if (!self.si_seen || !self.data_seen) && self.lay.is_some() {
            // a lock that never read anything was a false one (analogue FM lines look like a beacon)
            self.rejected.push((self.tm, self.sm, self.cfo, self.now()));
            if self.rejected.len() > 12 {
                self.rejected.remove(0);
            }
        }
        self.locked = false;
        self.lay = None;
        self.tel.state = 0;
        self.tel.si = None;
        self.store = Default::default();
        let from = self.buf0.max(self.bs as i64 - 4096).max(self.search_floor);
        self.start_search(from);
        self.say(format!("CDR: lost the signal ({why}), searching again"));
    }
}
