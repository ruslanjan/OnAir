// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Atsc3Receiver {
    pub fn new(rate: f64) -> Self {
        Atsc3Receiver {
            rate,
            sync: Sync::new(rate),
            fe: TvFrontEnd::new(ATSC3),
            cti: HashMap::new(),
            straddle: HashMap::new(),
            reasm: HashMap::new(),
            ip: IpReceiver::default(),
            lls: BTreeMap::new(),
            services: Vec::new(),
            alerts: Vec::new(),
            want: 0,
            selected: None,
            route: None,
            remux: None,
            last_init: HashMap::new(),
            comp_ids: HashMap::new(),
            ts_seen: 0,
            saw_ts: false,
            stats: RxStats::default(),
            info: FrameInfo::default(),
            snr_db: None,
            level: -120.0,
            announced: BTreeMap::new(),
            pending: Vec::new(),
            since_tables: 1.0,
            last_tables: Vec::new(),
            decodes: 0,
            log: None,
            clean: Vec::new(),
        }
    }

    /// Keep what comes out for the tests ([`Atsc3Receiver::take_log`]).
    pub fn set_logging(&mut self, on: bool) {
        self.log = on.then(RxLog::default);
    }

    pub fn take_log(&mut self) -> RxLog {
        self.log.as_mut().map(std::mem::take).unwrap_or_default()
    }

    pub fn services(&self) -> &[SltService] {
        &self.services
    }

    pub fn selected(&self) -> Option<u32> {
        self.selected
    }

    pub fn components(&self) -> Vec<RouteComponent> {
        self.route
            .as_ref()
            .map(|r| r.components.clone())
            .unwrap_or_default()
    }

    pub fn sync_stats(&self) -> crate::sync::SyncStats {
        self.sync.stats
    }

    pub fn frontend(&self) -> &TvFrontEnd {
        &self.fe
    }

    pub fn alerts(&self) -> &[AeatAlert] {
        &self.alerts
    }

    pub(super) fn announce(&mut self, key: String, d: Decode, sig: String) {
        if self.announced.get(&key) == Some(&sig) || self.announced.len() > 4096 {
            return;
        }
        self.announced.insert(key, sig);
        self.decodes += 1;
        self.pending.push(d);
    }

    // ---- physical layer to baseband packets

    pub(super) fn lost_samples(&mut self) {
        self.cti.clear();
        self.straddle.clear();
        for r in self.reasm.values_mut() {
            r.reset();
        }
        self.fe.mark_loss();
    }

    pub(super) fn run_cti(&mut self, p: &PlpResult) -> PlpResult {
        let mut out = PlpResult {
            id: p.id,
            cfg: p.cfg.clone(),
            noise: p.noise,
            ..Default::default()
        };
        let Some(ci) = &p.cti else { return out };
        if ci.rows <= 1 || ci.cells.is_empty() {
            return out;
        }
        let have_w = ci.weights.len() == ci.cells.len();
        let fresh = match self.cti.get(&p.id) {
            Some(c) => {
                c.rows != ci.rows || c.cfg != p.cfg || c.deint.row() != ci.start_row % c.rows
            }
            None => true,
        };
        if fresh {
            let Some(bicm) = plp_bicm(&p.cfg).and_then(bicm_for) else {
                return out;
            };
            self.cti.insert(
                p.id,
                CtiPlp {
                    rows: ci.rows,
                    cfg: p.cfg.clone(),
                    deint: CtiDeinterleaver::new(ci.rows, ci.start_row),
                    deint_w: CtiDeinterleaver::new(ci.rows, ci.start_row),
                    bicm,
                    pushed: 0,
                    out_pos: 0,
                    next_block: -1,
                    buf: Vec::new(),
                    buf_w: Vec::new(),
                },
            );
        }
        let Some(c) = self.cti.get_mut(&p.id) else {
            return out;
        };
        let cb = c.bicm.cells() as i64;
        let lat = c.deint.latency() as i64;
        let rows = c.rows as i64;
        let fbs = ci.fec_block_start as i64;
        let row0 = ci.start_row as i64 % rows;
        let c_start = fbs - rows * ((row0 + fbs % rows) % rows);
        if c_start >= 0 {
            let pos = c.pushed + c_start + lat;
            if c.next_block < 0 || (pos - c.next_block) % cb != 0 {
                c.next_block = pos;
            }
        }
        let pmax = c
            .bicm
            .constellation()
            .iter()
            .map(|v| v.norm_sqr())
            .fold(0f32, f32::max);
        let reach = pmax.sqrt() + 3.0 * p.noise.max(0.0).sqrt();
        let lim = (2.0 * pmax).max(reach * reach);
        for (i, &x) in ci.cells.iter().enumerate() {
            let x = if x.norm_sqr() <= lim {
                x
            } else {
                c32(0.0, 0.0)
            };
            c.buf.push(c.deint.push(x));
            let w = if x == c32(0.0, 0.0) || !have_w {
                if have_w { 0.0 } else { 1.0 }
            } else {
                ci.weights[i]
            };
            c.buf_w.push(c.deint_w.push(c32(w, 0.0)).re);
        }
        c.pushed += ci.cells.len() as i64;
        let mut blocks = Vec::new();
        while c.next_block >= 0 && c.next_block + cb <= c.out_pos + c.buf.len() as i64 {
            if c.next_block >= c.out_pos {
                let o = (c.next_block - c.out_pos) as usize;
                blocks.push((
                    c.buf[o..o + cb as usize].to_vec(),
                    c.buf_w[o..o + cb as usize].to_vec(),
                ));
            }
            c.next_block += cb;
        }
        let drop = if c.next_block > c.out_pos {
            ((c.next_block - c.out_pos) as usize).min(c.buf.len())
        } else if c.next_block < 0 && c.buf.len() > 4 << 20 {
            c.buf.len() - (1 << 20)
        } else {
            0
        };
        if drop > 0 {
            c.buf.drain(..drop);
            c.buf_w.drain(..drop.min(c.buf_w.len()));
            c.out_pos += drop as i64;
        }
        let cfg = *c.bicm.config();
        crate::frame::decode_blocks(cfg, &blocks, p.noise, &mut out);
        out
    }

    pub(super) fn join_straddle(&mut self, p: &PlpResult) -> PlpResult {
        let mut out = p.clone();
        out.head.clear();
        out.tail.clear();
        let prev = self.straddle.remove(&p.id);
        if !p.head.is_empty()
            && let Some(cfg) = plp_bicm(&p.cfg)
            && let Some(bicm) = bicm_for(cfg)
        {
            let mut first = PlpResult::default();
            match prev {
                Some((t, tw)) if !t.is_empty() && t.len() + p.head.len() == bicm.cells() => {
                    let mut cells = t;
                    cells.extend_from_slice(&p.head);
                    let mut w = tw;
                    w.extend_from_slice(&p.head_w);
                    if w.len() != cells.len() {
                        w = vec![1.0; cells.len()];
                    }
                    crate::frame::decode_blocks(cfg, &[(cells, w)], p.noise, &mut first);
                }
                _ => first.ok.push(false),
            }
            out.ok.splice(0..0, first.ok);
            out.packets.splice(0..0, first.packets);
        }
        if !p.tail.is_empty() {
            self.straddle
                .insert(p.id, (p.tail.clone(), p.tail_w.clone()));
        }
        out
    }

    pub(super) fn commit_frame(&mut self, fr: FrameResult, bs: &Bootstrap) {
        self.stats.frames += 1;
        if !fr.ok {
            self.stats.frames_failed += 1;
            self.cti.clear();
            self.straddle.clear();
            return;
        }
        if fr.noise_var > 0.0 {
            let s = -10.0 * fr.noise_var.log10();
            self.snr_db = Some(match self.snr_db {
                Some(o) => o + 0.3 * (s - o),
                None => s,
            });
        }
        let mut info = FrameInfo {
            preamble_symbols: fr.preamble.num_symbols,
            minor_version: bs.minor_version,
            bsid: fr.preamble.detail.as_ref().map(|d| d.bsid).unwrap_or(0),
            ..Default::default()
        };
        if let Some(s) = &fr.subframe {
            info.fft = s.fft_size;
            info.guard = s.guard;
            info.sp_pattern = s.sp_pattern;
            info.symbols = s.num_symbols;
        }
        let mut done = Vec::new();
        for p in &fr.plps {
            let q = if p.cti.is_some() {
                self.run_cti(p)
            } else if !p.head.is_empty() || !p.tail.is_empty() || self.straddle.contains_key(&p.id)
            {
                self.join_straddle(p)
            } else {
                p.clone()
            };
            info.plps.push(PlpInfo {
                id: p.id,
                modulation: p.cfg.modulation,
                cod: p.cfg.cod,
                fec_type: p.cfg.fec_type,
                ti: if p.cti.is_some() { "CTI" } else { "none/HTI" },
                blocks: q.ok.len(),
                blocks_ok: q.ok.iter().filter(|&&o| o).count(),
            });
            done.push(q);
        }
        self.info = info;
        for p in done {
            self.stats.blocks += p.ok.len() as u64;
            let mut run = Vec::new();
            let mut j = 0;
            let mut gap = false;
            for &ok in &p.ok {
                if ok {
                    if let Some(pk) = p.packets.get(j) {
                        run.push(pk.clone());
                    }
                    j += 1;
                    continue;
                }
                self.stats.blocks_bad += 1;
                if !run.is_empty() || gap {
                    self.push_bb(p.id, &run, gap);
                    run.clear();
                }
                gap = true;
            }
            if !run.is_empty() || gap {
                self.push_bb(p.id, &run, gap);
            }
        }
    }

    pub(super) fn push_bb(&mut self, plp: u32, packets: &[Vec<u8>], gap: bool) {
        if !self.reasm.contains_key(&plp) && self.reasm.len() >= 64 {
            return;
        }
        let r = self.reasm.entry(plp).or_default();
        if gap {
            r.reset();
        }
        let mut out = Vec::new();
        for pk in packets {
            self.stats.bb_packets += 1;
            match parse_bb_header(pk) {
                Some(h) if h.header_bytes <= pk.len() => {
                    r.push(&pk[h.header_bytes..], h.pointer, &mut out);
                }
                _ => r.reset(),
            }
        }
        for a in out {
            self.on_alp(a, plp);
        }
    }

    // ---- link layer and up

    pub(super) fn on_alp(&mut self, a: AlpPacket, plp: u32) {
        self.stats.alp_packets += 1;
        if let Some(l) = &mut self.log
            && l.alp.len() < 100_000
        {
            l.alp.push(a.clone());
        }
        match a.ptype {
            ALP_SIGNALING
                if a.signaling_type == 1
                    && a.signaling_format == 0
                    && a.signaling_encoding == 0 =>
            {
                if parse_lmt(&a.data).is_some() {
                    self.stats.lmt_tables += 1;
                }
            }
            ALP_IPV4 => {
                if !self.saw_ts {
                    self.ts_seen = 0;
                }
                if let Some(d) = self.ip.push(&a.data) {
                    self.stats.udp += 1;
                    self.on_udp(d, plp);
                }
            }
            ALP_TS => {
                self.stats.alp_ts += 1;
                if !self.saw_ts {
                    self.ts_seen += 1;
                    if self.ts_seen >= 16 && self.remux.as_ref().is_none_or(|r| r.samples == 0) {
                        self.saw_ts = true;
                    }
                }
                if self.saw_ts {
                    for p in a.data.chunks_exact(TS_PACKET) {
                        if let Ok(pk) = <&[u8; TS_PACKET]>::try_from(p) {
                            self.fe.push_packet(pk);
                            self.stats.ts_packets += 1;
                        }
                    }
                }
            }
            ALP_COMPRESSED_IP => {}
            _ => {}
        }
    }
}
