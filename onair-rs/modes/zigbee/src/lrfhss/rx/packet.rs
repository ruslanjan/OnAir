// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The LR-FHSS receiver. Port of core/src/lrfhss/lrfhss_rx.cpp.
//
// The input rate is Np x 488.28125 Hz (Np = 1024, 2048 or 4096: 0.5, 1 or 2 Msps), so one symbol is Np samples and one FFT
// bin is one symbol rate. A ring keeps the last 0.8 s. Every Np samples an FFT updates a smoothed power per bin; a bin group
// that stays above a per-bin noise floor is a carrier candidate. After 144 symbols the window of the candidate is mixed to
// its carrier and cut into 1/16-symbol sums: sliding sums over one symbol are integrate-and-dump values, and the phase step
// between two of them half a symbol apart is the GMSK bit. The squared steps have a line at the symbol rate whose phase is
// the carrier error and whose position is the timing. The 32-bit sync word is correlated in both polarities and the header
// is decoded (CRC-8). The header names the hop sequence, so every payload fragment's carrier is known; its time is found by
// fitting one inter-hop gap to the energy edges of all fragments, and the soft symbols go to the payload decoder (CRC-16).
// Everything runs per sample, so any block split gives the same decodes.

use super::*;

impl LrfhssReceiver {
    pub(super) fn frag_start(&self, p: &Pkt, f: usize, gap: f64) -> f64 {
        let h = p.anchor_idx as f64 + 1.0;
        p.anchor_t
            + self.np as f64
                * (h * (HDR_SYMS as f64 + gap) + f as f64 * (PAY_HOP_SYMS as f64 + gap))
    }

    /// A carrier that starts where a known packet's payload fragment is expected is not a header.
    pub(super) fn expected_fragment(&self, t: &Trk) -> bool {
        let np = self.np as f64;
        for p in &self.pkts {
            for f in p.next_frag.saturating_sub(2)..p.nf {
                let ts = self.frag_start(p, f, p.gap);
                let tb = t.b0 as f64 * np;
                if (tb - ts).abs() > 40.0 * np {
                    if tb < ts {
                        break;
                    }
                    continue;
                }
                if (t.f0 - frag_freq(p, f)).abs() < 2.5 * SYM_RATE {
                    return true;
                }
            }
        }
        false
    }

    pub(super) fn on_header(&mut self, hf: HdrFound) {
        let h = hf.h;
        let n_grid = proto::channel_count(h.bw, h.grid);
        let nf = proto::fragment_count(h.len, h.cr);
        if nf > 400 || n_grid < 2 {
            return;
        }
        let pos = proto::hop_channels(h.bw, h.grid, h.seq_id, 4 + nf);
        let hh = proto::hop_offset_hz(h.grid, n_grid, pos[3 - h.idx as usize], 0);
        let f_centre = hf.f - if h.idx & 1 != 0 { ODD } else { 0.0 } - hh;
        let np = self.np as f64;
        let t_end = hf.t + np * (h.idx as f64 + 1.0) * (HDR_SYMS as f64 + proto::GAP_SYMS);
        for p in &mut self.pkts {
            if p.h.len != h.len
                || p.h.cr != h.cr
                || p.h.grid != h.grid
                || p.h.bw != h.bw
                || p.h.seq_id != h.seq_id
            {
                continue;
            }
            if (p.f_centre - f_centre).abs() > 250.0 || (p.t_end - t_end).abs() > 24.0 * np {
                continue;
            }
            if p.reps.iter().any(|r| r.idx == h.idx) {
                return;
            }
            p.reps.push(Rep {
                idx: h.idx,
                t: hf.t,
            });
            p.headers_max = p.headers_max.max(h.idx as usize + 1);
            if h.idx < p.anchor_idx {
                p.anchor_idx = h.idx;
                p.anchor_t = hf.t;
                p.anchor_f = hf.f;
                p.h = h;
            }
            if p.reps.len() >= 2 {
                let a = p.reps.iter().max_by_key(|r| r.idx);
                let z = p.reps.iter().min_by_key(|r| r.idx);
                if let (Some(a), Some(z)) = (a, z)
                    && a.idx > z.idx
                {
                    let g = (z.t - a.t) / (np * (a.idx - z.idx) as f64) - HDR_SYMS as f64;
                    if g > 0.2 && g < 14.0 {
                        p.gap = g;
                        p.gap_sig = 0.25;
                    }
                }
            }
            return;
        }
        if self.pkts.len() >= MAX_PKTS {
            self.pkts.remove(0);
        }
        self.pkts.push(Pkt {
            h,
            n_grid,
            nf,
            headers_max: h.idx as usize + 1,
            pos,
            reps: vec![Rep {
                idx: h.idx,
                t: hf.t,
            }],
            anchor_t: hf.t,
            anchor_f: hf.f,
            anchor_idx: h.idx,
            f_centre,
            t_end,
            gap: proto::GAP_SYMS,
            gap_sig: 2.5,
            next_frag: 0,
            frags: vec![Frag::default(); nf],
            snr: hf.snr,
            level: hf.level,
        });
    }

    pub(super) fn plan_frag(&self, p: &Pkt, f: usize) -> (i64, usize) {
        let h = p.anchor_idx as f64 + 1.0;
        let l = proto::fragment_symbols(f, p.h.len, p.h.cr);
        let pred = self.frag_start(p, f, p.gap);
        let m = (4.0 + (h + f as f64) * p.gap_sig).clamp(4.0, 24.0).ceil() as usize;
        let r0 = (pred - (m as f64 + 1.0) * self.np as f64).floor() as i64;
        (r0, (l + 2 * m + 2) * KCH)
    }

    pub(super) fn capture_frag(&self, p: &mut Pkt, f: usize, r0: i64, n: usize) {
        let mut fr = Frag {
            l: proto::fragment_symbols(f, p.h.len, p.h.cr),
            r0,
            ..Frag::default()
        };
        let fp = frag_freq(p, f);
        if fp.abs() > self.fs_o * 0.5 - 400.0 || r0 < 0 || r0 < self.n_out - self.ring_len {
            p.frags[f] = fr;
            return;
        }
        fr.z = make_z(&self.mix_chunks(fp, r0, n));
        let nz = fr.z.len();
        fr.pe = vec![0.0; nz + 1];
        let mut ev = Vec::with_capacity(nz);
        for m in 0..nz {
            let e = fr.z[m].norm_sqr();
            ev.push(e);
            fr.pe[m + 1] = fr.pe[m] + e as f64;
        }
        let frac = 0.6 * fr.l as f64 / (nz as f64 / KCH as f64).max(1.0);
        let q = ((frac * nz as f64) as usize)
            .min(nz.saturating_sub(1))
            .max(8);
        let pt = top_mean(&mut ev, q);
        fr.pt = pt as f32;
        fr.smin = 8;
        fr.smax = nz as i64 - 1 - (KCH * (fr.l - 1)) as i64 - 8;
        if fr.smax < fr.smin || pt < 1.7 * self.noise {
            p.frags[f] = fr;
            return;
        }
        fr.mu = 0.5 * (self.noise + pt);
        fr.cmin = f64::INFINITY;
        fr.cmax = f64::NEG_INFINITY;
        fr.sbest = fr.smin;
        for s0 in fr.smin..=fr.smax {
            let v = crit(&fr, s0);
            if v < fr.cmin {
                fr.cmin = v;
            }
            if v > fr.cmax {
                fr.cmax = v;
                fr.sbest = s0;
            }
        }
        fr.ok = true;
        let h = p.anchor_idx as f64 + 1.0;
        let st = r0 as f64 + (fr.sbest * self.d as i64) as f64;
        let g = ((st - p.anchor_t) / self.np as f64
            - h * HDR_SYMS as f64
            - f as f64 * PAY_HOP_SYMS as f64)
            / (h + f as f64);
        if g > 0.2 && g < 14.0 {
            p.gap = g;
            p.gap_sig = (0.8 / (h + f as f64)).clamp(0.05, 2.5);
        }
        p.frags[f] = fr;
    }

    pub(super) fn service_packets(&mut self) {
        let mut i = 0;
        while i < self.pkts.len() {
            let mut p = std::mem::replace(&mut self.pkts[i], dummy_pkt());
            while p.next_frag < p.nf {
                let (r0, n) = self.plan_frag(&p, p.next_frag);
                if r0 + (n * self.d) as i64 > self.n_out {
                    break;
                }
                let f = p.next_frag;
                self.capture_frag(&mut p, f, r0, n);
                p.next_frag += 1;
            }
            if p.next_frag >= p.nf {
                self.pkts.remove(i);
                self.finalize(&p);
            } else {
                self.pkts[i] = p;
                i += 1;
            }
        }
    }

    /// Soft symbols of one fragment starting at chunk `s0` (timing refined by +-3 chunks); llr > 0 favours 0.
    pub(super) fn frag_llr(&self, fr: &Frag, s0: i64, out: &mut [f32]) {
        let l = fr.l;
        let nz = fr.z.len() as i64;
        out.fill(0.0);
        let mut best_s = s0;
        let mut best_u = -1.0;
        let mut best_c = C64::new(0.0, 0.0);
        for ds in -3..=3 {
            let sv = s0 + ds;
            let mut u = C64::new(0.0, 0.0);
            for j in 1..l {
                let ci = sv + (KCH * j) as i64 + 8;
                if ci < KCH as i64 || ci >= nz {
                    continue;
                }
                let cc = step_of(&fr.z, ci as usize);
                let qq = cc * cc;
                u += C64::new(qq.re as f64, qq.im as f64);
            }
            if u.norm() > best_u {
                best_u = u.norm();
                best_c = u;
                best_s = sv;
            }
        }
        if best_u <= 0.0 || !best_u.is_finite() {
            return;
        }
        let bh = 0.5 * (-best_c).arg();
        let mut pe = 0.0;
        let mut cnt = 0;
        for j in 1..l.saturating_sub(1) {
            let m = best_s + (KCH * j) as i64;
            if m >= 0 && m < nz {
                pe += fr.z[m as usize].norm_sqr() as f64;
                cnt += 1;
            }
        }
        if cnt == 0 {
            return;
        }
        pe /= cnt as f64;
        if pe < 1.2 * self.noise {
            return;
        }
        let snr = ((pe - self.noise) / self.noise).max(0.05);
        let kappa = (snr / (1.0 + 0.5 / snr)).min(300.0);
        let (cb, sb) = (bh.cos() as f32, bh.sin() as f32);
        for (j, o) in out.iter_mut().enumerate().take(l) {
            let ci = best_s + (KCH * j) as i64 + 8;
            if ci < KCH as i64 || ci >= nz {
                continue;
            }
            let cc = step_of(&fr.z, ci as usize);
            *o = (-((cc.im * cb - cc.re * sb) as f64) / pe * kappa) as f32;
        }
    }

    pub(super) fn finalize(&mut self, p: &Pkt) {
        let h = p.anchor_idx as usize + 1;
        let nf = p.nf;
        let d = self.d as f64;
        let mut best_g = p.gap;
        let mut best_sc = f64::NEG_INFINITY;
        if p.frags.iter().any(|f| f.ok) {
            let step = 1.0 / (16.0 * (h + nf) as f64);
            let mut g = 0.2;
            while g <= 14.0 {
                let mut sc = 0.0;
                for (f, fr) in p.frags.iter().enumerate() {
                    if !fr.ok {
                        continue;
                    }
                    let st = self.frag_start(p, f, g);
                    let s0 = ((st - fr.r0 as f64) / d).round() as i64;
                    let scale = 1.0 / (fr.pt as f64 - self.noise).max(1e-9);
                    sc += if s0 < fr.smin || s0 > fr.smax {
                        fr.cmin
                    } else {
                        crit(fr, s0)
                    } * scale;
                }
                if sc > best_sc {
                    best_sc = sc;
                    best_g = g;
                }
                g += step;
            }
        }
        let mut llr = Vec::new();
        for (f, fr) in p.frags.iter().enumerate() {
            let l = proto::fragment_symbols(f, p.h.len, p.h.cr);
            let at = llr.len();
            llr.resize(at + l, 0.0);
            if !fr.ok {
                continue;
            }
            let st = self.frag_start(p, f, best_g);
            let s0 = ((st - fr.r0 as f64) / d).round() as i64;
            let s0 = s0.clamp(fr.smin, fr.smax.max(fr.smin));
            self.frag_llr(fr, s0, &mut llr[at..at + l]);
        }
        let mut phy = proto::decode_payload(&llr, p.h.len, p.h.cr);
        if phy.is_none() {
            llr.iter_mut().for_each(|v| *v = -*v);
            phy = proto::decode_payload(&llr, p.h.len, p.h.cr);
        }
        match phy {
            Some(phy) => self.emit(p, phy),
            None => self.bad += 1,
        }
    }

    pub(super) fn emit(&mut self, p: &Pkt, phy: Vec<u8>) {
        let sec = p.anchor_t / self.fs_o;
        self.recent.retain(|s| sec - s.t <= 6.0);
        if self
            .recent
            .iter()
            .any(|s| s.phy == phy && (s.fc - p.f_centre).abs() < 600.0)
        {
            return;
        }
        self.recent.push(Seen {
            phy: phy.clone(),
            fc: p.f_centre,
            t: sec,
        });
        let bw = p.h.bw;
        let ocw = proto::bw_to_ocw_khz(bw);
        let mut hops: Vec<String> = p
            .pos
            .iter()
            .skip(4)
            .take(40)
            .map(|v| v.to_string())
            .collect();
        if p.nf > 40 {
            hops.push("...".into());
        }
        let label = match (bw, p.h.cr) {
            (2, 0) => "EU868 DR8",
            (2, 1) => "EU868 DR9",
            (4, 0) => "EU868 DR10",
            (4, 1) => "EU868 DR11",
            (8, 0) => "US915 DR5",
            (8, 1) => "US915 DR6",
            _ => "",
        };
        let b = format!("{} bytes, {} kHz, CR {}", p.h.len, ocw, cr_name(p.h.cr));
        let lw = decode_lorawan(&phy);
        let mut s = if label.is_empty() {
            b.clone()
        } else {
            label.to_string()
        };
        if lw.ok {
            let mut w = lw.kind.clone();
            if !lw.from.is_empty() {
                w += &format!(" {}", lw.from);
            }
            if !lw.to.is_empty() {
                w += &format!(" -> {}", lw.to);
            }
            if !lw.detail.is_empty() {
                w += &format!(", {}", lw.detail);
            }
            s += &format!(": {w}");
        } else if !label.is_empty() {
            s += &format!(", {b}");
        }
        let row = Row {
            sec,
            freq: p.anchor_f,
            level: p.level,
            seq_id: p.h.seq_id,
            cr: p.h.cr,
            ocw,
            headers: p.headers_max,
            len: p.h.len,
            hops: hops.join(" "),
            summary: s.clone(),
            hex: hex(&phy, " "),
        };
        let mut dcd = Decode::new(self.id, s)
            .field("length", row.len)
            .field("ocw_khz", row.ocw)
            .field("coding_rate", cr_name(row.cr))
            .field("grid_hz", proto::grid_hz(p.h.grid))
            .field("hop_sequence", row.seq_id)
            .field("headers", row.headers)
            .field("hops", p.headers_max + p.nf)
            .field("hop_positions", &row.hops)
            .field("freq_hz", format!("{:.0}", row.freq))
            .field("centre_offset_hz", format!("{:.0}", p.f_centre))
            .field("level_dbfs", format!("{:.1}", row.level))
            .field("time_s", format!("{:.3}", row.sec))
            .field("lorawan", lw.ok)
            .field("hex", &row.hex);
        if !label.is_empty() {
            dcd = dcd.field("data_rate", label);
        }
        for (k, v) in &lw.fields {
            dcd = dcd.field(k, v);
        }
        self.pending.push(dcd);
        self.rows.insert(0, row);
        self.rows.truncate(ROWS_MAX);
        self.ok += 1;
        self.last_snr = 10.0 * p.snr.max(0.05).log10();
    }

    pub(super) fn table(&self, out: &mut RxOutput) {
        let cols = [
            "Time s", "Freq Hz", "Level dB", "OCW kHz", "CR", "Seq", "Headers", "Bytes", "Hops",
            "Summary", "Hex",
        ];
        out.tables.push(TableOut {
            key: "packets".into(),
            title: "Packets".into(),
            columns: cols.iter().map(|s| s.to_string()).collect(),
            rows: self
                .rows
                .iter()
                .map(|r| {
                    vec![
                        format!("{:.3}", r.sec),
                        format!("{:.0}", r.freq),
                        format!("{:.1}", r.level),
                        r.ocw.to_string(),
                        cr_name(r.cr).to_string(),
                        r.seq_id.to_string(),
                        r.headers.to_string(),
                        r.len.to_string(),
                        r.hops.clone(),
                        r.summary.clone(),
                        r.hex.clone(),
                    ]
                })
                .collect(),
        });
    }
}

pub(super) fn crit(fr: &Frag, s0: i64) -> f64 {
    let m1 = s0 + (KCH * (fr.l - 1)) as i64;
    fr.pe[m1 as usize + 1] - fr.pe[s0 as usize] - fr.mu * (m1 - s0 + 1) as f64
}

pub(super) fn frag_freq(p: &Pkt, f: usize) -> f64 {
    let hh = proto::hop_offset_hz(p.h.grid, p.n_grid, p.pos[3 - p.anchor_idx as usize], 0);
    let hf = proto::hop_offset_hz(p.h.grid, p.n_grid, p.pos[4 + f], 0);
    p.anchor_f - if p.anchor_idx & 1 != 0 { ODD } else { 0.0 } + (hf - hh)
}

pub(super) fn dummy_pkt() -> Pkt {
    Pkt {
        h: Header::default(),
        n_grid: 0,
        nf: 0,
        headers_max: 0,
        pos: Vec::new(),
        reps: Vec::new(),
        anchor_t: 0.0,
        anchor_f: 0.0,
        anchor_idx: 0,
        f_centre: 0.0,
        t_end: 0.0,
        gap: 0.0,
        gap_sig: 0.0,
        next_frag: 0,
        frags: Vec::new(),
        snr: 0.0,
        level: 0.0,
    }
}
