// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl CdrReceiver {
    // ------------------------------------------------------------ one sub-frame

    pub(super) fn process_subframe(&mut self) {
        let Some(lay) = self.lay.clone() else { return };
        let l = &*lay;
        let tp = l.tp;
        let (nb, ns, sn, cols) = (tp.nb, tp.ns, l.sn, l.cols);
        let nsi = ns as i32;
        let b0 = self.bs.round() as i64;
        // beacon: timing from the phase slope of the sync carriers, residual carrier offset from its two halves
        let mut y1 = vec![C::new(0.0, 0.0); nb];
        let mut y2 = vec![C::new(0.0, 0.0); nb];
        let w0 = b0 + (tp.tbcp / 2) as i64;
        self.grab(w0, self.cfo, &mut y1);
        self.grab(w0 + nb as i64, self.cfo, &mut y2);
        self.ffts.forward(&mut y1);
        self.ffts.forward(&mut y2);
        let fit = sync_correlate(&y1, Some(&y2), nb, l, 0);
        let mut half = Cd::new(0.0, 0.0);
        for &k in &l.sync_carrier {
            let i = k.rem_euclid(nb as i32) as usize;
            half += cd(y2[i] * y1[i].conj());
        }
        self.tel.sync_metric = fit.metric as f32;
        let mut terr = 0.0;
        if fit.metric > 0.12 {
            let tau = -fit.phase * nb as f64 / (2.0 * PI);
            let x = w0 as f64 + tau - (b0 as f64 + tp.tbcp as f64);
            let raw = x - nb as f64 * (x / nb as f64).round();
            if raw.abs() < 64.0 {
                terr = raw;
                self.jump_run = 0;
            } else if fit.metric > 0.5 {
                // a timing step (samples lost): follow it when the pilots confirm it, or when it shows twice
                if self.jump_run > 0 && (raw - self.jump_last).abs() < 24.0 {
                    self.jump_run += 1;
                } else {
                    self.jump_run = 1;
                }
                self.jump_last = raw;
                let (mut best_step, mut best_coh) = (raw, -1.0);
                for k in -1..=1 {
                    let cand = raw + k as f64 * nb as f64;
                    if cand.abs() > 1.2 * nb as f64 {
                        continue;
                    }
                    let coh = self.pilot_coherence(l, b0 as f64 + cand + tp.tb as f64, self.cfo);
                    if coh > best_coh {
                        best_coh = coh;
                        best_step = cand;
                    }
                }
                if best_coh >= 0.5 || (self.jump_run >= 2 && best_coh >= 0.15) {
                    self.jump_run = 0;
                    terr = best_step;
                    self.say(format!(
                        "CDR: timing step of {best_step:+.0} samples followed"
                    ));
                } else if self.jump_run >= 2 {
                    self.jump_run = 0;
                    self.bad_run = 4;
                }
            } else {
                self.jump_run = 0;
            }
            let df = half.arg() * FS / (2.0 * PI * nb as f64);
            if fit.metric > 0.3 && df.is_finite() {
                self.cfo += 0.5 * df.clamp(-500.0, 500.0);
                if self.n_sub < 24 {
                    self.cfo_lock = self.cfo;
                } else {
                    self.cfo = self
                        .cfo
                        .clamp(self.cfo_lock - 3000.0, self.cfo_lock + 3000.0);
                }
            }
            self.bad_beacons = (self.bad_beacons - 1).max(0);
            self.bad_run = 0;
        } else {
            self.bad_beacons = (self.bad_beacons + 1).min(12);
            self.bad_run += 1;
        }
        let sub0 = b0 as f64 + terr;
        // OFDM symbols
        let bo = (tp.tcp / 4).max(2);
        let mut yy = vec![C::new(0.0, 0.0); sn * cols];
        let mut x = vec![C::new(0.0, 0.0); ns];
        let s0 = sub0.round() as i64;
        let rot: Vec<C> = l
            .carrier
            .iter()
            .map(|&k| {
                let ph = 2.0 * PI * k as f64 * bo as f64 / ns as f64;
                C::new(ph.cos() as f32, ph.sin() as f32)
            })
            .collect();
        for a in 0..sn {
            let st = s0 + (tp.tb + a * tp.ts + tp.tcp - bo) as i64;
            self.grab(st, self.cfo, &mut x);
            self.ffts.forward(&mut x);
            for c in 0..cols {
                yy[a * cols + c] = x[l.carrier[c].rem_euclid(nsi) as usize] * rot[c];
            }
        }
        // channel: pilots, then linear interpolation in time (per column) and in frequency (per half-sub-band)
        let mut h = vec![C::new(0.0, 0.0); sn * cols];
        let mut have = vec![false; sn * cols];
        let mut pilot_col = vec![false; cols];
        let (mut dsum, mut dn) = (0f64, 0usize);
        for c in 0..cols {
            let mut prev: Option<usize> = None;
            for a in 0..sn {
                let e = a * cols + c;
                if l.kind[e] != ELEM_PILOT {
                    continue;
                }
                pilot_col[c] = true;
                h[e] = yy[e] / l.pilot[e];
                have[e] = true;
                match prev {
                    None => {
                        for r in 0..a {
                            h[r * cols + c] = h[e];
                        }
                    }
                    Some(p) => {
                        for r in p + 1..a {
                            let t = (r - p) as f32 / (a - p) as f32;
                            h[r * cols + c] = h[p * cols + c] * (1.0 - t) + h[e] * t;
                        }
                        if p >= 3 {
                            // noise from the second difference of the pilots of one column (spacing 3 symbols)
                            let pe = p * cols + c;
                            let ppe = (p - 3) * cols + c;
                            if have[ppe] && a - p == 3 {
                                dsum += ((h[pe] - (h[ppe] + h[e]) * 0.5).norm_sqr()
                                    * l.pilot[pe].norm_sqr())
                                    as f64;
                                dn += 1;
                            }
                        }
                    }
                }
                prev = Some(a);
            }
            if let Some(p) = prev {
                for r in p + 1..sn {
                    h[r * cols + c] = h[p * cols + c];
                }
            }
        }
        let half_len = l.nv / 2;
        for a in 0..sn {
            let row = &mut h[a * cols..(a + 1) * cols];
            for h0 in (0..cols).step_by(half_len) {
                let mut prev: Option<usize> = None;
                for c in h0..h0 + half_len {
                    if !pilot_col[c] {
                        continue;
                    }
                    match prev {
                        None => {
                            for k in h0..c {
                                row[k] = row[c];
                            }
                        }
                        Some(p) => {
                            for k in p + 1..c {
                                let t = (k - p) as f32 / (c - p) as f32;
                                row[k] = row[p] * (1.0 - t) + row[c] * t;
                            }
                        }
                    }
                    prev = Some(c);
                }
                if let Some(p) = prev {
                    for k in p + 1..h0 + half_len {
                        row[k] = row[p];
                    }
                }
            }
        }
        let hp = h.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / h.len().max(1) as f64;
        let nvar = (if dn > 0 {
            dsum / dn as f64 / 1.5
        } else {
            hp * 0.01
        })
        .max(1e-12);
        // equalise
        let mut sd = SubData {
            z: vec![C::new(0.0, 0.0); yy.len()],
            nv: vec![0.0; yy.len()],
            ..Default::default()
        };
        for e in 0..yy.len() {
            let g = h[e].norm_sqr() + 1e-20;
            sd.z[e] = yy[e] * h[e].conj() / g;
            sd.nv[e] = (nvar / g as f64) as f32;
        }
        let (mut sig, mut noise, mut cnt) = (0f64, 0f64, 0usize);
        for e in 0..yy.len() {
            if l.kind[e] != ELEM_DATA {
                continue;
            }
            sig += sd.z[e].norm_sqr() as f64;
            noise += sd.nv[e] as f64;
            cnt += 1;
        }
        let mut snr = if cnt > 0 {
            (10.0 * ((sig / cnt as f64) / (noise / cnt as f64).max(1e-12) + 1e-12).log10()) as f32
        } else {
            (10.0 * (hp / nvar + 1e-12).log10()) as f32
        };
        if !snr.is_finite() {
            snr = -30.0;
        }
        self.snr_avg = if self.tel.subframes == 0 {
            snr
        } else {
            0.8 * self.snr_avg + 0.2 * snr
        };
        self.tel.snr_db = self.snr_avg;
        // system information: every copy soft-combined
        let mut llr = [0f32; SI_CODED];
        let mut l2 = [0f32; 2];
        for e in 0..yy.len() {
            if l.kind[e] != ELEM_SI {
                continue;
            }
            demap(sd.z[e], sd.nv[e], QPSK, &mut l2, 2f32.sqrt());
            let s = l.si_sym[e] as usize;
            if 2 * s + 1 < SI_CODED {
                llr[2 * s] += l2[0];
                llr[2 * s + 1] += l2[1];
            }
        }
        let r = interleaver(SI_CODED);
        let mut u = [0f32; SI_CODED];
        for n in 0..SI_CODED {
            u[r[n]] = llr[n];
        }
        let bits = conv_decode(&u, SI_BITS);
        self.tel.subframes += 1;
        match si_from_bits(&bits) {
            Some(si) if si.spec == self.sm && (1..=3).contains(&si.alloc) => {
                self.tel.si_ok += 1;
                self.bad_si = 0;
                self.no_si_run = 0;
                self.good_at = self.now();
                self.si_seen = true;
                self.tel.si = Some(si);
                self.tel.state = self.tel.state.max(2);
                let (p, q) = phys_to_logical(si.alloc, si.frame, si.subframe);
                sd.valid = true;
                sd.si = si;
                sd.super_tag = self.n_sub - (si.frame * 4 + si.subframe) as i64;
                let tag = sd.super_tag;
                self.store[p][q] = sd;
                if self.store[p].iter().all(|s| s.valid && s.super_tag == tag) {
                    self.decode_logical(p);
                    for s in self.store[p].iter_mut() {
                        s.valid = false;
                    }
                }
            }
            _ => {
                self.tel.si_bad += 1;
                self.no_si_run += 1;
                if fit.metric > 0.5 {
                    self.bad_si = (self.bad_si - 1).max(0);
                } else {
                    self.bad_si += 1;
                }
            }
        }
        self.bs = sub0 + SUBFRAME_LEN as f64;
        self.n_sub += 1;
        if self.n_sub > 4 {
            self.tel.timing_drift_ppm =
                ((self.bs - self.bs_at_lock) / (self.n_sub as f64 * SUBFRAME_LEN as f64) - 1.0)
                    * 1e6;
        }
    }

    // ------------------------------------------------------------ one logical frame

    pub(super) fn decode_logical(&mut self, p: usize) {
        let Some(lay) = self.lay.clone() else { return };
        let l = &*lay;
        let si = self.store[p][3].si;
        let per_sub = l.sn * l.cols;
        let cell = |store: &[SubData; 4], pos: usize| -> (C, f32) {
            let s = &store[pos / per_sub];
            (
                s.z.get(pos % per_sub).copied().unwrap_or_default(),
                s.nv.get(pos % per_sub).copied().unwrap_or(1.0),
            )
        };
        self.tel.notes.clear();
        if si.multi_freq {
            self.tel.notes.push(
                "multi-frequency cooperation is signalled: the receiver stays on this frequency"
                    .into(),
            );
        }
        // service description channel
        if si.sdi_mod <= 2 {
            let mb = mod_bits(si.sdi_mod);
            let t = l.sdi_bits(si.sdi_mod);
            let mut v = vec![0f32; l.sdis_pos.len() * mb];
            for (i, &pos) in l.sdis_pos.iter().enumerate() {
                let (z, nv) = cell(&self.store[p], pos);
                demap(z, nv, si.sdi_mod, &mut v[i * mb..(i + 1) * mb], 1.0);
            }
            let r = interleaver(v.len());
            let mut uu = vec![0f32; v.len()];
            for (n, &x) in v.iter().enumerate() {
                if let Some(&k) = r.get(n) {
                    uu[k] = x;
                }
            }
            let mut bits = conv_decode(&uu, t);
            scramble_bits(&mut bits);
            let mut bytes = vec![0xFFu8; t.div_ceil(8)];
            for (i, &b) in bits.iter().enumerate() {
                if b == 0 {
                    bytes[i / 8] &= !(0x80 >> (i % 8));
                }
            }
            match parse_control_frame(&bytes) {
                Some(cf) => {
                    self.tel.sdc_ok += 1;
                    self.data_seen = true;
                    self.tel.state = 3;
                    self.tel.tables_ok += cf.tables_ok as u64;
                    self.tel.tables_bad += cf.tables_bad as u64;
                    if let Some(nit) = cf.nit {
                        let name = name_text(&nit.name);
                        self.tel.network = name;
                        self.tel.country = nit.country.clone();
                        self.tel.network_id = nit.network_id;
                        self.tel.freqs_mhz =
                            nit.freqs.iter().map(|&f| f as f64 * 10.0 / 1e6).collect();
                        self.network_decode();
                    }
                    if let Some(s) = cf.smct {
                        self.apply_smct(s);
                    }
                }
                None => self.tel.sdc_bad += 1,
            }
        } else {
            self.tel
                .notes
                .push("the service description channel uses a reserved constellation code".into());
        }
        // service data
        if si.hier != 0 {
            self.tel
                .notes
                .push("hierarchical modulation of the service data is not decoded".into());
            return;
        }
        if !si.uniform {
            self.tel
                .notes
                .push("unequal protection of the service data is not decoded".into());
            return;
        }
        if si.msd_mod > 2 {
            self.tel
                .notes
                .push("the service data uses a reserved constellation code".into());
            return;
        }
        let mb = mod_bits(si.msd_mod);
        let code = ldpc(si.rate_hi);
        let cw = l.codewords_for(si.msd_mod);
        let mut llr = vec![0f32; l.msds_pos.len() * mb];
        for (m, &pos) in l.msds_pos.iter().enumerate() {
            let (z, nv) = cell(&self.store[p], pos);
            demap(z, nv, si.msd_mod, &mut llr[m * mb..(m + 1) * mb], 1.0);
        }
        for v in llr.iter_mut() {
            *v = v.clamp(-60.0, 60.0);
        }
        let k = code.k();
        let mut info = vec![0u8; cw * k];
        let (mut iters, mut ok_words) = (0, 0);
        for c in 0..cw {
            let r = code.decode(
                &llr[c * LDPC_N..(c + 1) * LDPC_N],
                &mut info[c * k..(c + 1) * k],
                40,
            );
            iters += r.iterations;
            if r.ok {
                self.tel.blocks_ok += 1;
                ok_words += 1;
            } else {
                self.tel.blocks_bad += 1;
            }
        }
        if ok_words > 0 {
            self.bad_si = (self.bad_si - 1).max(0);
            self.no_data_run = 0;
            self.data_seen = true;
        } else {
            self.no_data_run += 1;
        }
        self.tel.codewords = cw;
        self.tel.ldpc_iterations = if cw > 0 {
            iters as f32 / cw as f32
        } else {
            0.0
        };
        self.tel.logical_frames += 1;
        scramble_bits(&mut info);
        let mut bytes = vec![0u8; info.len() / 8];
        for (i, &b) in info.iter().enumerate().take(bytes.len() * 8) {
            if b != 0 {
                bytes[i / 8] |= 0x80 >> (i % 8);
            }
        }
        self.tel.capacity_bytes = bytes.len();
        match parse_service_frame(&bytes) {
            Some(sf) => {
                self.tel.mux_ok += 1;
                self.apply_service_frame(&sf);
            }
            None => self.tel.mux_bad += 1,
        }
    }

    pub(super) fn network_decode(&mut self) {
        let t = &self.tel;
        let sig = format!(
            "{}|{}|{}|{:?}",
            t.network, t.country, t.network_id, t.freqs_mhz
        );
        if sig == self.reported_network {
            return;
        }
        self.reported_network = sig;
        let freqs: Vec<String> = t.freqs_mhz.iter().map(|f| format!("{f:.2} MHz")).collect();
        let d = Decode::new(
            ID,
            format!(
                "CDR network \"{}\" ({}), {}",
                t.network,
                t.country,
                freqs.join(", ")
            ),
        )
        .field("type", "network")
        .field("name", &t.network)
        .field("country", &t.country)
        .field("network id", format!("{:X}", t.network_id))
        .field("frequencies", freqs.join(", "));
        let line = format!("CDR: network \"{}\"", t.network);
        self.out_decodes.push(d);
        self.decodes += 1;
        self.say(line);
    }
}
