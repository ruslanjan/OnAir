// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Radio-control and mesh link monitor, one protocol per mode: Reticulum / RNode (LoRa, the mesh crate's demodulator: one channel
// filter per bandwidth, one demodulator per spreading factor), and the FSK / DSSS links sharing one burst finder over the whole
// capture (MAVLink on SiK radios, FrSky D8 / D16, FlySky AFHDS / 2A, Futaba S-FHSS, Spektrum DSM2 / DSMX: every hop channel inside
// the band is heard). Receive only. Port of core/src/rclink/rc_rx.cpp.

use super::*;

impl RcReceiver {
    pub(super) fn add_frame(
        &mut self,
        d: Decoded,
        freq_hz: f64,
        snr: f32,
        raw: &[u8],
        out: &mut RxOutput,
    ) {
        let t = self.sec();
        self.n_ok += 1;
        self.last_good = t;
        self.last_snr = Some(snr);
        self.tables_due = true;
        let has_centre = self.tuned_hz.is_some();
        let freq = if has_centre {
            format!("{:.4} MHz", freq_hz / 1e6)
        } else {
            format!("{:+.1} kHz", freq_hz / 1e3)
        };
        let mut dec = Decode::new(
            self.id,
            format!("{} {} {}: {}", d.kind, proto_name(d.proto), d.id, d.detail),
        )
        .field("protocol", proto_name(d.proto))
        .field("id", &d.id)
        .field("type", &d.kind)
        .field("detail", &d.detail)
        .field("frequency", &freq)
        .field("snr_db", format!("{snr:.1}"))
        .field("encrypted", d.encrypted)
        .field("time_s", format!("{t:.4}"));
        if !raw.is_empty() {
            dec = dec.field("hex", hex_compact(&raw[..raw.len().min(64)]));
        }
        if let Some(v) = d.volt {
            dec = dec.field("battery_v", format!("{v:.2}"));
        }
        if let Some(a) = d.rel_alt {
            dec = dec.field("rel_alt_m", format!("{a:.1}"));
        }
        if let Some((lat, lon, alt)) = d.pos {
            dec = dec.field("alt_m", format!("{alt:.1}")).at(lat, lon);
        }
        out.decodes.push(dec);
        let i = match self.devices.iter().position(|x| x.id == d.id) {
            Some(i) => i,
            None => {
                if self.devices.len() >= DEV_MAX {
                    let old = (0..self.devices.len())
                        .min_by(|&a, &b| self.devices[a].last.total_cmp(&self.devices[b].last))
                        .unwrap_or(0);
                    self.devices.remove(old);
                }
                self.devices.push(Device {
                    id: d.id.clone(),
                    first: t,
                    ..Device::default()
                });
                self.devices.len() - 1
            }
        };
        let dv = &mut self.devices[i];
        dv.count += 1;
        dv.last = t;
        dv.kind = d.kind;
        dv.detail = d.detail;
        dv.freq_mhz = freq_hz / 1e6;
        if d.pos.is_some() {
            dv.pos = d.pos;
        }
    }

    pub(super) fn block(&mut self, x: &[Complex32], out: &mut RxOutput) {
        if !self.defs.is_empty() || self.proto == DSM {
            let mut b = std::mem::take(&mut self.bursts);
            b.clear();
            self.finder.feed(x, &mut b);
            for burst in &b {
                self.on_burst(burst, out);
            }
            self.bursts = b;
            if !self.dsm_pend.is_empty() {
                let budget = ((2.0 * x.len() as f64 / self.fs * 1000.0) as usize).max(4);
                self.dsm_drain(false, budget, out);
            }
            let keep = self
                .dsm_pend
                .iter()
                .map(|b| b.start - self.dsm_need())
                .min()
                .unwrap_or(i64::MAX);
            self.finder.trim(keep);
        }
        let mut frames = std::mem::take(&mut self.frames);
        for ci in 0..self.chains.len() {
            let c = &mut self.chains[ci];
            let from = c.buf.end();
            c.ch.process(x, &mut c.buf);
            if let Some(inv) = &mut c.inv {
                inv.scratch.clear();
                inv.scratch.extend(c.buf.at(from).iter().map(|v| v.conj()));
                inv.buf.append(&inv.scratch);
            }
            let mut keep = c.buf.end();
            for j in 0..c.decs.len() {
                let c = &mut self.chains[ci];
                frames.clear();
                c.decs[j].process(&c.buf, &mut frames);
                keep = keep.min(c.decs[j].oldest_needed());
                for f in frames.drain(..) {
                    self.on_lora(ci, ci * 16 + j, f, false, out);
                }
            }
            let c = &mut self.chains[ci];
            c.buf.trim(keep);
            let Some(inv) = &mut c.inv else { continue };
            let mut keep = inv.buf.end();
            for j in 0..inv.decs.len() {
                frames.clear();
                let inv = self.chains[ci].inv.as_mut().expect("inverted chain");
                inv.decs[j].process(&inv.buf, &mut frames);
                keep = keep.min(inv.decs[j].oldest_needed());
                for f in frames.drain(..) {
                    self.on_lora(ci, ci * 16 + 8 + j, f, true, out);
                }
            }
            if let Some(inv) = &mut self.chains[ci].inv {
                inv.buf.trim(keep);
            }
        }
        self.frames = frames;
        self.n_in += x.len() as i64;
    }

    pub(super) fn on_lora(
        &mut self,
        ci: usize,
        key: usize,
        f: RxFrame,
        inverted: bool,
        out: &mut RxOutput,
    ) {
        if self.proto == ELRS {
            let off = self.chains[ci].off_hz;
            self.on_elrs(f, off, inverted, out);
            return;
        }
        if !f.crc_ok {
            return;
        }
        let st = match self.reas.iter().position(|r| r.0 == key) {
            Some(i) => &mut self.reas[i].1,
            None => {
                self.reas.push((key, RnodeReassembly::default()));
                let n = self.reas.len() - 1;
                &mut self.reas[n].1
            }
        };
        let Some(pkt) = rnode_unframe(&f.payload, st) else {
            return;
        };
        let d = reticulum_parse(&pkt);
        if d.ok {
            let fq = self.centre() + f.cfo_hz;
            self.add_frame(d, fq, f.snr_db as f32, &pkt, out);
        } else {
            self.n_bad += 1;
        }
    }

    pub(super) fn on_burst(&mut self, b: &Burst, out: &mut RxOutput) {
        self.n_bursts += 1;
        if self.proto == DSM && self.fs >= 4e6 && b.bw_hz < 3.5e6 {
            if self.dsm_pend.len() >= 64 {
                self.dsm_pend.remove(0);
            }
            self.dsm_pend.push(*b);
            return;
        }
        let defs = self.defs.clone();
        for d in &defs {
            if b.bw_hz > 8.0 * d.rate + 200e3 {
                continue;
            }
            let (disc, actual) = discriminate(&self.finder, b, 1.2 * d.rate + 20e3, 8.0 * d.rate);
            if actual < 2.0 * d.rate || disc.is_empty() {
                continue;
            }
            let sps = actual / d.rate;
            let Some(hit) = find_sync(&disc, sps, &d.pattern, 1, d.kind == 3) else {
                continue;
            };
            let bytes = slice_bytes(&disc, sps, &hit, d.max_bytes, d.msb_first);
            if self.handle(d, &bytes, b, out) {
                break;
            }
        }
    }

    pub(super) fn handle(
        &mut self,
        d: &FskDef,
        bytes: &[u8],
        b: &Burst,
        out: &mut RxOutput,
    ) -> bool {
        let f = self.centre() + b.freq_hz;
        if d.kind == 0 {
            let Some(s) = sik_parse(bytes) else {
                return false;
            };
            let i = match self.sik_tail.iter().position(|t| t.0 == s.net_id) {
                Some(i) => i,
                None => {
                    if self.sik_tail.len() >= 16 {
                        self.sik_tail.remove(0);
                    }
                    self.sik_tail.push((s.net_id, Vec::new()));
                    self.sik_tail.len() - 1
                }
            };
            self.sik_tail[i].1.extend_from_slice(&s.data);
            let tail = self.sik_tail[i].1.clone();
            let (frames, used) = mavlink_scan(&tail);
            let any = !frames.is_empty();
            for mut x in frames {
                x.id = format!("net {}, {}", s.net_id, x.id);
                self.add_frame(x, f, b.snr_db, &tail[..used], out);
            }
            let t = &mut self.sik_tail[i].1;
            t.drain(..used.min(t.len()));
            if t.len() > 300 {
                t.clear();
            }
            if !any {
                let x = Decoded {
                    ok: true,
                    proto: SIK,
                    id: format!("net {}", s.net_id),
                    kind: if s.golay {
                        "SiK packet (ECC)"
                    } else {
                        "SiK packet"
                    }
                    .into(),
                    detail: format!(
                        "{} bytes, window {}, bonus {}, resend {}",
                        s.data.len(),
                        s.window,
                        u8::from(s.bonus),
                        u8::from(s.resend)
                    ),
                    ..Decoded::default()
                };
                self.add_frame(x, f, b.snr_db, &s.data, out);
            }
            return true;
        }
        let x = match d.kind {
            1 => frsky_d8_parse(bytes),
            2 => frsky_x_parse(bytes),
            4 => sfhss_parse(bytes),
            _ => flysky_parse(bytes),
        };
        if !x.ok {
            return false;
        }
        let raw = if d.kind == 1 {
            &bytes[..bytes.len().min(20)]
        } else {
            bytes
        };
        self.add_frame(x, f, b.snr_db, raw, out);
        true
    }

    pub(super) fn dsm_need(&self) -> i64 {
        ((24 + 128 + 19 * 64 + 96) as f64 * self.fs / 1e6) as i64
    }

    pub(super) fn dsm_drain(&mut self, all: bool, mut budget: usize, out: &mut RxOutput) {
        self.dsm_pend.sort_by_key(|b| b.start);
        let need = self.dsm_need();
        let mut i = 0;
        while i < self.dsm_pend.len() {
            let b0 = self.dsm_pend[i];
            if !all && b0.start + need > self.finder.end() {
                break;
            }
            if b0.start >= self.dsm_done_span.0 && b0.start <= self.dsm_done_span.1 {
                i += 1;
                continue;
            }
            let mut fq = vec![b0.freq_hz];
            if let Some(c) = self.tuned_hz {
                let ch = 2400e6 + ((c + b0.freq_hz - 2400e6) / 1e6).round() * 1e6 - c;
                if (ch - b0.freq_hz).abs() > 50e3 {
                    fq.push(ch);
                }
            }
            fq.push(b0.freq_hz - 400e3);
            fq.push(b0.freq_hz + 400e3);
            if budget < fq.len() {
                break;
            }
            for f in fq {
                budget -= 1;
                let b = Burst {
                    freq_hz: f,
                    start: (b0.start - need).max(self.finder.begin()),
                    end: (b0.start + need).min(self.finder.end()),
                    ..b0
                };
                if self.dsm_try(&b, out) {
                    break;
                }
            }
            i += 1;
        }
        self.dsm_pend.drain(..i);
    }

    pub(super) fn dsm_try(&mut self, b: &Burst, out: &mut RxOutput) -> bool {
        let (disc, actual) = discriminate(&self.finder, b, 1.3e6, 4e6);
        if actual < 3.5e6 || disc.is_empty() {
            return false;
        }
        let sps = actual / 1e6;
        let mut best: Option<(SyncHit, usize, usize)> = None;
        for row in 0..5 {
            for col in 0..8 {
                let k = dsm_codes(row, col);
                let pat: Vec<u8> = (0..64)
                    .map(|j| (k.sop >> j & 1) as u8)
                    .chain((0..64).map(|j| (!k.sop >> j & 1) as u8))
                    .collect();
                if let Some(h) = find_sync(&disc, sps, &pat, 16, false)
                    && best.is_none_or(|(bh, _, _)| h.errors < bh.errors)
                {
                    best = Some((h, row, col));
                }
            }
        }
        let Some((hit, row, col)) = best else {
            return false;
        };
        let k = dsm_codes(row, col);
        let chips = slice_bytes(&disc, sps, &hit, 19 * 8, false);
        if chips.len() < 19 * 8 {
            return false;
        }
        let mut v = [0u8; 19];
        for (s, vs) in v.iter_mut().enumerate() {
            let c = u64::from_le_bytes(chips[8 * s..8 * s + 8].try_into().unwrap_or([0; 8]));
            let (x, e) = dsm_despread(&k, c);
            if e > 14 {
                return false;
            }
            *vs = x;
        }
        if v[0] != 16 {
            return false;
        }
        let cfo = hit.offset * actual / (2.0 * std::f64::consts::PI);
        if cfo.abs() > 600e3 {
            return false;
        }
        let at = b.start + (hit.position * (self.fs / 4e6).floor().max(1.0)).round() as i64;
        if self
            .dsm_done
            .iter()
            .any(|w| at > w.0 - (64.0 * self.fs / 1e6) as i64 && at < w.1)
        {
            return true;
        }
        let f = self.centre() + b.freq_hz + cfo;
        let rf = self.tuned_hz.and_then(|_| {
            let n = ((f - 2400e6) / 1e6).round();
            ((0.0..80.0).contains(&n) && (f - 2400e6 - n * 1e6).abs() < 300e3).then_some(n as i32)
        });
        let mut x = dsm_parse(&v[1..], rf, Some(row));
        if !x.ok {
            return false;
        }
        self.dsm_done_span = (
            at - (160.0 * self.fs / 1e6) as i64,
            at + (19.0 * 64.0 * self.fs / 1e6) as i64,
        );
        self.dsm_done.push((at, self.dsm_done_span.1));
        if self.dsm_done.len() > 16 {
            self.dsm_done.remove(0);
        }
        x.detail += &format!(", pn row {row}, SOP column {col}");
        self.add_frame(x, f, b.snr_db, &v[1..], out);
        true
    }
}
