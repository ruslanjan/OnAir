// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Dibits and the decoding of one data unit.

use super::*;

impl P25Receiver {
    pub(super) fn level(&self, p: &Pend, c: usize) -> f32 {
        p.cal
            .level(self.ring.interp(p.start + (raw_of(c) * SPS) as f64))
    }

    pub(super) fn dibit(&self, p: &Pend, c: usize) -> u8 {
        match hard_level(self.level(p, c)) {
            1 => 0,
            3 => 1,
            -1 => 2,
            _ => 3,
        }
    }

    pub(super) fn bits(&self, p: &Pend, from: usize, n_dibits: usize, out: &mut [u8]) {
        for i in 0..n_dibits {
            let d = self.dibit(p, from + i);
            out[2 * i] = d >> 1;
            out[2 * i + 1] = d & 1;
        }
    }

    pub(super) fn handle(&mut self, p: Pend) {
        match p.unit {
            None => {
                let mut nb = [0u8; 64];
                self.bits(&p, 24, 32, &mut nb);
                let n = nid::decode(&nb);
                if !n.ok || ![HDU, TDU, LDU1, LDU2, TSBK, PDU, TDULC].contains(&n.duid) {
                    self.frames_bad += 1;
                    self.stats.nid_bad += 1;
                    return;
                }
                self.stats.nid(n.duid, n.errs);
                if let Some(c) = &mut self.call {
                    c.bits += 64;
                    c.errs += n.errs.max(0) as u64;
                }
                self.last_frame = p.start;
                let len = clean_len(n.duid);
                let ready = p.start + (raw_of(len) * SPS) as f64 + 4.0;
                self.pend.push(Pend {
                    ready: ready.max(0.0) as u64,
                    unit: Some((n.duid, n.nac, len)),
                    ..p
                });
            }
            Some((duid, nac, _)) => self.unit(&p, duid, nac),
        }
    }

    pub(super) fn good(&mut self, nac: i32, unit: &'static str) {
        self.frames_ok += 1;
        self.last_good = self.ring.n;
        self.last_unit = unit;
        if self.nac != Some(nac) {
            self.nac = Some(nac);
            self.dirty = true;
        }
    }

    /// 24 hexbits from six pieces of 20 dibits (Hamming 10,6 each) after RS (24, k).
    pub(super) fn ldu_hex(&self, p: &Pend, k: usize, out: &mut [u8]) -> bool {
        const HEX_OFF: [usize; 6] = [144, 236, 328, 420, 512, 604];
        let mut b = [0u8; 240];
        for (i, &o) in HEX_OFF.iter().enumerate() {
            self.bits(p, 56 + o, 20, &mut b[40 * i..40 * (i + 1)]);
        }
        let mut s = [0u8; 24];
        for (w, sv) in s.iter_mut().enumerate() {
            let mut cw = 0u16;
            for j in 0..10 {
                cw = (cw << 1) | u16::from(b[10 * w + j]);
            }
            *sv = hamming10_decode(cw).0 as u8;
        }
        let (ok, _) = rs::decode(&mut s, 24, k);
        out[..k].copy_from_slice(&s[..k]);
        ok
    }

    pub(super) fn unit(&mut self, p: &Pend, duid: i32, nac: i32) {
        let now = self.ring.n;
        match duid {
            HDU => {
                let mut b = [0u8; 648];
                self.bits(p, 56, 324, &mut b);
                let mut h = [0u8; 36];
                for (w, hv) in h.iter_mut().enumerate() {
                    let mut cw = 0u32;
                    for j in 0..18 {
                        cw = (cw << 1) | u32::from(b[18 * w + j]);
                    }
                    let (v, _) = golay18_decode(cw);
                    *hv = v.max(0) as u8;
                }
                let (ok, _) = rs::decode(&mut h, 36, 20);
                if !ok {
                    self.frames_bad += 1;
                    return;
                }
                self.good(nac, "HDU");
                let mut c = Crypto::default();
                let mut h20 = [0u8; 20];
                h20.copy_from_slice(&h[..20]);
                hdu_parse(&h20, &mut c);
                self.hdr = Some(c);
                if self.call.as_ref().is_some_and(|c| c.announced) {
                    self.end_call(false);
                }
                self.call = Some(Call {
                    nac,
                    src: -1,
                    dst: c.tg,
                    group: true,
                    alg: c.alg_id,
                    key: c.key_id,
                    start: now,
                    last: now,
                    ..Call::default()
                });
            }
            LDU1 | LDU2 => {
                let one = duid == LDU1;
                let frames = self.imbe_frames(p);
                let mut hex = [0u8; 16];
                let ok = self.ldu_hex(p, if one { 12 } else { 16 }, &mut hex);
                if !ok {
                    self.frames_bad += 1;
                }
                if self.call.is_none() {
                    self.call = Some(Call {
                        nac,
                        src: -1,
                        dst: -1,
                        alg: 0x80,
                        start: now,
                        last: now,
                        ..Call::default()
                    });
                }
                if let Some(c) = &mut self.call {
                    c.frames += 9;
                    c.last = now;
                }
                if !ok {
                    self.ldu_voice(&frames);
                    return;
                }
                self.good(nac, if one { "LDU1" } else { "LDU2" });
                if one {
                    let mut h12 = [0u8; 12];
                    h12.copy_from_slice(&hex[..12]);
                    let l = lc_parse(&h12);
                    if (l.lco == LC_GROUP || l.lco == LC_UNIT) && l.mfid <= 1 {
                        let group = l.lco == LC_GROUP;
                        let dst = if group { l.tg } else { l.dst };
                        let changed = self
                            .call
                            .as_ref()
                            .is_some_and(|c| c.announced && (c.src != l.src || c.dst != dst));
                        if changed {
                            self.end_call(false);
                            self.call = Some(Call {
                                nac,
                                src: -1,
                                dst: -1,
                                alg: 0x80,
                                start: now,
                                last: now,
                                frames: 9,
                                ..Call::default()
                            });
                        }
                        if let Some(c) = &mut self.call {
                            c.src = l.src;
                            c.dst = dst;
                            c.group = group;
                            c.emergency = l.svc_opts & 0x80 != 0;
                            if l.svc_opts & 0x40 != 0 && c.alg == 0x80 {
                                c.alg = -1; // encrypted, algorithm not known yet
                            }
                            if !c.announced {
                                c.announced = true;
                                let c = c.clone();
                                let d = self.call_decode(&c, Self::call_text(&c).to_string());
                                self.emit(d);
                                self.dirty = true;
                            }
                        }
                    }
                } else {
                    let mut c = Crypto::default();
                    es_parse(&hex, &mut c);
                    if let Some(call) = &mut self.call {
                        call.alg = c.alg_id;
                        call.key = c.key_id;
                    }
                }
                self.ldu_voice(&frames);
            }
            TDULC => {
                let mut b = [0u8; 288];
                self.bits(p, 56, 144, &mut b);
                let mut s = [0u8; 24];
                for w in 0..12 {
                    let mut cw = 0u32;
                    for j in 0..24 {
                        cw = (cw << 1) | u32::from(b[24 * w + j]);
                    }
                    let (mut d, _) = golay24_decode(cw);
                    if d < 0 {
                        d = (cw >> 12) as i32;
                    }
                    s[2 * w] = (d >> 6) as u8 & 63;
                    s[2 * w + 1] = d as u8 & 63;
                }
                let (ok, _) = rs::decode(&mut s, 24, 12);
                if ok {
                    self.good(nac, "TDULC");
                } else {
                    self.frames_bad += 1;
                }
                self.end_call(true);
            }
            TDU => {
                self.good(nac, "TDU");
                self.end_call(true);
            }
            TSBK => {
                for blk in 0..3 {
                    let mut lv = [0f32; 98];
                    for (i, v) in lv.iter_mut().enumerate() {
                        *v = self.level(p, 56 + 98 * blk + i);
                    }
                    let mut b = [0u8; 96];
                    let (_, end0) = trellis::decode(&lv, &mut b);
                    let (t, crc) = tsbk_parse(&b);
                    if !end0 || !crc {
                        self.frames_bad += 1;
                        self.stats.tsbk_bad += 1;
                        break;
                    }
                    self.stats.tsbk_ok += 1;
                    self.good(nac, "TSBK");
                    self.tsbk(&t, nac);
                    if t.last {
                        break;
                    }
                }
            }
            PDU => {
                let mut lv = [0f32; 98];
                for (i, v) in lv.iter_mut().enumerate() {
                    *v = self.level(p, 56 + i);
                }
                let mut b = [0u8; 96];
                let (_, end0) = trellis::decode(&lv, &mut b);
                let mut crc = 0u16;
                for &x in &b[80..96] {
                    crc = (crc << 1) | u16::from(x);
                }
                if !end0 || crc != trellis::crc_ccitt(&b[..80]) {
                    self.frames_bad += 1;
                    return;
                }
                self.good(nac, "PDU");
                let get = |from: usize, n: usize| {
                    b[from..from + n]
                        .iter()
                        .fold(0u32, |a, &x| (a << 1) | u32::from(x))
                };
                let out = b[2] != 0;
                let fmt = get(3, 5);
                let sap = get(10, 6);
                let llid = get(24, 24);
                let blocks = get(49, 7);
                let d = Decode::new(
                    super::super::ID,
                    format!(
                        "data packet {} LLID {llid}, SAP {sap}, {blocks} blocks",
                        if out { "to" } else { "from" }
                    ),
                )
                .field("nac", format!("{nac:03X}"))
                .field("llid", llid)
                .field("sap", sap)
                .field("format", format!("0x{fmt:02X}"))
                .field("blocks", blocks)
                .field("direction", if out { "outbound" } else { "inbound" });
                self.emit(d);
            }
            _ => {}
        }
    }
}
