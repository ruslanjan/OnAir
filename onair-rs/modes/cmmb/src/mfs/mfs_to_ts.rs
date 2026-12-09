// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn parse_sub(sf: &[u8]) -> Option<SubHeader> {
    if sf.len() < 6 {
        return None;
    }
    let hl = sf[0] as usize;
    if hl < 2 || hl + 4 > sf.len() || crc32(&sf[..hl]) != be32(sf, hl)? {
        return None;
    }
    let f = sf[1];
    let mut b = Bits::new(&sf[..hl], 16);
    let mut h = SubHeader {
        header_bytes: hl + 4,
        ..Default::default()
    };
    if f & 0x80 != 0 {
        h.start_time = b.take(32);
    }
    let (mut nv, mut na) = (0, 0);
    if f & 0x40 != 0 {
        h.vid_len = b.take(21) as usize;
        nv = b.take(3);
    }
    if f & 0x20 != 0 {
        h.aud_len = b.take(21) as usize;
        na = b.take(3);
    }
    if f & 0x10 != 0 {
        h.data_len = b.take(21) as usize;
        b.take(3);
    }
    if f & 0x08 != 0 {
        for i in 0..nv {
            let algo = b.take(3) as u8;
            if i == 0 {
                h.vid_algo = Some(algo);
            }
            let (br, disp, res, fr) = (b.take(1), b.take(1), b.take(1), b.take(1));
            b.take(1);
            if br == 1 {
                b.take(16);
            }
            if disp == 1 {
                b.take(16);
            }
            if res == 1 {
                b.take(24);
            }
            if fr == 1 {
                b.take(8);
            }
        }
        for j in 0..na {
            let algo = b.take(4) as u8;
            if j == 0 {
                h.aud_algo = Some(algo);
            }
            let (br, sr, desc) = (b.take(1), b.take(1), b.take(1));
            b.take(1);
            if br == 1 {
                b.take(16);
            }
            if sr == 1 {
                b.take(8);
            }
            if desc == 1 {
                b.take(24);
            }
        }
    }
    Some(h)
}

impl ControlTables {
    /// One table (a whole subframe of frame 0, its CRC-32 at the end). True when it was read.
    pub fn parse(&mut self, t: &[u8]) -> bool {
        if !crc_ok(t) {
            return false;
        }
        let body = &t[..t.len() - 4];
        let mut b = Bits::new(body, 8);
        let end = body.len() * 8;
        match t[0] {
            TABLE_NIT => {
                b.take(8); // update number, reserved
                b.take(40); // system time
                b.take(24); // country code
                b.take(4);
                let id = b.take(12) as u16;
                let n = b.take(8) as usize;
                let mut name = Vec::new();
                for _ in 0..n {
                    name.push(b.take(8) as u8);
                }
                b.take(8); // this frequency number
                let f = b.take(32) as u64;
                if b.pos > end {
                    return false;
                }
                self.network_id = Some(id);
                self.network_name = Some(String::from_utf8_lossy(&name).into_owned());
                self.frequency_hz = Some(f * 10);
                true
            }
            TABLE_CMCT => {
                b.take(8); // frequency point
                b.take(8); // update number, reserved
                let n = b.take(6) as usize;
                b.take(2);
                let mut v = Vec::new();
                for _ in 0..n {
                    let mut e = CmctEntry {
                        mf_id: b.take(6) as u8,
                        rs: b.take(2) as u8,
                        interleave: b.take(2) as u8,
                        ldpc: b.take(2) as u8,
                        modulation: b.take(2) as u8,
                        ..Default::default()
                    };
                    b.take(1);
                    e.scrambler = b.take(3) as u8;
                    let ns = b.take(6) as usize;
                    b.take(2);
                    for _ in 0..ns {
                        b.take(2);
                        e.slots.push(b.take(6) as u8);
                    }
                    let nsub = b.take(4) as usize;
                    b.take(4);
                    for _ in 0..nsub {
                        b.take(8);
                        e.service_ids.push(b.take(16) as u16);
                    }
                    if b.pos > end {
                        return false;
                    }
                    v.push(e);
                }
                self.multiplex = v;
                true
            }
            TABLE_CSCT => {
                b.take(16); // length
                b.take(16); // section number, count
                b.take(8); // update number, reserved
                let n = b.take(16) as usize;
                let mut v = Vec::new();
                for _ in 0..n.min(4096) {
                    let id = b.take(16) as u16;
                    b.take(8); // frequency point
                    if b.pos > end {
                        return false;
                    }
                    v.push(id);
                }
                self.services = v;
                true
            }
            _ => false,
        }
    }

    /// Builds the tables (the generator).
    pub fn build(&self) -> Vec<Vec<u8>> {
        let fin = |w: BitW| {
            let mut v = w.v;
            let c = crc32(&v);
            v.extend_from_slice(&c.to_be_bytes());
            v
        };
        let mut out = Vec::new();
        let mut w = BitW::default();
        w.put(TABLE_NIT as u32, 8);
        w.put(0, 8);
        w.put(0, 40);
        w.put(0x43_484E, 24); // "CHN"
        w.put(0, 4);
        w.put(self.network_id.unwrap_or(0) as u32 & 0xFFF, 12);
        let name = self.network_name.clone().unwrap_or_default();
        let name = &name.as_bytes()[..name.len().min(255)];
        w.put(name.len() as u32, 8);
        for &c in name {
            w.put(c as u32, 8);
        }
        w.put(0, 8);
        w.put((self.frequency_hz.unwrap_or(0) / 10) as u32, 32);
        w.put(8, 4); // 8 MHz
        w.put(0, 4);
        out.push(fin(w));
        let mut w = BitW::default();
        w.put(TABLE_CMCT as u32, 8);
        w.put(0, 8);
        w.put(0, 8);
        w.put(self.multiplex.len() as u32, 6);
        w.put(0, 2);
        for e in &self.multiplex {
            w.put(e.mf_id as u32, 6);
            w.put(e.rs as u32, 2);
            w.put(e.interleave as u32, 2);
            w.put(e.ldpc as u32, 2);
            w.put(e.modulation as u32, 2);
            w.put(0, 1);
            w.put(e.scrambler as u32, 3);
            w.put(e.slots.len() as u32, 6);
            w.put(0, 2);
            for &s in &e.slots {
                w.put(0, 2);
                w.put(s as u32, 6);
            }
            w.put(e.service_ids.len() as u32, 4);
            w.put(0, 4);
            for (i, &s) in e.service_ids.iter().enumerate() {
                w.put(i as u32, 4);
                w.put(0, 4);
                w.put(s as u32, 16);
            }
        }
        out.push(fin(w));
        let mut w = BitW::default();
        w.put(TABLE_CSCT as u32, 8);
        w.put((7 + 3 * self.services.len()) as u32, 16);
        w.put(0, 16);
        w.put(0, 8);
        w.put(self.services.len() as u32, 16);
        for &s in &self.services {
            w.put(s as u32, 16);
            w.put(0, 8);
        }
        out.push(fin(w));
        out
    }
}

impl MfsToTs {
    pub fn new() -> Self {
        MfsToTs {
            cc: vec![0; 8192],
            version: 0,
            programs: 0,
            audio: 0,
            audio_type: [0; 64],
            stats: vec![MfStat::default(); 64],
            control: ControlTables::default(),
            control_seen: false,
            ts_packets: 0,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    pub(super) fn section(&mut self, pid: u16, s: Vec<u8>, out: &mut Vec<[u8; TS_PACKET]>) {
        let s = finish_section(s);
        let cc = &mut self.cc[pid as usize];
        section_packets(pid, &s, cc, out);
    }

    pub(super) fn service_id(&self, mf: usize) -> u16 {
        self.control
            .multiplex
            .iter()
            .find(|e| e.mf_id as usize == mf)
            .and_then(|e| e.service_ids.first().copied())
            .unwrap_or(mf as u16)
    }

    pub(super) fn tables(&mut self, out: &mut Vec<[u8; TS_PACKET]>) {
        let v = (self.version & 31) << 1;
        let mut pat = vec![0x00, 0xB0, 0, (TSID >> 8) as u8, TSID as u8, 0xC1 | v, 0, 0];
        let mut sdt = vec![0x42, 0xF0, 0, (TSID >> 8) as u8, TSID as u8, 0xC1 | v, 0, 0];
        sdt.extend_from_slice(&[(ONID >> 8) as u8, ONID as u8, 0xFF]);
        let net = self
            .control
            .network_name
            .clone()
            .unwrap_or_else(|| "CMMB".into());
        for mf in 1..40usize {
            if self.programs & (1 << mf) == 0 {
                continue;
            }
            let pmt = 0x20 + mf as u16;
            pat.extend_from_slice(&[0, mf as u8, 0xE0 | (pmt >> 8) as u8, pmt as u8]);
            let name = format!("CMMB service {} (MF {mf})", self.service_id(mf));
            let mut d = vec![0x48, 0, 0x01, net.len().min(60) as u8];
            d.extend_from_slice(&net.as_bytes()[..net.len().min(60)]);
            d.push(name.len() as u8);
            d.extend_from_slice(name.as_bytes());
            d[1] = (d.len() - 2) as u8;
            sdt.extend_from_slice(&[
                0,
                mf as u8,
                0xFC,
                0x80 | (d.len() >> 8) as u8,
                d.len() as u8,
            ]);
            sdt.extend_from_slice(&d);
        }
        self.section(0, pat, out);
        for mf in 1..40usize {
            if self.programs & (1 << mf) == 0 {
                continue;
            }
            let (vp, ap) = (0x100 + mf as u16, 0x180 + mf as u16);
            let mut s = vec![0x02, 0xB0, 0, 0, mf as u8, 0xC1 | v, 0, 0];
            s.extend_from_slice(&[0xE0 | (vp >> 8) as u8, vp as u8, 0xF0, 0]);
            s.extend_from_slice(&[0x1B, 0xE0 | (vp >> 8) as u8, vp as u8, 0xF0, 0]);
            if self.audio & (1 << mf) != 0 {
                let t = if self.audio_type[mf] == 0 {
                    0x0F
                } else {
                    self.audio_type[mf]
                };
                s.extend_from_slice(&[t, 0xE0 | (ap >> 8) as u8, ap as u8]);
                if t == 0x14 {
                    s.extend_from_slice(&[0xF0, 6, 0x05, 4, b'D', b'R', b'A', b'1']);
                } else {
                    s.extend_from_slice(&[0xF0, 0]);
                }
            }
            self.section(0x20 + mf as u16, s, out);
        }
        self.section(0x11, sdt, out);
    }

    pub(super) fn pes(
        &mut self,
        pid: u16,
        sid: u8,
        es: &[u8],
        pts: u64,
        out: &mut Vec<[u8; TS_PACKET]>,
    ) {
        let pes = make_pes(sid, Some(pts as f64 / 90000.0), es, sid == 0xE0);
        let cc = &mut self.cc[pid as usize];
        pes_packets(pid, &pes, cc, (sid == 0xE0).then_some(pts), out);
    }

    /// One whole multiplex frame. False when it is not a valid frame.
    pub fn feed(&mut self, f: &[u8], out: &mut Vec<[u8; TS_PACKET]>) -> bool {
        let Some(h) = parse_mf_header(f) else {
            return false;
        };
        if h.total + h.payload() > f.len() {
            return false;
        }
        let n0 = out.len();
        let mf = h.mf_id as usize;
        let st = &mut self.stats[mf];
        st.frames += 1;
        st.bytes += (h.total + h.payload()) as u64;
        let mut cur = h.total;
        let mut tables_due = false;
        for &len in &h.subframes {
            let sf = &f[cur..cur + len];
            cur += len;
            if mf == 0 {
                if self.control.parse(sf) {
                    self.control_seen = true;
                }
                continue;
            }
            let Some(sh) = parse_sub(sf) else { continue };
            self.stats[mf].subframes += 1;
            if sh.vid_algo.is_some() {
                self.stats[mf].vid_algo = sh.vid_algo;
            }
            if sh.aud_algo.is_some() {
                self.stats[mf].aud_algo = sh.aud_algo;
            }
            let body = &sf[sh.header_bytes.min(sf.len())..];
            let have_vid = sh.vid_len > 0 && sh.vid_algo.is_none_or(|a| a == 1);
            let have_aud = sh.aud_len > 0 && sh.aud_algo.is_some_and(|a| a <= 2);
            let mut emitted = false;
            if have_vid
                && let Some(units) = body
                    .get(..sh.vid_len)
                    .and_then(|s| parse_video_section(s, sh.start_time))
            {
                if self.programs & (1 << mf) == 0 {
                    self.programs |= 1 << mf;
                    self.version = self.version.wrapping_add(1);
                    tables_due = true;
                }
                if tables_due {
                    self.tables(out);
                    tables_due = false;
                }
                for u in units {
                    let au = depacketize_h264(&mux_payloads(u.data, 0));
                    if au.is_empty() {
                        continue;
                    }
                    self.pes(0x100 + mf as u16, 0xE0, &au, u.pts, out);
                    self.stats[mf].video_aus += 1;
                    emitted = true;
                }
            }
            if have_aud
                && let Some(units) = body
                    .get(sh.vid_len..sh.vid_len + sh.aud_len)
                    .and_then(|s| parse_audio_section(s, sh.start_time))
            {
                let algo = sh.aud_algo.unwrap_or(1);
                let t = if algo == 0 { 0x14 } else { 0x0F };
                for u in units {
                    for p in mux_payloads(u.data, 1) {
                        let es = audio_es(p, algo);
                        if es.is_empty()
                            || (t == 0x14 && (es.len() < 6 || es[0] != 0x7F || es[1] != 0xFF))
                        {
                            continue;
                        }
                        if self.programs & (1 << mf) == 0
                            || self.audio & (1 << mf) == 0
                            || self.audio_type[mf] != t
                        {
                            self.programs |= 1 << mf;
                            self.audio |= 1 << mf;
                            self.audio_type[mf] = t;
                            self.version = self.version.wrapping_add(1);
                            self.tables(out);
                        }
                        self.pes(0x180 + mf as u16, 0xC0, &es, u.pts, out);
                        self.stats[mf].audio_aus += 1;
                        emitted = true;
                    }
                }
            }
            let aus = self.stats[mf].video_aus + self.stats[mf].audio_aus;
            if emitted && aus % 32 == 1 {
                self.tables(out);
            }
        }
        self.ts_packets += (out.len() - n0) as u64;
        true
    }
}
