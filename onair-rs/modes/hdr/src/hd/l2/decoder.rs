// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The decoding logic is adapted from nrsc5 (GPL-3.0, Theori, Clayton Smith and contributors, https://github.com/theori-io/nrsc5): the
// transfer frame and PDU parsing from src/frame.c, the SIS messages from src/pids.c, the ID3, SIG and LOT handling from src/output.c.
// Port of `core/src/hdr/hdr_l2.cpp`, `hdr_l2_aas.cpp` and the decoder half of `hdr_l2_enc.cpp`.

use super::*;

impl L2Decoder {
    pub fn new() -> Self {
        L2Decoder {
            now: 0.0,
            sis: Box::new(Sis::new()),
            progs: BTreeMap::new(),
            sig_services: Vec::new(),
            sig_raw: Vec::new(),
            lots: BTreeMap::new(),
            lot_version: 0,
            port_count: BTreeMap::new(),
            fixed: Default::default(),
            pci_ok: [0; 3],
            pci_bad: [0; 3],
            pdus: 0,
            aas_ok: 0,
            aas_bad: 0,
            pids_ok: 0,
            pids_bad: 0,
            last_psd: -1e9,
            last_data: -1e9,
            events: Vec::new(),
        }
    }

    /// Forget everything (a new station).
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// A new block sync: restart the HDLC streams and the fixed data sync, keep the station.
    pub fn reset_transport(&mut self) {
        self.fixed = Default::default();
        for p in self.progs.values_mut() {
            p.psd.clear();
            p.psd_open = false;
        }
    }

    pub fn set_time(&mut self, sec: f64) {
        self.now = sec;
    }

    pub fn pci_ok(&self, c: usize) -> u64 {
        self.pci_ok[chan(c)]
    }
    pub fn pci_bad(&self, c: usize) -> u64 {
        self.pci_bad[chan(c)]
    }

    pub(super) fn say(&mut self, s: impl Into<String>) {
        if self.events.len() < 256 {
            self.events.push(L2Event::Log(s.into()));
        }
    }
    pub(super) fn event(&mut self, e: L2Event) {
        if self.events.len() < 256 {
            self.events.push(e);
        }
    }

    pub(super) fn prog(&mut self, n: i32) -> &mut Prog {
        self.progs.entry(n).or_insert_with(|| Prog {
            p: HdrProgram::new(n),
            psd: Vec::new(),
            psd_open: false,
            rate: [0.0; 3],
            rate_init: [false; 3],
            bytes_now: [0; 3],
        })
    }

    // ------------------------------------------------------------ PIDS / SIS (nrsc5 pids.c)

    /// A PIDS frame (80 descrambled bits in L1 order).
    pub fn push_pids(&mut self, bits: &[u8]) {
        if bits.len() < 80 {
            return;
        }
        let mut p = [0u8; 80];
        for (i, v) in p.iter_mut().enumerate() {
            *v = bits[((i >> 3) << 3) + 7 - (i & 7)] & 1;
        }
        let mut rx = 0u16;
        for &b in &p[68..80] {
            rx = (rx << 1) | b as u16;
        }
        if crc12(&p) != rx {
            self.pids_bad += 1;
            return;
        }
        self.pids_ok += 1;
        if p[0] == 0 {
            self.sis_decode(&p[1..]);
        }
    }

    pub(super) fn sis_decode(&mut self, bits: &[u8]) {
        const SIZES: [i32; 16] = [
            32, 22, 58, 32, 27, 58, 27, 22, 58, 58, 27, -1, -1, -1, -1, -1,
        ];
        let payloads = bits[0] as usize + 1;
        let mut off = 1usize;
        if self.sis.alert_done {
            self.sis.alert_timeout += 1;
        }
        for _ in 0..payloads {
            if off > 59 {
                break;
            }
            let id = get_bits(bits, &mut off, 4) as usize;
            let sz = SIZES[id];
            if sz < 0 || off as i32 > 63 - sz {
                break;
            }
            let b = &bits[off..(off + sz as usize).min(bits.len())];
            self.sis_message(id, b);
            off += sz as usize;
        }
        let s = &mut self.sis;
        if s.alert_done && s.alert_timeout >= 16 {
            s.alert_done = false;
            s.alert_seq = -1;
            s.alert_len = -1;
            s.alert_have = [false; 64];
        }
    }

    pub(super) fn sis_message(&mut self, id: usize, b: &[u8]) {
        let mut o = 0usize;
        let mut log: Option<String> = None;
        let mut alert = false;
        let s = &mut *self.sis;
        let c5 = |v: u32| CHARS5[(v & 31) as usize] as char;
        match id {
            0 => {
                let mut cc = String::new();
                cc.push(c5(get_bits(b, &mut o, 5)));
                cc.push(c5(get_bits(b, &mut o, 5)));
                o += 3;
                let fac = get_bits(b, &mut o, 19) as i32;
                s.country = cc;
                s.facility = fac;
            }
            1 => {
                let mut n: String = (0..4).map(|_| c5(get_bits(b, &mut o, 5))).collect();
                while n.ends_with(' ') {
                    n.pop();
                }
                if b.get(o) == Some(&0) && b.get(o + 1) == Some(&1) {
                    n.push_str("-FM");
                }
                if n != s.short_name {
                    log = Some(format!("HD Radio: call sign {n}"));
                    s.short_name = n;
                }
            }
            2 => {
                let last = get_bits(b, &mut o, 3) as usize;
                let cur = get_bits(b, &mut o, 3) as usize;
                let mut t = 55;
                let seq = get_bits(b, &mut t, 3) as i32;
                if seq != s.long_seq {
                    s.long_name = [0; 57];
                    s.long_have = [false; 8];
                    s.long_seq = seq;
                    s.long_done = false;
                }
                for j in 0..7 {
                    s.long_name[cur * 7 + j] = get_bits(b, &mut o, 7) as u8;
                }
                s.long_have[cur] = true;
                if !s.long_done && s.long_have[..=last].iter().all(|&h| h) {
                    s.long_done = true;
                }
            }
            4 => {
                let first = b.first().copied().unwrap_or(0);
                o += 1;
                if first != 0 {
                    s.lat = get_signed(b, &mut o, 22) as f64 / 8192.0;
                    s.alt = (s.alt & 0x0F0) | ((get_bits(b, &mut o, 4) as i32) << 8);
                } else {
                    s.lon = get_signed(b, &mut o, 22) as f64 / 8192.0;
                    s.alt = (s.alt & 0xF00) | ((get_bits(b, &mut o, 4) as i32) << 4);
                }
            }
            5 => {
                let cur = get_bits(b, &mut o, 5) as usize;
                let seq = get_bits(b, &mut o, 2) as i32;
                if cur == 0 {
                    if seq != s.msg_seq {
                        s.msg = [0; 264];
                        s.msg_have = [false; 32];
                        s.msg_seq = seq;
                        s.msg_done = false;
                    }
                    o += 1;
                    s.msg_enc = get_bits(b, &mut o, 3) as i32;
                    s.msg_len = get_bits(b, &mut o, 8) as i32;
                    s.msg_ck = get_bits(b, &mut o, 7) as i32;
                    for j in 0..4 {
                        s.msg[j] = get_bits(b, &mut o, 8) as u8;
                    }
                } else {
                    o += 3;
                    for j in 0..6 {
                        s.msg[cur * 6 - 2 + j] = get_bits(b, &mut o, 8) as u8;
                    }
                }
                s.msg_have[cur] = true;
                if s.msg_seq >= 0 && !s.msg_done {
                    let n = ((s.msg_len + 7) / 6) as usize;
                    if s.msg_have[..n.min(32)].iter().all(|&h| h) {
                        let len = s.msg_len as usize;
                        let sum: u32 = s.msg[..len].iter().map(|&c| c as u32).sum();
                        let sum = (((sum >> 8) & 0x7F) + (sum & 0xFF)) & 0x7F;
                        if sum as i32 == s.msg_ck {
                            s.msg_done = true;
                        }
                    }
                }
            }
            6 | 10 => {
                let cat = get_bits(b, &mut o, 2);
                if cat == 0 {
                    let acc = get_bits(b, &mut o, 1) as i32;
                    let pn = get_bits(b, &mut o, 6) as usize;
                    let ptype = get_bits(b, &mut o, 8) as i32;
                    o += 5;
                    let se = get_bits(b, &mut o, 5) as i32;
                    s.asd[pn] = Asd {
                        access: acc,
                        ptype,
                        sound: se,
                    };
                } else if cat == 1 {
                    let access = get_bits(b, &mut o, 1) as i32;
                    let dtype = get_bits(b, &mut o, 9) as i32;
                    o += 3;
                    let mime = get_bits(b, &mut o, 12) as i32;
                    let d = Dsd {
                        access,
                        dtype,
                        mime,
                    };
                    if !s.dsd.contains(&d) && s.dsd.len() < 16 {
                        s.dsd.push(d);
                    }
                }
            }
            8 => {
                let cur = get_bits(b, &mut o, 4) as usize;
                let slogan = b.get(o).copied().unwrap_or(0) != 0;
                o += 1;
                if !slogan {
                    if cur >= 2 {
                        return;
                    }
                    if cur == 0 {
                        let enc = get_bits(b, &mut o, 3) as i32;
                        let app = get_bits(b, &mut o, 1) as i32;
                        let len = get_bits(b, &mut o, 1) as i32 + 1;
                        let mut first = [0u8; 6];
                        for f in first.iter_mut() {
                            *f = get_bits(b, &mut o, 8) as u8;
                        }
                        if enc != s.uname_enc
                            || app != s.uname_append
                            || len != s.uname_len
                            || first != s.uname[..6]
                        {
                            s.uname = [0; 16];
                            s.uname_have = [false; 16];
                            s.uname_done = false;
                        }
                        s.uname_enc = enc;
                        s.uname_append = app;
                        s.uname_len = len;
                        s.uname[..6].copy_from_slice(&first);
                    } else {
                        o += 5;
                        for j in 0..6 {
                            s.uname[cur * 6 + j] = get_bits(b, &mut o, 8) as u8;
                        }
                    }
                    s.uname_have[cur] = true;
                    if s.uname_len >= 0
                        && !s.uname_done
                        && s.uname_have[..s.uname_len as usize].iter().all(|&h| h)
                    {
                        s.uname_done = true;
                    }
                } else {
                    if cur == 0 {
                        s.slogan_enc = get_bits(b, &mut o, 3) as i32;
                        o += 3;
                        s.slogan_len = get_bits(b, &mut o, 7) as i32;
                        for j in 0..5 {
                            s.slogan[j] = get_bits(b, &mut o, 8) as u8;
                        }
                    } else {
                        o += 5;
                        for j in 0..6 {
                            let k = cur * 6 - 1 + j;
                            let v = get_bits(b, &mut o, 8) as u8;
                            if k < 127 {
                                s.slogan[k] = v;
                            }
                        }
                    }
                    s.slogan_have[cur] = true;
                    if s.slogan_len >= 0 && !s.slogan_done {
                        let n = ((s.slogan_len + 6) / 6) as usize;
                        if s.slogan_have[..n.min(16)].iter().all(|&h| h) {
                            s.slogan_done = true;
                        }
                    }
                }
            }
            9 => {
                let cur = get_bits(b, &mut o, 6) as usize;
                let seq = get_bits(b, &mut o, 2) as i32;
                o += 2;
                s.alert_timeout = 0;
                if cur == 0 {
                    if seq != s.alert_seq {
                        s.alert = [0; 512];
                        s.alert_have = [false; 64];
                        s.alert_seq = seq;
                        s.alert_done = false;
                    }
                    s.alert_enc = get_bits(b, &mut o, 3) as i32;
                    s.alert_len = get_bits(b, &mut o, 9) as i32;
                    s.alert_crc = get_bits(b, &mut o, 7) as i32;
                    s.alert_cnt = 1 + 2 * get_bits(b, &mut o, 5) as i32;
                    for j in 0..3 {
                        s.alert[j] = get_bits(b, &mut o, 8) as u8;
                    }
                } else {
                    for j in 0..6 {
                        let k = cur * 6 - 3 + j;
                        let v = get_bits(b, &mut o, 8) as u8;
                        if k < 500 {
                            s.alert[k] = v;
                        }
                    }
                }
                s.alert_have[cur] = true;
                if s.alert_len >= 0 && !s.alert_done {
                    let n = (((s.alert_len + 8) / 6) as usize).min(64);
                    let len = s.alert_len as usize;
                    if s.alert_have[..n].iter().all(|&h| h)
                        && crc7(&s.alert[..len]) == s.alert_crc
                        && s.alert_cnt >= 7
                        && s.alert_len >= s.alert_cnt
                    {
                        s.alert_done = true;
                        alert = true;
                    }
                }
            }
            _ => {}
        }
        if let Some(l) = log {
            self.say(l);
        }
        if alert {
            self.say("HD Radio: emergency alert received");
            self.event(L2Event::Alert);
        }
    }

    // ------------------------------------------------------------ transfer frames (nrsc5 frame.c)

    /// A transfer frame of a logical channel (0 = P1, 1 = P3, 2 = P4), descrambled bits. True when its header (PCI) was good.
    pub fn push_transfer(&mut self, bits: &[u8], channel: usize) -> bool {
        let len = bits.len();
        let mut pdu = Vec::new();
        let Some(g) = frame_geom(len) else {
            return false;
        };
        let Some(pci) = unpack_transfer(bits, &mut pdu) else {
            return false;
        };
        let channel = chan(channel);
        let Some((m, _)) = match_pci(pci, g.pci_len) else {
            self.pci_bad[channel] += 1;
            return false;
        };
        self.pci_ok[channel] += 1;
        for p in self.progs.values_mut() {
            p.bytes_now[channel] = 0;
        }
        self.frame_process(&mut pdu, channel, m);
        // audio bit rate of each program on this channel, averaged over about 4 seconds
        let dur = if matches!(len, 146_176 | 24_000 | 30_000) {
            65536.0 / 44100.0
        } else {
            65536.0 / 44100.0 / 8.0
        };
        let a = (dur / 4.0f64).min(1.0);
        for p in self.progs.values_mut() {
            let r = p.bytes_now[channel] as f64 / dur;
            if !p.rate_init[channel] {
                if p.bytes_now[channel] != 0 {
                    p.rate[channel] = r;
                    p.rate_init[channel] = true;
                }
            } else {
                p.rate[channel] += a * (r - p.rate[channel]);
            }
            p.p.kbps = (p.rate[0] + p.rate[1] + p.rate[2]) * 8.0 / 1000.0;
        }
        true
    }
}
