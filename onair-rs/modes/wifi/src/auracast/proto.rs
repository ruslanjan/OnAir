// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Auracast (Bluetooth LE Audio broadcast) announcements, port of auracast_proto.cpp: the extended advertising PDUs (ADV_EXT_IND /
//! AUX_ADV_IND / AUX_SYNC_IND share one layout: AdvA, ADI, AuxPtr, SyncInfo, TxPower, ACAD), the Broadcast Audio Announcement (UUID
//! 0x1852), the Public Broadcast Announcement (0x1856), the Broadcast Name (AD type 0x30), the BASE (0x1851) and the BIGInfo (ACAD type
//! 0x2C; 33 octets, 57 when the BIG is encrypted). Builders for the test signal included. Bounds-checked throughout.

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AuxPtr {
    pub channel: i32,
    pub us300: bool,
    pub offset_units: i32,
    pub phy: i32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SyncInfo {
    pub offset_units: i32,
    pub us300: bool,
    /// x 1.25 ms
    pub interval_units: i32,
    pub ch_map: [u8; 5],
    pub sca: u8,
    pub aa: u32,
    pub crc_init: u32,
    pub event_counter: u16,
}

impl SyncInfo {
    pub fn interval_ms(&self) -> f64 {
        self.interval_units as f64 * 1.25
    }
    pub fn used_channels(&self) -> u32 {
        (0..37)
            .filter(|i| self.ch_map[i / 8] >> (i % 8) & 1 != 0)
            .count() as u32
    }
}

pub fn parse_sync_info(d: &[u8]) -> Option<SyncInfo> {
    if d.len() < 18 {
        return None;
    }
    let a = d[0] as i32 | (d[1] as i32) << 8;
    let mut m = [d[4], d[5], d[6], d[7], d[8] & 0x1F];
    m[4] &= 0x1F;
    Some(SyncInfo {
        offset_units: a & 0x1FFF,
        us300: a >> 13 & 1 != 0,
        interval_units: d[2] as i32 | (d[3] as i32) << 8,
        ch_map: m,
        sca: d[8] >> 5,
        aa: u32::from_le_bytes([d[9], d[10], d[11], d[12]]),
        crc_init: d[13] as u32 | (d[14] as u32) << 8 | (d[15] as u32) << 16,
        event_counter: d[16] as u16 | (d[17] as u16) << 8,
    })
}

pub fn build_sync_info(s: &SyncInfo, out: &mut Vec<u8>) {
    let a = (s.offset_units & 0x1FFF) | if s.us300 { 0x2000 } else { 0 };
    out.extend_from_slice(&[
        a as u8,
        (a >> 8) as u8,
        s.interval_units as u8,
        (s.interval_units >> 8) as u8,
    ]);
    out.extend_from_slice(&s.ch_map[..4]);
    out.push((s.ch_map[4] & 0x1F) | s.sca << 5);
    out.extend_from_slice(&s.aa.to_le_bytes());
    out.extend_from_slice(&s.crc_init.to_le_bytes()[..3]);
    out.extend_from_slice(&s.event_counter.to_le_bytes());
}

/// One extended advertising PDU.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtPdu {
    pub adv_mode: i32,
    pub adv_a: Option<[u8; 6]>,
    pub did: i32,
    pub sid: i32,
    pub aux: Option<AuxPtr>,
    pub sync: Option<SyncInfo>,
    pub tx_power: i32,
    pub acad: Vec<u8>,
    pub data: Vec<u8>,
}

impl Default for ExtPdu {
    fn default() -> Self {
        ExtPdu {
            adv_mode: -1,
            adv_a: None,
            did: -1,
            sid: -1,
            aux: None,
            sync: None,
            tx_power: 127,
            acad: Vec::new(),
            data: Vec::new(),
        }
    }
}

/// `pdu`: header (2 bytes) and payload, without CRC.
pub fn parse_ext(pdu: &[u8]) -> Option<ExtPdu> {
    if pdu.len() < 3 || pdu[0] & 0x0F != 7 || pdu[1] as usize != pdu.len() - 2 {
        return None;
    }
    let q = &pdu[2..];
    let l = q.len();
    let hl = (q[0] & 0x3F) as usize;
    let mut o = ExtPdu {
        adv_mode: (q[0] >> 6) as i32,
        ..Default::default()
    };
    if hl + 1 > l {
        return None;
    }
    let end = 1 + hl;
    let mut k = 1;
    if hl > 0 {
        let fl = q[k];
        k += 1;
        let room = |k: usize, m: usize| k + m <= end;
        if fl & 0x01 != 0 {
            if !room(k, 6) {
                return None;
            }
            let mut a = [0u8; 6];
            a.copy_from_slice(&q[k..k + 6]);
            o.adv_a = Some(a);
            k += 6;
        }
        if fl & 0x02 != 0 {
            if !room(k, 6) {
                return None;
            }
            k += 6;
        }
        if fl & 0x04 != 0 {
            if !room(k, 1) {
                return None;
            }
            k += 1;
        }
        if fl & 0x08 != 0 {
            if !room(k, 2) {
                return None;
            }
            let adi = q[k] as i32 | (q[k + 1] as i32) << 8;
            o.did = adi & 0x0FFF;
            o.sid = adi >> 12;
            k += 2;
        }
        if fl & 0x10 != 0 {
            if !room(k, 3) {
                return None;
            }
            let v = q[k + 1] as i32 | (q[k + 2] as i32) << 8;
            o.aux = Some(AuxPtr {
                channel: (q[k] & 0x3F) as i32,
                us300: q[k] >> 7 != 0,
                offset_units: v & 0x1FFF,
                phy: v >> 13,
            });
            k += 3;
        }
        if fl & 0x20 != 0 {
            if !room(k, 18) {
                return None;
            }
            o.sync = parse_sync_info(&q[k..k + 18]);
            k += 18;
        }
        if fl & 0x40 != 0 {
            if !room(k, 1) {
                return None;
            }
            o.tx_power = q[k] as i8 as i32;
            k += 1;
        }
        if k > end {
            return None;
        }
        o.acad = q[k..end].to_vec();
    }
    o.data = q[end..].to_vec();
    Some(o)
}

pub fn build_ext(e: &ExtPdu) -> Vec<u8> {
    let mut h = vec![0u8];
    let mut fl = 0u8;
    if let Some(a) = e.adv_a {
        fl |= 1;
        h.extend_from_slice(&a);
    }
    if e.sid >= 0 {
        fl |= 8;
        let adi = (e.did & 0xFFF) | e.sid << 12;
        h.extend_from_slice(&[adi as u8, (adi >> 8) as u8]);
    }
    if let Some(a) = e.aux {
        fl |= 0x10;
        h.push((a.channel & 0x3F) as u8 | if a.us300 { 0x80 } else { 0 });
        let v = (a.offset_units & 0x1FFF) | a.phy << 13;
        h.extend_from_slice(&[v as u8, (v >> 8) as u8]);
    }
    if let Some(s) = &e.sync {
        fl |= 0x20;
        build_sync_info(s, &mut h);
    }
    if e.tx_power != 127 {
        fl |= 0x40;
        h.push(e.tx_power as i8 as u8);
    }
    h[0] = fl;
    h.extend_from_slice(&e.acad);
    let mut p = vec![(h.len() & 0x3F) as u8 | (e.adv_mode.max(0) << 6) as u8];
    p.extend_from_slice(&h);
    p.extend_from_slice(&e.data);
    let mut pdu = vec![7, p.len() as u8];
    pdu.extend_from_slice(&p);
    pdu
}

pub fn sampling_hz_of(i: u8) -> i32 {
    const HZ: [i32; 14] = [
        0, 8000, 11025, 16000, 22050, 24000, 32000, 44100, 48000, 88200, 96000, 176400, 192000,
        384000,
    ];
    HZ.get(i as usize).copied().unwrap_or(0)
}

fn sampling_idx(hz: i32) -> u8 {
    (1..=13).find(|&i| sampling_hz_of(i) == hz).unwrap_or(0)
}

/// Length, type, value structures.
fn ltv(d: &[u8], mut f: impl FnMut(u8, &[u8])) {
    let mut k = 0;
    while k < d.len() {
        let l = d[k] as usize;
        if l == 0 || k + 1 + l > d.len() {
            break;
        }
        f(d[k + 1], &d[k + 2..k + 1 + l]);
        k += 1 + l;
    }
}

fn text(v: &[u8]) -> String {
    String::from_utf8_lossy(v)
        .chars()
        .map(|c| if c.is_control() { '.' } else { c })
        .collect()
}

#[derive(Clone, Debug, PartialEq)]
pub struct BaseSubgroup {
    pub num_bis: u8,
    /// 0x06 = LC3
    pub coding_format: u8,
    pub company_id: u16,
    pub vendor_codec: u16,
    pub sampling_hz: i32,
    pub frame_ms: f64,
    pub octets: i32,
    pub frames_per_sdu: i32,
    pub chan_alloc: Option<u32>,
    pub program_info: String,
    pub language: String,
    pub streaming_contexts: i32,
    pub bis_index: Vec<u8>,
    pub bis_chan_alloc: Vec<u32>,
}

impl Default for BaseSubgroup {
    fn default() -> Self {
        BaseSubgroup {
            num_bis: 0,
            coding_format: 0xFF,
            company_id: 0,
            vendor_codec: 0,
            sampling_hz: 0,
            frame_ms: 0.,
            octets: 0,
            frames_per_sdu: 1,
            chan_alloc: None,
            program_info: String::new(),
            language: String::new(),
            streaming_contexts: -1,
            bis_index: Vec::new(),
            bis_chan_alloc: Vec::new(),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Base {
    pub presentation_delay_us: i32,
    pub subgroups: Vec<BaseSubgroup>,
}

impl Base {
    pub fn num_bis(&self) -> i32 {
        self.subgroups.iter().map(|s| s.num_bis as i32).sum()
    }
}

fn codec_ltv(s: &mut BaseSubgroup, alloc: Option<&mut u32>, t: u8, v: &[u8]) {
    match t {
        1 if !v.is_empty() => s.sampling_hz = sampling_hz_of(v[0]),
        2 if !v.is_empty() => {
            s.frame_ms = match v[0] {
                0 => 7.5,
                1 => 10.,
                _ => 0.,
            }
        }
        3 if v.len() >= 4 => {
            let a = u32::from_le_bytes([v[0], v[1], v[2], v[3]]);
            match alloc {
                Some(x) => *x = a,
                None => s.chan_alloc = Some(a),
            }
        }
        4 if v.len() >= 2 => s.octets = v[0] as i32 | (v[1] as i32) << 8,
        5 if !v.is_empty() => s.frames_per_sdu = v[0] as i32,
        _ => {}
    }
}

fn meta_ltv(prog: &mut String, lang: &mut String, ctx: Option<&mut i32>, t: u8, v: &[u8]) {
    match t {
        3 => *prog = text(v),
        4 if v.len() >= 3 => *lang = text(&v[..3]),
        2 if v.len() >= 2 => {
            if let Some(c) = ctx {
                *c = v[0] as i32 | (v[1] as i32) << 8;
            }
        }
        _ => {}
    }
}

/// The service data after UUID 0x1851.
pub fn parse_base(d: &[u8]) -> Option<Base> {
    let n = d.len();
    if n < 4 {
        return None;
    }
    let mut o = Base {
        presentation_delay_us: d[0] as i32 | (d[1] as i32) << 8 | (d[2] as i32) << 16,
        subgroups: Vec::new(),
    };
    let ns = d[3];
    let mut k = 4;
    for _ in 0..ns {
        if k + 7 > n {
            return None;
        }
        let mut s = BaseSubgroup {
            num_bis: d[k],
            coding_format: d[k + 1],
            company_id: d[k + 2] as u16 | (d[k + 3] as u16) << 8,
            vendor_codec: d[k + 4] as u16 | (d[k + 5] as u16) << 8,
            ..Default::default()
        };
        k += 6;
        let cl = d[k] as usize;
        k += 1;
        if k + cl + 1 > n {
            return None;
        }
        ltv(&d[k..k + cl], |t, v| codec_ltv(&mut s, None, t, v));
        k += cl;
        let ml = d[k] as usize;
        k += 1;
        if k + ml > n {
            return None;
        }
        let (mut p, mut l, mut c) = (String::new(), String::new(), -1);
        ltv(&d[k..k + ml], |t, v| {
            meta_ltv(&mut p, &mut l, Some(&mut c), t, v)
        });
        (s.program_info, s.language, s.streaming_contexts) = (p, l, c);
        k += ml;
        for _ in 0..s.num_bis {
            if k + 2 > n {
                return None;
            }
            s.bis_index.push(d[k]);
            let bl = d[k + 1] as usize;
            k += 2;
            if k + bl > n {
                return None;
            }
            let mut alloc = 0;
            ltv(&d[k..k + bl], |t, v| {
                codec_ltv(&mut s, Some(&mut alloc), t, v)
            });
            s.bis_chan_alloc.push(alloc);
            k += bl;
        }
        o.subgroups.push(s);
    }
    Some(o)
}

fn put_ltv(o: &mut Vec<u8>, t: u8, v: &[u8]) {
    o.push(v.len() as u8 + 1);
    o.push(t);
    o.extend_from_slice(v);
}

pub fn build_base(b: &Base) -> Vec<u8> {
    let d = b.presentation_delay_us;
    let mut o = vec![
        d as u8,
        (d >> 8) as u8,
        (d >> 16) as u8,
        b.subgroups.len() as u8,
    ];
    for s in &b.subgroups {
        o.push(s.num_bis);
        o.push(s.coding_format);
        o.extend_from_slice(&s.company_id.to_le_bytes());
        o.extend_from_slice(&s.vendor_codec.to_le_bytes());
        let mut c = Vec::new();
        if s.sampling_hz != 0 {
            put_ltv(&mut c, 1, &[sampling_idx(s.sampling_hz)]);
        }
        if s.frame_ms > 0. {
            put_ltv(&mut c, 2, &[if s.frame_ms < 8. { 0 } else { 1 }]);
        }
        if let Some(a) = s.chan_alloc {
            put_ltv(&mut c, 3, &a.to_le_bytes());
        }
        if s.octets != 0 {
            put_ltv(&mut c, 4, &(s.octets as u16).to_le_bytes());
        }
        if s.frames_per_sdu != 1 {
            put_ltv(&mut c, 5, &[s.frames_per_sdu as u8]);
        }
        o.push(c.len() as u8);
        o.extend_from_slice(&c);
        let mut m = Vec::new();
        if s.streaming_contexts >= 0 {
            put_ltv(&mut m, 2, &(s.streaming_contexts as u16).to_le_bytes());
        }
        if !s.program_info.is_empty() {
            put_ltv(&mut m, 3, s.program_info.as_bytes());
        }
        if !s.language.is_empty() {
            put_ltv(&mut m, 4, s.language.as_bytes());
        }
        o.push(m.len() as u8);
        o.extend_from_slice(&m);
        for i in 0..s.num_bis as usize {
            o.push(s.bis_index.get(i).copied().unwrap_or(i as u8 + 1));
            let mut bc = Vec::new();
            let a = s.bis_chan_alloc.get(i).copied().unwrap_or(0);
            if a != 0 {
                put_ltv(&mut bc, 3, &a.to_le_bytes());
            }
            o.push(bc.len() as u8);
            o.extend_from_slice(&bc);
        }
    }
    o
}

pub fn ad_struct(t: u8, v: &[u8]) -> Vec<u8> {
    let mut o = vec![v.len() as u8 + 1, t];
    o.extend_from_slice(v);
    o
}

pub const UUID_BASE: u16 = 0x1851;
pub const UUID_BROADCAST_AUDIO: u16 = 0x1852;
pub const UUID_PUBLIC: u16 = 0x1856;
pub const AD_BROADCAST_NAME: u8 = 0x30;
pub const AD_BIGINFO: u8 = 0x2C;
pub const BIGINFO_PLAIN: usize = 33;
pub const BIGINFO_ENCRYPTED: usize = 57;

pub fn ad_announcement(id: u32, public: bool, features: u8, name: &str) -> Vec<u8> {
    let mut o = ad_struct(
        0x16,
        &[0x52, 0x18, id as u8, (id >> 8) as u8, (id >> 16) as u8],
    );
    if public {
        o.extend(ad_struct(0x16, &[0x56, 0x18, features, 0]));
    }
    if !name.is_empty() {
        o.extend(ad_struct(AD_BROADCAST_NAME, name.as_bytes()));
    }
    o
}

pub fn ad_base(b: &Base) -> Vec<u8> {
    let mut v = vec![0x51, 0x18];
    v.extend(build_base(b));
    ad_struct(0x16, &v)
}

/// What the announcement and the periodic train say.
#[derive(Clone, Debug, Default)]
pub struct Announce {
    pub broadcast_id: Option<u32>,
    pub public: bool,
    pub features: u8,
    pub encrypted: bool,
    pub standard_quality: bool,
    pub high_quality: bool,
    pub name: String,
    pub meta_program: String,
    pub meta_language: String,
    pub base: Option<Base>,
    pub big_info: Option<Vec<u8>>,
    pub big_encrypted: bool,
}

pub fn parse_announce(ad: &[u8], o: &mut Announce) {
    ltv(ad, |t, v| {
        if t == AD_BROADCAST_NAME {
            o.name = text(v);
            return;
        }
        if t != 0x16 || v.len() < 2 {
            return;
        }
        let u = v[0] as u16 | (v[1] as u16) << 8;
        let v = &v[2..];
        if u == UUID_BROADCAST_AUDIO && v.len() >= 3 {
            o.broadcast_id = Some(v[0] as u32 | (v[1] as u32) << 8 | (v[2] as u32) << 16);
        } else if u == UUID_PUBLIC && !v.is_empty() {
            o.public = true;
            o.features = v[0];
            o.encrypted = v[0] & 1 != 0;
            o.standard_quality = v[0] >> 1 & 1 != 0;
            o.high_quality = v[0] >> 2 & 1 != 0;
            if v.len() >= 2 && v.len() >= v[1] as usize + 2 {
                let (mut p, mut l) = (String::new(), String::new());
                ltv(&v[2..2 + v[1] as usize], |t2, w| {
                    meta_ltv(&mut p, &mut l, None, t2, w)
                });
                o.meta_program = p;
                o.meta_language = l;
            }
        } else if u == UUID_BASE
            && let Some(b) = parse_base(v)
        {
            o.base = Some(b);
        }
    });
}

pub fn parse_acad(acad: &[u8], o: &mut Announce) {
    ltv(acad, |t, v| {
        if t == AD_BIGINFO {
            o.big_info = Some(v.to_vec());
            o.big_encrypted = v.len() >= BIGINFO_ENCRYPTED;
        }
    });
}

/// The BIGInfo (Core spec vol 6 part B 4.4.6.11), bit fields least significant bit first.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BigInfo {
    pub offset: i32,
    pub offset_units300: bool,
    pub iso_interval_units: i32,
    pub num_bis: i32,
    pub nse: i32,
    pub bn: i32,
    pub sub_interval: i32,
    pub pto: i32,
    pub bis_spacing: i32,
    pub irc: i32,
    pub max_pdu: i32,
    pub seed_aa: u32,
    pub sdu_interval: i32,
    pub max_sdu: i32,
    pub base_crc_init: u16,
    pub ch_map: u64,
    pub phy: i32,
    pub payload_count: u64,
    pub framed: bool,
    pub encrypted: bool,
}

impl BigInfo {
    pub fn iso_interval_us(&self) -> f64 {
        self.iso_interval_units as f64 * 1250.
    }
}

fn get_bits(d: &[u8], pos: usize, n: usize) -> u64 {
    (0..n).fold(0, |v, i| {
        v | ((d[(pos + i) >> 3] >> ((pos + i) & 7) & 1) as u64) << i
    })
}

fn put_bits(d: &mut [u8], pos: usize, n: usize, v: u64) {
    for i in 0..n {
        if v >> i & 1 != 0 {
            d[(pos + i) >> 3] |= 1 << ((pos + i) & 7);
        }
    }
}

const BIG_FIELDS: [usize; 22] = [
    14, 1, 12, 5, 5, 3, 20, 4, 20, 4, 8, 8, 32, 20, 12, 16, 37, 3, 39, 1, 0, 0,
];

pub fn parse_big_info(d: &[u8]) -> Option<BigInfo> {
    if d.len() != BIGINFO_PLAIN && d.len() != BIGINFO_ENCRYPTED {
        return None;
    }
    let mut p = 0;
    let mut v = [0u64; 20];
    for (i, w) in BIG_FIELDS[..20].iter().enumerate() {
        v[i] = get_bits(d, p, *w);
        p += w;
    }
    let o = BigInfo {
        offset: v[0] as i32,
        offset_units300: v[1] != 0,
        iso_interval_units: v[2] as i32,
        num_bis: v[3] as i32,
        nse: v[4] as i32,
        bn: v[5] as i32,
        sub_interval: v[6] as i32,
        pto: v[7] as i32,
        bis_spacing: v[8] as i32,
        irc: v[9] as i32,
        max_pdu: v[10] as i32,
        seed_aa: v[12] as u32,
        sdu_interval: v[13] as i32,
        max_sdu: v[14] as i32,
        base_crc_init: v[15] as u16,
        ch_map: v[16],
        phy: v[17] as i32,
        payload_count: v[18],
        framed: v[19] != 0,
        encrypted: d.len() == BIGINFO_ENCRYPTED,
    };
    (o.num_bis >= 1 && o.nse >= 1 && o.bn >= 1 && o.iso_interval_units >= 4).then_some(o)
}

/// The BIGInfo bytes (GIV and GSKD left zero when encrypted: the test signal carries no keys).
pub fn build_big_info(b: &BigInfo) -> Vec<u8> {
    let mut d = vec![
        0u8;
        if b.encrypted {
            BIGINFO_ENCRYPTED
        } else {
            BIGINFO_PLAIN
        }
    ];
    let v = [
        b.offset as u64,
        b.offset_units300 as u64,
        b.iso_interval_units as u64,
        b.num_bis as u64,
        b.nse as u64,
        b.bn as u64,
        b.sub_interval as u64,
        b.pto as u64,
        b.bis_spacing as u64,
        b.irc as u64,
        b.max_pdu as u64,
        0,
        b.seed_aa as u64,
        b.sdu_interval as u64,
        b.max_sdu as u64,
        b.base_crc_init as u64,
        b.ch_map,
        b.phy as u64,
        b.payload_count,
        b.framed as u64,
    ];
    let mut p = 0;
    for (i, w) in BIG_FIELDS[..20].iter().enumerate() {
        put_bits(&mut d, p, *w, v[i]);
        p += w;
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trips() {
        let s = SyncInfo {
            offset_units: 100,
            us300: true,
            interval_units: 16,
            ch_map: [0xFF, 0xFF, 0xFF, 0xFF, 0x1F],
            sca: 2,
            aa: 0x50655F2A,
            crc_init: 0x1234AB,
            event_counter: 7,
        };
        let e = ExtPdu {
            adv_mode: 0,
            adv_a: Some([0x11, 0x22, 0x33, 0x44, 0x55, 0xC6]),
            sid: 3,
            did: 0x123,
            sync: Some(s),
            tx_power: 0,
            data: ad_announcement(0x0A1B2C, true, 6, "OnAir Auracast"),
            ..Default::default()
        };
        let pdu = build_ext(&e);
        let p = parse_ext(&pdu).unwrap();
        assert_eq!(p, e);
        assert_eq!(p.sync.unwrap().used_channels(), 37);
        let mut a = Announce::default();
        parse_announce(&p.data, &mut a);
        assert!(
            a.broadcast_id == Some(0x0A1B2C)
                && a.public
                && !a.encrypted
                && a.high_quality
                && a.name == "OnAir Auracast"
        );
        let b = super::super::default_base();
        assert_eq!(parse_base(&build_base(&b)).unwrap(), b);
        let bi = BigInfo {
            offset: 123,
            iso_interval_units: 8,
            num_bis: 2,
            nse: 4,
            bn: 2,
            sub_interval: 1000,
            pto: 1,
            bis_spacing: 4000,
            irc: 1,
            max_pdu: 100,
            seed_aa: 0x78E52493,
            sdu_interval: 10000,
            max_sdu: 100,
            base_crc_init: 0x4321,
            ch_map: 0x1F_FFFF_FFFF,
            payload_count: 200,
            ..Default::default()
        };
        assert_eq!(parse_big_info(&build_big_info(&bi)).unwrap(), bi);
        for n in 0..pdu.len() {
            let _ = parse_ext(&pdu[..n]);
        }
        assert!(parse_ext(&[7, 1, 0x3F]).is_none());
    }
}
