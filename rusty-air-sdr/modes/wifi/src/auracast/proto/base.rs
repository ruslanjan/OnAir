// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Auracast (Bluetooth LE Audio broadcast) announcements, port of auracast_proto.cpp: the extended advertising PDUs (ADV_EXT_IND /
// AUX_ADV_IND / AUX_SYNC_IND share one layout: AdvA, ADI, AuxPtr, SyncInfo, TxPower, ACAD), the Broadcast Audio Announcement (UUID
// 0x1852), the Public Broadcast Announcement (0x1856), the Broadcast Name (AD type 0x30), the BASE (0x1851) and the BIGInfo (ACAD type
// 0x2C; 33 octets, 57 when the BIG is encrypted). Builders for the test signal included. Bounds-checked throughout.

pub fn sampling_hz_of(i: u8) -> i32 {
    const HZ: [i32; 14] = [
        0, 8000, 11025, 16000, 22050, 24000, 32000, 44100, 48000, 88200, 96000, 176400, 192000,
        384000,
    ];
    HZ.get(i as usize).copied().unwrap_or(0)
}

pub(super) fn sampling_idx(hz: i32) -> u8 {
    (1..=13).find(|&i| sampling_hz_of(i) == hz).unwrap_or(0)
}

/// Length, type, value structures.
pub(super) fn ltv(d: &[u8], mut f: impl FnMut(u8, &[u8])) {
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

pub(super) fn text(v: &[u8]) -> String {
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

pub(super) fn codec_ltv(s: &mut BaseSubgroup, alloc: Option<&mut u32>, t: u8, v: &[u8]) {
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

pub(super) fn meta_ltv(
    prog: &mut String,
    lang: &mut String,
    ctx: Option<&mut i32>,
    t: u8,
    v: &[u8],
) {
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

pub(super) fn put_ltv(o: &mut Vec<u8>, t: u8, v: &[u8]) {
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
