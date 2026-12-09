// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Variant {
    pub fn name(self) -> &'static str {
        match self {
            Variant::D2 => "D2-MAC",
            Variant::D => "D-MAC",
        }
    }
    /// Bits per line (with the 6-bit line sync word).
    pub fn burst_bits(self) -> usize {
        match self {
            Variant::D => 206,
            Variant::D2 => 105,
        }
    }
    /// Bits of line 625.
    pub fn line625_bits(self) -> usize {
        match self {
            Variant::D => 1296,
            Variant::D2 => 648,
        }
    }
    pub fn bit_spacing(self) -> usize {
        match self {
            Variant::D => 1,
            Variant::D2 => 2,
        }
    }
    /// The sample of bit `bit` (1 based) relative to sample 1296 of the line before (= 0).
    pub fn bit_sample(self, bit: usize) -> i64 {
        match self {
            Variant::D => bit as i64 - 6,
            Variant::D2 => 2 * bit as i64 - 4,
        }
    }
    pub fn subframes(self) -> usize {
        match self {
            Variant::D => 2,
            Variant::D2 => 1,
        }
    }
}

pub(super) fn golay_table() -> &'static Vec<u32> {
    static T: OnceLock<Vec<u32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut err = vec![u32::MAX; 2048];
        err[0] = 0;
        let mut put = |e: u32| {
            let s = poly_mod(e, 23, GOLAY_G, 11) as usize;
            if err[s] == u32::MAX || err[s].count_ones() > e.count_ones() {
                err[s] = e;
            }
        };
        for a in 0..23 {
            put(1 << a);
            for b in a + 1..23 {
                put((1 << a) | (1 << b));
                for c in b + 1..23 {
                    put((1 << a) | (1 << b) | (1 << c));
                }
            }
        }
        err
    })
}

/// Corrects one error in place: 0 ok, 1 corrected, -1 uncorrectable.
pub fn bch_decode(cw: &mut [u8]) -> i32 {
    let n = cw.len();
    let s = bch_rem(cw);
    if s == 0 {
        return 0;
    }
    let mut p = 1u32;
    for j in 0..n {
        if p == s {
            cw[n - 1 - j] ^= 1;
            return 1;
        }
        p <<= 1;
        if (p >> 14) & 1 == 1 {
            p ^= BCH_G;
        }
    }
    -1
}

/// Header and data, interleaved.
pub fn packet_bits(p: &Packet) -> [u8; PACKET_BITS] {
    let mut info = [0u8; 12];
    for (i, b) in info.iter_mut().enumerate().take(10) {
        *b = ((p.address >> i) & 1) as u8;
    }
    info[10] = p.ci & 1;
    info[11] = (p.ci >> 1) & 1;
    let mut raw = [0u8; PACKET_BITS];
    raw[..23].copy_from_slice(&golay23_encode(&info));
    for i in 0..PACKET_BYTES {
        for b in 0..8 {
            raw[23 + i * 8 + b] = (p.data[i] >> b) & 1;
        }
    }
    let perm = interleave();
    let mut out = [0u8; PACKET_BITS];
    for t in 0..PACKET_BITS {
        out[t] = raw[perm[t]];
    }
    out
}

/// De-interleaves and decodes; returns the packet and the Golay corrections.
pub fn parse_packet(inp: &[u8]) -> (Packet, u32) {
    let perm = interleave();
    let mut raw = [0u8; PACKET_BITS];
    for t in 0..PACKET_BITS.min(inp.len()) {
        raw[perm[t]] = inp[t];
    }
    let (info, e) = golay23_decode(&raw[..23]);
    let mut p = Packet {
        address: (0..10).fold(0u16, |a, i| a | (info[i] as u16) << i),
        ci: info[10] | info[11] << 1,
        data: [0; PACKET_BYTES],
    };
    for i in 0..PACKET_BYTES {
        p.data[i] = (0..8).fold(0u8, |v, b| v | raw[23 + i * 8 + b] << b);
    }
    (p, e)
}

/// 64 samples (-8192 .. 8191) into a 90-byte block.
pub fn sound_encode(x: &[i16; 64], stereo: bool) -> [u8; 90] {
    let mut code = [0u32; 2];
    for (fe, c) in code.iter_mut().enumerate() {
        let mut peak = 0i32;
        for (i, &v) in x.iter().enumerate() {
            let in_group = if stereo { (i & 1) == fe } else { i / 32 == fe };
            if in_group {
                peak = peak.max((v as i32).abs());
            }
        }
        let lvl = if peak > 0 {
            20.0 * (peak as f64 / 8192.0).log10()
        } else {
            -100.0
        };
        let mut pr = 1;
        for (k, th) in [-6.0, -12.0, -18.0, -24.0, -30.0, -36.0].iter().enumerate() {
            if lvl < *th {
                pr = k + 2;
            }
        }
        *c = SCALE_CODE[pr];
    }
    let mut s11 = [0u16; 64];
    for i in 0..64 {
        let fe = if stereo { i & 1 } else { i / 32 };
        let shift = 5 - coding_range_of(code[fe]);
        let v = ((x[i] as i32) >> shift).clamp(-512, 511);
        let s10 = (v & 0x3FF) as u16;
        s11[i] = s10 | parity6(s10) << 10;
    }
    for fe in 0..2 {
        for bit in 0..3 {
            let r = ((code[fe] >> (2 - bit)) & 1) as u16;
            for k in sf_samples(stereo, fe, bit) {
                s11[k - 1] ^= r << 10;
            }
        }
    }
    let mut block = [0u8; 90];
    block[0] = 0xFF;
    block[1] = 0xFF;
    let mut pos = 16;
    for s in s11 {
        for b in 0..11 {
            if (s >> b) & 1 == 1 {
                block[pos >> 3] |= 1 << (pos & 7);
            }
            pos += 1;
        }
    }
    block
}

/// The 64 samples of a block; returns the samples with a parity error
/// (concealed by repeating the previous one).
pub fn sound_decode(block: &[u8], stereo: bool, x: &mut [i16; 64]) -> usize {
    if block.len() < 90 {
        return 64;
    }
    let mut s11 = [0u16; 64];
    let mut pos = 16;
    for s in s11.iter_mut() {
        for b in 0..11 {
            *s |= (((block[pos >> 3] >> (pos & 7)) & 1) as u16) << b;
            pos += 1;
        }
    }
    let sig = |i: usize| ((s11[i] >> 10) & 1) ^ parity6(s11[i] & 0x3FF);
    let mut code = [0u32; 2];
    for (fe, c) in code.iter_mut().enumerate() {
        for bit in 0..3 {
            let ones: u16 = sf_samples(stereo, fe, bit)
                .iter()
                .map(|&k| sig(k - 1))
                .sum();
            *c |= ((ones >= 5) as u32) << (2 - bit);
        }
    }
    let mut expect = [0u16; 64];
    for fe in 0..2 {
        for bit in 0..3 {
            for k in sf_samples(stereo, fe, bit) {
                expect[k - 1] = ((code[fe] >> (2 - bit)) & 1) as u16;
            }
        }
    }
    let mut cib = [0u16; 2];
    for (c, cb) in cib.iter_mut().enumerate() {
        let ones: u16 = (0..5).map(|k| sig(54 + 5 * c + k)).sum();
        *cb = (ones >= 3) as u16;
    }
    for (i, e) in expect.iter_mut().enumerate().skip(54) {
        *e = cib[(i - 54) / 5];
    }
    let mut errs = 0;
    let mut prev = [0i16; 2];
    for i in 0..64 {
        let fe = if stereo { i & 1 } else { i / 32 };
        let ch = if stereo { i & 1 } else { 0 };
        let shift = 5 - coding_range_of(code[fe]);
        let mut v = (s11[i] & 0x3FF) as i32;
        if v & 0x200 != 0 {
            v -= 0x400;
        }
        if sig(i) != expect[i] {
            errs += 1;
            x[i] = prev[ch];
            continue;
        }
        x[i] = (v << shift).clamp(-8192, 8191) as i16;
        prev[ch] = x[i];
    }
    errs
}

pub(super) fn get_params(b: &[u8], depth: u32) -> Option<Vec<SiParam>> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let mut p = SiParam {
            pi: b[i],
            ..Default::default()
        };
        i += 1;
        let li = read_li(b, &mut i)?;
        if p.pi == PI_PG && depth == 0 {
            p.group = get_params(&b[i..i + li], 1)?;
        } else {
            p.field = b[i..i + li].to_vec();
        }
        i += li;
        out.push(p);
    }
    Some(out)
}

/// A data group of type `tg` as the packets that carry it.
pub fn si_data_group(tg: u8, continuity: u8, cmds: &[SiCommand]) -> Vec<Packet> {
    let body = si_encode_commands(cmds);
    let dgs = crc16(&body);
    let total = 8 + body.len() + 2;
    let s = total.div_ceil(88);
    let f = total - (s - 1) * 88;
    let hdr = [
        tg & 15,
        continuity & 15,
        0,
        ((s >> 4) & 15) as u8,
        (s & 15) as u8,
        ((f >> 4) & 15) as u8,
        (f & 15) as u8,
        1,
    ];
    let mut g: Vec<u8> = hdr.iter().map(|&h| ham84(h)).collect();
    g.extend_from_slice(&body);
    g.push((dgs >> 8) as u8);
    g.push(dgs as u8);
    (0..s)
        .map(|k| {
            let mut p = Packet {
                address: 0,
                ..Default::default()
            };
            p.data[0] = if k == 0 { PT_BC2 } else { PT_BC1 };
            for j in 0..88 {
                p.data[1 + j] = *g.get(k * 88 + j).unwrap_or(&0);
            }
            let ps = crc16(&p.data[1..89]);
            p.data[89] = (ps >> 8) as u8;
            p.data[90] = ps as u8;
            p
        })
        .collect()
}

impl SiAssembler {
    /// Some((type, commands)) when a data group completed.
    pub fn push(&mut self, p: &Packet) -> Option<(u8, Vec<SiCommand>)> {
        let pt = p.data[0];
        if pt == PT_BI1 || pt == PT_BI2 {
            self.golay_packets += 1;
            return None;
        }
        if pt != PT_BC1 && pt != PT_BC2 {
            return None;
        }
        let ps = crc16(&p.data[1..89]);
        if ps != (p.data[89] as u16) << 8 | p.data[90] as u16 {
            self.packets_bad += 1;
            if self.want > 0 {
                self.groups_bad += 1;
                self.want = 0;
            }
            return None;
        }
        if pt == PT_BC2 {
            if self.want > 0 {
                self.groups_bad += 1;
            }
            self.want = 0;
            let h: Vec<Option<u8>> = (0..8).map(|i| unham84(p.data[1 + i])).collect();
            if h.iter().any(|v| v.is_none()) {
                self.groups_bad += 1;
                return None;
            }
            let h: Vec<usize> = h.into_iter().map(|v| v.unwrap_or(0) as usize).collect();
            self.tg = h[0] as u8;
            self.want = h[3] << 4 | h[4];
            self.last = h[5] << 4 | h[6];
            if self.want < 1 || self.last < 1 || self.last > 88 {
                self.want = 0;
                self.groups_bad += 1;
                return None;
            }
            self.buf = p.data[1..89].to_vec();
            self.have = 1;
        } else {
            if self.want == 0 {
                return None;
            }
            if let Some(l) = self.last_ci
                && p.ci != (l + 1) & 3
            {
                self.groups_bad += 1;
                self.want = 0;
                self.last_ci = Some(p.ci);
                return None;
            }
            if self.buf.len() < 88 * 64 {
                self.buf.extend_from_slice(&p.data[1..89]);
            }
            self.have += 1;
        }
        self.last_ci = Some(p.ci);
        if self.have < self.want {
            return None;
        }
        let total = (self.want - 1) * 88 + self.last;
        self.want = 0;
        if total < 10 || total > self.buf.len() {
            self.groups_bad += 1;
            return None;
        }
        let body = &self.buf[8..total - 2];
        let dgs = (self.buf[total - 2] as u16) << 8 | self.buf[total - 1] as u16;
        if crc16(body) != dgs {
            self.groups_bad += 1;
            return None;
        }
        match si_parse_commands(body) {
            Some(c) => {
                self.groups_ok += 1;
                Some((self.tg, c))
            }
            None => {
                self.groups_bad += 1;
                None
            }
        }
    }
}

impl Sdf {
    pub fn wide(&self) -> bool {
        (self.mvscg >> 3) & 1 == 0
    }
    pub fn vsam(&self) -> u8 {
        (self.mvscg >> 5) & 7
    }
    pub fn scrambled(&self) -> bool {
        self.vsam() & 1 == 0
    }
    pub fn controlled(&self) -> bool {
        (self.vsam() >> 2) & 1 == 1
    }
    pub fn single_cut(&self) -> bool {
        (self.vsam() >> 1) & 1 == 1
    }
    pub fn vsam_text(&self) -> String {
        if !self.scrambled() {
            return "free access, unscrambled".into();
        }
        format!(
            "{}{}",
            if self.controlled() {
                "controlled access, "
            } else {
                "free access, "
            },
            if self.single_cut() {
                "single-cut line rotation"
            } else {
                "double-cut component rotation"
            }
        )
    }
}
