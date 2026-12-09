// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receive side of the KAFT session layer (`core/src/kaft/kaft_session.cpp`): the control messages a one-way sender uses (OPEN, START, FINISH,
//! ABORT), their framing in control frames, BLAKE2s-256 (RFC 7693) and SHA-256 for the whole-file check, and byte-range bookkeeping.

use super::frame::{self, CTRL_MAX_BLOCKS, CTRL_PROFILE, FrameHeader, FrameSpec, FrameType};

pub type Hash32 = [u8; 32];

pub const MSG_OPEN: u8 = 1;
pub const MSG_START: u8 = 3;
pub const MSG_FINISH: u8 = 4;
pub const MSG_ABORT: u8 = 7;

// ---------------------------------------------------------------- hashes

const B2S_IV: [u32; 8] = [
    0x6A09_E667,
    0xBB67_AE85,
    0x3C6E_F372,
    0xA54F_F53A,
    0x510E_527F,
    0x9B05_688C,
    0x1F83_D9AB,
    0x5BE0_CD19,
];
const B2S_SIGMA: [[usize; 16]; 10] = [
    [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15],
    [14, 10, 4, 8, 9, 15, 13, 6, 1, 12, 0, 2, 11, 7, 5, 3],
    [11, 8, 12, 0, 5, 2, 15, 13, 10, 14, 3, 6, 7, 1, 9, 4],
    [7, 9, 3, 1, 13, 12, 11, 14, 2, 6, 5, 10, 4, 0, 15, 8],
    [9, 0, 5, 7, 2, 4, 10, 15, 14, 1, 11, 12, 6, 8, 3, 13],
    [2, 12, 6, 10, 0, 11, 8, 3, 4, 13, 7, 5, 15, 14, 1, 9],
    [12, 5, 1, 15, 14, 13, 4, 10, 0, 7, 6, 3, 9, 2, 8, 11],
    [13, 11, 7, 14, 12, 1, 3, 9, 5, 0, 15, 4, 8, 6, 2, 10],
    [6, 15, 14, 9, 11, 3, 0, 8, 12, 2, 13, 7, 1, 4, 10, 5],
    [10, 2, 8, 4, 7, 6, 1, 5, 15, 11, 9, 14, 3, 12, 13, 0],
];

fn b2s_compress(h: &mut [u32; 8], block: &[u8; 64], t: u64, last: bool) {
    let mut m = [0u32; 16];
    for (i, w) in m.iter_mut().enumerate() {
        *w = u32::from_le_bytes([
            block[4 * i],
            block[4 * i + 1],
            block[4 * i + 2],
            block[4 * i + 3],
        ]);
    }
    let mut v = [0u32; 16];
    v[..8].copy_from_slice(h);
    v[8..].copy_from_slice(&B2S_IV);
    v[12] ^= t as u32;
    v[13] ^= (t >> 32) as u32;
    if last {
        v[14] = !v[14];
    }
    let g = |v: &mut [u32; 16], a: usize, b: usize, c: usize, d: usize, x: u32, y: u32| {
        v[a] = v[a].wrapping_add(v[b]).wrapping_add(x);
        v[d] = (v[d] ^ v[a]).rotate_right(16);
        v[c] = v[c].wrapping_add(v[d]);
        v[b] = (v[b] ^ v[c]).rotate_right(12);
        v[a] = v[a].wrapping_add(v[b]).wrapping_add(y);
        v[d] = (v[d] ^ v[a]).rotate_right(8);
        v[c] = v[c].wrapping_add(v[d]);
        v[b] = (v[b] ^ v[c]).rotate_right(7);
    };
    for s in &B2S_SIGMA {
        g(&mut v, 0, 4, 8, 12, m[s[0]], m[s[1]]);
        g(&mut v, 1, 5, 9, 13, m[s[2]], m[s[3]]);
        g(&mut v, 2, 6, 10, 14, m[s[4]], m[s[5]]);
        g(&mut v, 3, 7, 11, 15, m[s[6]], m[s[7]]);
        g(&mut v, 0, 5, 10, 15, m[s[8]], m[s[9]]);
        g(&mut v, 1, 6, 11, 12, m[s[10]], m[s[11]]);
        g(&mut v, 2, 7, 8, 13, m[s[12]], m[s[13]]);
        g(&mut v, 3, 4, 9, 14, m[s[14]], m[s[15]]);
    }
    for i in 0..8 {
        h[i] ^= v[i] ^ v[i + 8];
    }
}

/// BLAKE2s-256 without a key.
pub fn blake2s256(p: &[u8]) -> Hash32 {
    let mut h = B2S_IV;
    h[0] ^= 0x0101_0020;
    let mut pos = 0usize;
    while p.len() - pos > 64 {
        let mut blk = [0u8; 64];
        blk.copy_from_slice(&p[pos..pos + 64]);
        pos += 64;
        b2s_compress(&mut h, &blk, pos as u64, false);
    }
    let mut last = [0u8; 64];
    last[..p.len() - pos].copy_from_slice(&p[pos..]);
    b2s_compress(&mut h, &last, p.len() as u64, true);
    let mut out = [0u8; 32];
    for i in 0..8 {
        out[4 * i..4 * i + 4].copy_from_slice(&h[i].to_le_bytes());
    }
    out
}

/// SHA-256 (FIPS 180-4).
pub fn sha256(p: &[u8]) -> Hash32 {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let mut msg = p.to_vec();
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&((p.len() as u64).wrapping_mul(8)).to_be_bytes());
    for blk in msg.chunks(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([blk[4 * i], blk[4 * i + 1], blk[4 * i + 2], blk[4 * i + 3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let mut a = h;
        for i in 0..64 {
            let s1 = a[4].rotate_right(6) ^ a[4].rotate_right(11) ^ a[4].rotate_right(25);
            let ch = (a[4] & a[5]) ^ (!a[4] & a[6]);
            let t1 = a[7]
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a[0].rotate_right(2) ^ a[0].rotate_right(13) ^ a[0].rotate_right(22);
            let maj = (a[0] & a[1]) ^ (a[0] & a[2]) ^ (a[1] & a[2]);
            let t2 = s0.wrapping_add(maj);
            a = [
                t1.wrapping_add(t2),
                a[0],
                a[1],
                a[2],
                a[3].wrapping_add(t1),
                a[4],
                a[5],
                a[6],
            ];
        }
        for i in 0..8 {
            h[i] = h[i].wrapping_add(a[i]);
        }
    }
    let mut out = [0u8; 32];
    for i in 0..8 {
        out[4 * i..4 * i + 4].copy_from_slice(&h[i].to_be_bytes());
    }
    out
}

/// 0 = BLAKE2s-256, 1 = SHA-256.
pub fn hash_bytes(code: u8, p: &[u8]) -> Hash32 {
    if code == 1 { sha256(p) } else { blake2s256(p) }
}

// ---------------------------------------------------------------- byte ranges

#[derive(Clone, Debug, Default)]
pub struct RangeSet {
    r: Vec<(u64, u64)>,
}

impl RangeSet {
    pub fn add(&mut self, mut a: u64, mut b: u64) {
        if a >= b {
            return;
        }
        let mut out = Vec::with_capacity(self.r.len() + 1);
        let mut placed = false;
        for &(s, e) in &self.r {
            if e < a {
                out.push((s, e));
            } else if s > b {
                if !placed {
                    out.push((a, b));
                    placed = true;
                }
                out.push((s, e));
            } else {
                a = a.min(s);
                b = b.max(e);
            }
        }
        if !placed {
            out.push((a, b));
        }
        self.r = out;
    }
    pub fn covers(&self, a: u64, b: u64) -> bool {
        a >= b || self.r.iter().any(|&(s, e)| s <= a && e >= b)
    }
    pub fn total(&self) -> u64 {
        self.r.iter().map(|(s, e)| e - s).sum()
    }
    pub fn clear(&mut self) {
        self.r.clear();
    }
}

// ---------------------------------------------------------------- messages

struct Wr(Vec<u8>);

impl Wr {
    fn u8(&mut self, x: u8) {
        self.0.push(x);
    }
    fn u16(&mut self, x: u16) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn u32(&mut self, x: u32) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn u64(&mut self, x: u64) {
        self.0.extend_from_slice(&x.to_le_bytes());
    }
    fn str(&mut self, s: &str, max: usize) {
        let b = &s.as_bytes()[..s.len().min(max)];
        self.u8(b.len() as u8);
        self.0.extend_from_slice(b);
    }
}

struct Rd<'a> {
    p: &'a [u8],
    pos: usize,
    ok: bool,
}

impl<'a> Rd<'a> {
    fn new(p: &'a [u8]) -> Self {
        Rd {
            p,
            pos: 0,
            ok: true,
        }
    }
    fn take(&mut self, n: usize) -> &'a [u8] {
        if self.pos + n > self.p.len() {
            self.ok = false;
            return &[];
        }
        let s = &self.p[self.pos..self.pos + n];
        self.pos += n;
        s
    }
    fn u8(&mut self) -> u8 {
        self.take(1).first().copied().unwrap_or(0)
    }
    fn u16(&mut self) -> u16 {
        let b = self.take(2);
        if b.len() == 2 {
            u16::from_le_bytes([b[0], b[1]])
        } else {
            0
        }
    }
    fn u32(&mut self) -> u32 {
        let b = self.take(4);
        if b.len() == 4 {
            u32::from_le_bytes([b[0], b[1], b[2], b[3]])
        } else {
            0
        }
    }
    fn u64(&mut self) -> u64 {
        u64::from(self.u32()) | (u64::from(self.u32()) << 32)
    }
    fn str(&mut self) -> String {
        let n = usize::from(self.u8());
        String::from_utf8_lossy(self.take(n)).into_owned()
    }
    fn hash(&mut self) -> Hash32 {
        let mut h = [0u8; 32];
        let b = self.take(32);
        if b.len() == 32 {
            h.copy_from_slice(b);
        }
        h
    }
}

fn base_name(s: &str) -> &str {
    s.rsplit(['/', '\\']).next().unwrap_or(s)
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct OpenMsg {
    pub session: u16,
    pub call_tx: String,
    pub call_rx: String,
    pub width: u8,
    pub file_name: String,
    pub payload_size: u64,
    pub orig_size: u64,
    pub hash_code: u8,
    pub hash: Hash32,
    pub compression: u8,
    pub start_profile: u8,
    pub resume_offset: u32,
    pub block_size: u16,
}

pub fn encode_open(m: &OpenMsg) -> Vec<u8> {
    let mut w = Wr(Vec::new());
    w.u8(MSG_OPEN);
    w.u16(m.session);
    w.str(&m.call_tx, 12);
    w.str(&m.call_rx, 12);
    w.u8(m.width);
    w.str(base_name(&m.file_name), 96);
    w.u64(m.payload_size);
    w.u64(m.orig_size);
    w.u8(m.hash_code);
    w.0.extend_from_slice(&m.hash);
    w.u8(m.compression);
    w.u8(m.start_profile);
    w.u32(m.resume_offset);
    w.u16(m.block_size);
    w.0
}

pub fn decode_open(b: &[u8]) -> Option<OpenMsg> {
    let mut r = Rd::new(b);
    if r.u8() != MSG_OPEN {
        return None;
    }
    let m = OpenMsg {
        session: r.u16(),
        call_tx: r.str(),
        call_rx: r.str(),
        width: r.u8(),
        file_name: r.str(),
        payload_size: r.u64(),
        orig_size: r.u64(),
        hash_code: r.u8(),
        hash: r.hash(),
        compression: r.u8(),
        start_profile: r.u8(),
        resume_offset: r.u32(),
        block_size: r.u16(),
    };
    r.ok.then_some(m)
}

pub fn encode_start(session: u16, profile: u8) -> Vec<u8> {
    let mut w = Wr(Vec::new());
    w.u8(MSG_START);
    w.u16(session);
    w.u8(profile);
    w.0
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct FinishMsg {
    pub session: u16,
    pub payload_size: u64,
    pub hash_code: u8,
    pub hash: Hash32,
    pub orig_hash: Hash32,
}

pub fn encode_finish(m: &FinishMsg) -> Vec<u8> {
    let mut w = Wr(Vec::new());
    w.u8(MSG_FINISH);
    w.u16(m.session);
    w.u64(m.payload_size);
    w.u8(m.hash_code);
    w.0.extend_from_slice(&m.hash);
    w.0.extend_from_slice(&m.orig_hash);
    w.0
}

pub fn decode_finish(b: &[u8]) -> Option<FinishMsg> {
    let mut r = Rd::new(b);
    if r.u8() != MSG_FINISH {
        return None;
    }
    let m = FinishMsg {
        session: r.u16(),
        payload_size: r.u64(),
        hash_code: r.u8(),
        hash: r.hash(),
        orig_hash: r.hash(),
    };
    r.ok.then_some(m)
}

/// Session id of an ABORT.
pub fn decode_abort(b: &[u8]) -> Option<u16> {
    let mut r = Rd::new(b);
    if r.u8() != MSG_ABORT {
        return None;
    }
    let s = r.u16();
    r.ok.then_some(s)
}

/// A control message in a control frame (P1 blocks, a 2-byte length in front).
pub fn frame_for_ctrl(
    msg: &[u8],
    session: u16,
    frame_no: u16,
    width: usize,
    callsign: &str,
) -> FrameSpec {
    let mut fs = FrameSpec {
        header: FrameHeader {
            width,
            profile: CTRL_PROFILE,
            kind: FrameType::Ctrl,
            session,
            frame_no,
            last_in_burst: true,
            callsign: callsign.into(),
            ..FrameHeader::default()
        },
        blocks: Vec::new(),
    };
    let mut data = (msg.len() as u16).to_le_bytes().to_vec();
    data.extend_from_slice(msg);
    let per = frame::payload_bytes(CTRL_PROFILE);
    if data.len().div_ceil(per) > CTRL_MAX_BLOCKS {
        return fs;
    }
    fs.blocks = data.chunks(per).map(|c| c.to_vec()).collect();
    fs
}

/// The message of a control frame whose blocks all passed.
pub fn msg_from_blocks(blocks: &[Option<Vec<u8>>]) -> Option<Vec<u8>> {
    let mut data = Vec::new();
    for b in blocks {
        data.extend_from_slice(b.as_ref()?);
    }
    if data.len() < 2 {
        return None;
    }
    let len = usize::from(u16::from_le_bytes([data[0], data[1]]));
    (len <= data.len() - 2).then(|| data[2..2 + len].to_vec())
}

/// A file name from the air made safe (no path, no leading dot, a small character set, at most 100 characters, no reserved device name).
pub fn safe_name(input: &str) -> String {
    let s = base_name(input);
    let mut o: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || ".-_()+ ".contains(c) {
                c
            } else {
                '_'
            }
        })
        .collect();
    o = o
        .trim_start_matches(['.', ' '])
        .trim_end_matches(['.', ' '])
        .to_string();
    if o.len() > 100 {
        let ext = o
            .rfind('.')
            .filter(|&d| o.len() - d <= 12)
            .map(|d| o[d..].to_string())
            .unwrap_or_default();
        o = format!("{}{}", &o[..100 - ext.len()], ext);
    }
    if o.is_empty() {
        o = "received.bin".into();
    }
    let stem = o.split('.').next().unwrap_or("").to_ascii_uppercase();
    if [
        "CON", "PRN", "AUX", "NUL", "COM1", "COM2", "COM3", "COM4", "LPT1", "LPT2", "LPT3",
    ]
    .contains(&stem.as_str())
    {
        o = format!("_{o}");
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(h: &Hash32) -> String {
        h.iter().map(|b| format!("{b:02x}")).collect()
    }

    #[test]
    fn hashes_and_messages() {
        assert_eq!(
            hex(&blake2s256(b"abc")),
            "508c5e8c327c14e2e1a72ba34eeb452f37458b209ed63a294d999b4c86675982"
        );
        assert_eq!(
            hex(&blake2s256(b"")),
            "69217a3079908094e11121d042354a7c1f55b6482ca1a51e1b250dfd1ed0eef9"
        );
        assert_eq!(
            hex(&sha256(b"abc")),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        let long = vec![7u8; 200];
        assert_ne!(blake2s256(&long), blake2s256(&long[..199]));
        let o = OpenMsg {
            session: 5,
            call_tx: "ONAIR".into(),
            call_rx: "CQ".into(),
            file_name: "/tmp/a.txt".into(),
            payload_size: 9,
            ..OpenMsg::default()
        };
        let d = decode_open(&encode_open(&o)).unwrap();
        assert_eq!(d.file_name, "a.txt");
        let f = FinishMsg {
            session: 5,
            payload_size: 9,
            hash: [3; 32],
            ..FinishMsg::default()
        };
        assert_eq!(decode_finish(&encode_finish(&f)), Some(f));
        assert_eq!(safe_name("../../etc/passwd"), "passwd");
        assert_eq!(safe_name("con.txt"), "_con.txt");
        assert_eq!(safe_name("..."), "received.bin");
    }
}
