// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// LZHUF (B2 framing) for Winlink. Ported from the OnAir C++ `core/src/winlink/lzhuf.cpp`, which is ported from wl2k-go lzhuf
// (Copyright 2016 Martin Hebnes Pedersen LA5NTA, MIT licence), a port of lzhuf.c of JNOS 2 (LZSS by Haruhiko Okumura, adaptive Huffman
// coding by Haruyasu Yoshizaki, edited by Kenji Rikitake; "use, distribute, and modify this program freely"). The order of tree updates
// follows wl2k-go so that the output matches it byte for byte.
//
// Parts ported from wl2k-go (https://github.com/la5nta/wl2k-go), under this notice:
//
// The MIT License (MIT)
// Copyright (c) 2014-2017 Martin Hebnes Pedersen (LA5NTA)
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the
// "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish,
// distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to
// the following conditions:
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
// CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
// SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

//! LZHUF compression, as Winlink B2 uses it.
//!
//! The B2 form is: CRC-16 (XMODEM, low byte first), then the length (4 bytes, little endian), then the LZHUF bits.

const N: usize = 2048;
const F: usize = 60;
const THRESHOLD: usize = 2;
const NIL: usize = N;
const NUM_CHAR: usize = 256 - THRESHOLD + F;
const T: usize = NUM_CHAR * 2 - 1;
const R: usize = T - 1;
const MAX_FREQ: u32 = 0x8000;

/// The largest output that [`decompress`] accepts by default.
pub const DEFAULT_MAX_LEN: usize = 64 << 20;

const P_CODE: [u8; 64] = [
    0x00, 0x20, 0x30, 0x40, 0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90, 0x94, 0x98, 0x9C,
    0xA0, 0xA4, 0xA8, 0xAC, 0xB0, 0xB4, 0xB8, 0xBC, 0xC0, 0xC2, 0xC4, 0xC6, 0xC8, 0xCA, 0xCC, 0xCE,
    0xD0, 0xD2, 0xD4, 0xD6, 0xD8, 0xDA, 0xDC, 0xDE, 0xE0, 0xE2, 0xE4, 0xE6, 0xE8, 0xEA, 0xEC, 0xEE,
    0xF0, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7, 0xF8, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF,
];
const P_LEN: [u8; 64] = [
    3, 4, 4, 4, 5, 5, 5, 5, 5, 5, 5, 5, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 7, 7, 7, 7, 7, 7, 7, 7,
    7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 7, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8,
];

/// The decode tables follow from the encode tables: `code[b]` is the index whose code is the top bits of `b`, `len[b]` is its length.
fn d_tables() -> ([u8; 256], [u8; 256]) {
    let mut code = [0u8; 256];
    let mut len = [0u8; 256];
    for i in 0..64 {
        let l = P_LEN[i] as usize;
        let span = 1usize << (8 - l);
        for k in 0..span {
            code[P_CODE[i] as usize + k] = i as u8;
            len[P_CODE[i] as usize + k] = l as u8;
        }
    }
    (code, len)
}

const fn crc_tab() -> [u16; 256] {
    let mut a = [0u16; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = (i << 8) as u16;
        let mut k = 0;
        while k < 8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
            k += 1;
        }
        a[i] = c;
        i += 1;
    }
    a
}
static CRC_TAB: [u16; 256] = crc_tab();

fn crc_step(sum: u16, c: u8) -> u16 {
    ((sum << 8) & 0xFF00) ^ CRC_TAB[(sum >> 8) as usize] ^ c as u16
}

/// The B2 checksum: CRC-16 XMODEM of the data with two zero bytes appended.
pub fn b2_crc16(d: &[u8]) -> u16 {
    let mut s = d.iter().fold(0u16, |s, &b| crc_step(s, b));
    s = crc_step(s, 0);
    crc_step(s, 0)
}

struct Tree {
    freq: Vec<u32>,
    prnt: Vec<usize>,
    son: Vec<usize>,
    dad: Vec<usize>,
    lson: Vec<usize>,
    rson: Vec<usize>,
    text: Vec<u8>,
    match_length: usize,
    match_position: usize,
}

impl Tree {
    fn new() -> Self {
        let mut z = Tree {
            freq: vec![0; T + 1],
            prnt: vec![0; T + NUM_CHAR],
            son: vec![0; T],
            dad: vec![0; N + 1],
            lson: vec![0; N + 1],
            rson: vec![0; N + 257],
            text: vec![0; N + F - 1],
            match_length: 0,
            match_position: 0,
        };
        for i in 0..NUM_CHAR {
            z.freq[i] = 1;
            z.son[i] = i + T;
            z.prnt[i + T] = i;
        }
        let mut i = 0;
        for j in NUM_CHAR..=R {
            z.freq[j] = z.freq[i] + z.freq[i + 1];
            z.son[j] = i;
            z.prnt[i] = j;
            z.prnt[i + 1] = j;
            i += 2;
        }
        z.freq[T] = 0xFFFF;
        z.prnt[R] = 0;
        z
    }

    fn init_tree(&mut self) {
        for i in N + 1..=N + 256 {
            self.rson[i] = NIL;
        }
        for i in 0..N {
            self.dad[i] = NIL;
        }
    }

    fn delete_node(&mut self, p: usize) {
        if self.dad[p] == NIL {
            return;
        }
        let q;
        if self.rson[p] == NIL {
            q = self.lson[p];
        } else if self.lson[p] == NIL {
            q = self.rson[p];
        } else {
            let mut qq = self.lson[p];
            if self.rson[qq] != NIL {
                while self.rson[qq] != NIL {
                    qq = self.rson[qq];
                }
                let dq = self.dad[qq];
                self.rson[dq] = self.lson[qq];
                let lq = self.lson[qq];
                self.dad[lq] = dq;
                self.lson[qq] = self.lson[p];
                let lp = self.lson[p];
                self.dad[lp] = qq;
            }
            self.rson[qq] = self.rson[p];
            let rp = self.rson[p];
            self.dad[rp] = qq;
            q = qq;
        }
        self.dad[q] = self.dad[p];
        let dp = self.dad[p];
        if self.rson[dp] == p {
            self.rson[dp] = q;
        } else {
            self.lson[dp] = q;
        }
        self.dad[p] = NIL;
    }

    fn insert_node(&mut self, r: usize) {
        let mut cmp: i32 = 1;
        let mut p = N + 1 + self.text[r] as usize;
        self.rson[r] = NIL;
        self.lson[r] = NIL;
        self.match_length = 0;
        loop {
            if cmp >= 0 {
                if self.rson[p] != NIL {
                    p = self.rson[p];
                } else {
                    self.rson[p] = r;
                    self.dad[r] = p;
                    return;
                }
            } else if self.lson[p] != NIL {
                p = self.lson[p];
            } else {
                self.lson[p] = r;
                self.dad[r] = p;
                return;
            }
            let mut i = 1;
            while i < F {
                cmp = self.text[r + i] as i32 - self.text[p + i] as i32;
                if cmp != 0 {
                    break;
                }
                i += 1;
            }
            if i > THRESHOLD {
                let c = (r.wrapping_sub(p) & (N - 1)).wrapping_sub(1);
                if i > self.match_length {
                    self.match_position = c;
                    self.match_length = i;
                    if self.match_length >= F {
                        break;
                    }
                }
                if i == self.match_length && c < self.match_position {
                    self.match_position = c;
                }
            }
        }
        self.dad[r] = self.dad[p];
        self.lson[r] = self.lson[p];
        self.rson[r] = self.rson[p];
        let (lp, rp) = (self.lson[p], self.rson[p]);
        self.dad[lp] = r;
        self.dad[rp] = r;
        let dp = self.dad[p];
        if self.rson[dp] == p {
            self.rson[dp] = r;
        } else {
            self.lson[dp] = r;
        }
        self.dad[p] = NIL;
    }

    fn reconst(&mut self) {
        let mut j = 0;
        for i in 0..T {
            if self.son[i] >= T {
                self.freq[j] = self.freq[i].div_ceil(2);
                self.son[j] = self.son[i];
                j += 1;
            }
        }
        let mut i = 0;
        for jj in NUM_CHAR..T {
            let f = self.freq[i] + self.freq[i + 1];
            self.freq[jj] = f;
            let mut k = jj;
            while f < self.freq[k - 1] {
                k -= 1;
            }
            let mut m = jj;
            while m > k {
                self.freq[m] = self.freq[m - 1];
                self.son[m] = self.son[m - 1];
                m -= 1;
            }
            self.freq[k] = f;
            self.son[k] = i;
            i += 2;
        }
        for i in 0..T {
            let k = self.son[i];
            if k >= T {
                self.prnt[k] = i;
            } else {
                self.prnt[k] = i;
                self.prnt[k + 1] = i;
            }
        }
    }

    fn update(&mut self, c: usize) {
        if self.freq[R] == MAX_FREQ {
            self.reconst();
        }
        let mut c = self.prnt[c + T];
        loop {
            self.freq[c] += 1;
            let k = self.freq[c];
            if k <= self.freq[c + 1] {
                c = self.prnt[c];
                if c == 0 {
                    break;
                }
                continue;
            }
            let mut l = c + 1;
            while k > self.freq[l + 1] {
                l += 1;
            }
            self.freq[c] = self.freq[l];
            self.freq[l] = k;
            let i = self.son[c];
            self.prnt[i] = l;
            if i < T {
                self.prnt[i + 1] = l;
            }
            let jn = self.son[l];
            self.son[l] = i;
            self.prnt[jn] = c;
            if jn < T {
                self.prnt[jn + 1] = c;
            }
            self.son[c] = jn;
            c = self.prnt[l];
            if c == 0 {
                break;
            }
        }
    }
}

struct Encoder {
    z: Tree,
    out: Vec<u8>,
    putbuf: u32,
    putlen: u32,
    len: usize,
    r: usize,
    s: usize,
    last_match_length: isize,
    pre_filled: bool,
}

impl Encoder {
    fn new() -> Self {
        let mut z = Tree::new();
        z.init_tree();
        for i in 0..N - F {
            z.text[i] = b' ';
        }
        Encoder {
            z,
            out: Vec::new(),
            putbuf: 0,
            putlen: 0,
            len: 0,
            r: N - F,
            s: 0,
            last_match_length: 0,
            pre_filled: false,
        }
    }

    fn put_code(&mut self, l: u32, c: u32) {
        self.putbuf |= c >> self.putlen;
        self.putbuf &= 0xFFFF;
        self.putlen += l;
        if self.putlen < 8 {
            return;
        }
        self.out.push((self.putbuf >> 8) as u8);
        self.putlen -= 8;
        if self.putlen >= 8 {
            self.out.push(self.putbuf as u8);
            self.putlen -= 8;
            self.putbuf = (c << (l - self.putlen)) & 0xFFFF;
        } else {
            self.putbuf = (self.putbuf << 8) & 0xFFFF;
        }
    }

    fn encode_char(&mut self, c: usize) {
        let mut i: u32 = 0;
        let mut j = 0;
        let mut k = self.z.prnt[c + T];
        loop {
            i >>= 1;
            j += 1;
            if k & 1 != 0 {
                i += 0x8000;
            }
            k = self.z.prnt[k];
            if k == R {
                break;
            }
        }
        self.put_code(j, i);
        self.z.update(c);
    }

    fn encode_position(&mut self, c: usize) {
        let i = c >> 6;
        self.put_code(P_LEN[i] as u32, (P_CODE[i] as u32) << 8);
        self.put_code(6, ((c & 0x3F) as u32) << 10);
    }

    fn encode(&mut self) {
        if self.len == 0 {
            return;
        }
        if self.z.match_length > self.len {
            self.z.match_length = self.len;
        }
        if self.z.match_length <= THRESHOLD {
            self.z.match_length = 1;
            let c = self.z.text[self.r] as usize;
            self.encode_char(c);
        } else {
            self.encode_char(255 - THRESHOLD + self.z.match_length);
            self.encode_position(self.z.match_position);
        }
        self.last_match_length = self.z.match_length as isize;
    }

    fn advance(&mut self, c: Option<u8>) {
        if let Some(c) = c {
            self.z.text[self.s] = c;
            if self.s < F - 1 {
                self.z.text[self.s + N] = c;
            }
            self.len += 1;
        }
        self.z.insert_node(self.r);
        self.last_match_length -= 1;
        if self.last_match_length == 0 {
            self.encode();
        }
        self.z.delete_node(self.s);
        self.s = (self.s + 1) & (N - 1);
        self.r = (self.r + 1) & (N - 1);
        self.len -= 1;
    }

    fn write(&mut self, p: &[u8]) {
        let mut i = 0;
        while !self.pre_filled && i < p.len() {
            self.z.text[self.r + self.len] = p[i];
            i += 1;
            self.len += 1;
            self.z.insert_node(self.r - self.len);
            self.last_match_length = 1;
            self.pre_filled = self.len == F;
        }
        for &b in &p[i..] {
            self.advance(Some(b));
        }
    }

    fn close(&mut self) {
        while self.len > 0 {
            self.advance(None);
        }
        self.encode();
        if self.putlen != 0 {
            self.out.push((self.putbuf >> 8) as u8);
        }
    }
}

struct BitReader<'a> {
    d: &'a [u8],
    pos: usize,
    acc: u64,
    bits: u32,
    eof: bool,
}

impl BitReader<'_> {
    fn read(&mut self, k: u32) -> usize {
        while k > self.bits {
            if self.pos >= self.d.len() {
                self.eof = true;
                return 0;
            }
            self.acc = (self.acc << 8) | self.d[self.pos] as u64;
            self.pos += 1;
            self.bits += 8;
        }
        let v = ((self.acc >> (self.bits - k)) & ((1u64 << k) - 1)) as usize;
        self.bits -= k;
        v
    }
}

/// Compresses `d`. With `b2`, the CRC-16 comes first (the Winlink B2 form).
pub fn compress(d: &[u8], b2: bool) -> Vec<u8> {
    let mut e = Encoder::new();
    e.write(d);
    e.close();
    let mut body = Vec::with_capacity(e.out.len() + 6);
    body.extend_from_slice(&(d.len() as u32).to_le_bytes());
    body.extend_from_slice(&e.out);
    if !b2 {
        return body;
    }
    let c = b2_crc16(&body);
    let mut v = Vec::with_capacity(body.len() + 2);
    v.extend_from_slice(&c.to_le_bytes());
    v.extend_from_slice(&body);
    v
}

/// Decompresses `d`. With `b2`, the CRC-16 is checked first. A length above `max_len` is refused.
pub fn decompress(d: &[u8], b2: bool, max_len: usize) -> Result<Vec<u8>, &'static str> {
    let mut p = 0;
    if b2 {
        if d.len() < 2 {
            return Err("short header");
        }
        let crc = u16::from_le_bytes([d[0], d[1]]);
        p = 2;
        if b2_crc16(&d[2..]) != crc {
            return Err("CRC mismatch");
        }
    }
    if d.len() < p + 4 {
        return Err("short header");
    }
    let size = u32::from_le_bytes([d[p], d[p + 1], d[p + 2], d[p + 3]]) as usize;
    p += 4;
    if size > max_len {
        return Err("implausible length");
    }
    let mut z = Tree::new();
    for i in 0..N - F {
        z.text[i] = b' ';
    }
    let mut r = N - F;
    let mut br = BitReader {
        d: &d[p..],
        pos: 0,
        acc: 0,
        bits: 0,
        eof: false,
    };
    let (tcode, tlen) = d_tables();
    let mut out = Vec::with_capacity(size);
    while out.len() < size {
        let mut c = z.son[R];
        while c < T {
            c += br.read(1);
            c = z.son[c];
        }
        c -= T;
        z.update(c);
        if br.eof {
            return Err("unexpected end of data");
        }
        if c < 256 {
            out.push(c as u8);
            z.text[r] = c as u8;
            r = (r + 1) & (N - 1);
            continue;
        }
        let mut i = br.read(8);
        let hi = (tcode[i] as usize) << 6;
        let mut j = tlen[i] as i32 - 2;
        while j > 0 {
            i = (i << 1) + br.read(1);
            j -= 1;
        }
        let pos = hi | (i & 0x3F);
        if br.eof {
            return Err("unexpected end of data");
        }
        let start = r.wrapping_sub(pos + 1) & (N - 1);
        let cnt = c - 255 + THRESHOLD;
        for k in 0..cnt {
            if out.len() >= size {
                break;
            }
            let b = z.text[(start + k) & (N - 1)];
            out.push(b);
            z.text[r] = b;
            r = (r + 1) & (N - 1);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::winlink::vectors::VECS;

    #[test]
    fn vectors_decode_and_encode_byte_for_byte() {
        for (i, (plain, lzh)) in VECS.iter().enumerate() {
            let out = decompress(lzh, true, DEFAULT_MAX_LEN)
                .unwrap_or_else(|e| panic!("vector {i}: {e}"));
            assert_eq!(&out[..], *plain, "vector {i} plain text");
            assert_eq!(
                &compress(plain, true)[..],
                *lzh,
                "vector {i} encodes byte for byte"
            );
        }
    }

    #[test]
    fn crc() {
        assert_eq!(b2_crc16(b"123456789"), 0x31C3);
    }

    fn rng(s: &mut u64) -> u32 {
        *s ^= *s << 13;
        *s ^= *s >> 7;
        *s ^= *s << 17;
        (*s >> 16) as u32
    }

    #[test]
    fn round_trips() {
        let mut s = 7u64;
        let mut cases: Vec<Vec<u8>> = vec![vec![], vec![b'A'], vec![b' '; 5000], vec![b'x'; 70000]];
        cases.push((0..30000).map(|_| rng(&mut s) as u8).collect());
        let mut t = String::new();
        while t.len() < 200_000 {
            t += &format!(
                "Mid: ABCDEFGHIJKL\r\nSubject: test {}\r\nBody text with some words\r\n",
                rng(&mut s) % 1000
            );
        }
        cases.push(t.into_bytes());
        for (i, c) in cases.iter().enumerate() {
            for b2 in [false, true] {
                let z = compress(c, b2);
                assert_eq!(
                    decompress(&z, b2, DEFAULT_MAX_LEN).as_ref(),
                    Ok(c),
                    "case {i} b2 {b2}"
                );
            }
        }
        assert_eq!(compress(&[], true).len(), 6);
    }

    #[test]
    fn damage_is_refused() {
        let c = VECS[VECS.len() - 1].1.to_vec();
        for pos in [0, 3, 100, c.len() - 1] {
            let mut d = c.clone();
            d[pos] ^= 0x10;
            assert!(
                decompress(&d, true, DEFAULT_MAX_LEN).is_err(),
                "flip at {pos}"
            );
        }
        assert!(decompress(&c[..c.len() / 2], true, DEFAULT_MAX_LEN).is_err());
        assert!(decompress(&c[..3], true, DEFAULT_MAX_LEN).is_err());
        let nb = &c[2..2 + (c.len() - 2) / 2];
        assert!(decompress(nb, false, DEFAULT_MAX_LEN).is_err());
        assert_eq!(decompress(&c, true, 100), Err("implausible length"));
    }
}
