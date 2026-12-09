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

use super::*;

impl Encoder {
    pub(super) fn new() -> Self {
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

    pub(super) fn encode(&mut self) {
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
