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

/// The decode tables follow from the encode tables: `code[b]` is the index whose code is the top bits of `b`, `len[b]` is its length.
pub(super) fn d_tables() -> ([u8; 256], [u8; 256]) {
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

pub(super) const fn crc_tab() -> [u16; 256] {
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

fn crc_step(sum: u16, c: u8) -> u16 {
    ((sum << 8) & 0xFF00) ^ CRC_TAB[(sum >> 8) as usize] ^ c as u16
}

/// The B2 checksum: CRC-16 XMODEM of the data with two zero bytes appended.
pub fn b2_crc16(d: &[u8]) -> u16 {
    let mut s = d.iter().fold(0u16, |s, &b| crc_step(s, b));
    s = crc_step(s, 0);
    crc_step(s, 0)
}

impl Tree {
    pub(super) fn new() -> Self {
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

    pub(super) fn init_tree(&mut self) {
        for i in N + 1..=N + 256 {
            self.rson[i] = NIL;
        }
        for i in 0..N {
            self.dad[i] = NIL;
        }
    }

    pub(super) fn delete_node(&mut self, p: usize) {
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

    pub(super) fn insert_node(&mut self, r: usize) {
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

    pub(super) fn update(&mut self, c: usize) {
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
