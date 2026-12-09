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
use crate::winlink::vectors::VECS;

#[test]
fn vectors_decode_and_encode_byte_for_byte() {
    for (i, (plain, lzh)) in VECS.iter().enumerate() {
        let out =
            decompress(lzh, true, DEFAULT_MAX_LEN).unwrap_or_else(|e| panic!("vector {i}: {e}"));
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
