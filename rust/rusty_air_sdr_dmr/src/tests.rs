// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Unit tests for the DMR layer with the known vectors that do not need the C++ reference: slot type, sync patterns, trellis and BPTC round trips, text formats.
use crate::bits::Out;
use crate::burst;
use crate::codes::{self, Hamming};
use crate::data;
use crate::lc;
use crate::product;
use crate::text::{self, Buf};

#[test]
fn slot_type_round_trip() {
    for cc in 0..16 {
        for dt in 0..16 {
            let info = (cc << 4 | dt) as u32;
            let w = (info << 12) | codes::golay2008_parity(info);
            assert_eq!(codes::golay2008_decode(w ^ 0b101), Some((2, info)));
        }
    }
}

#[test]
fn sync_patterns_match_themselves() {
    for s in 0..burst::SYNC_COUNT {
        let mut bits = [0u8; 48];
        Out::new(&mut bits).put(burst::SYNC_WORDS[s], 48);
        assert_eq!(burst::match_sync(&bits, 0), (s as i32, 0));
    }
}

#[test]
fn bptc_trellis_round_trip() {
    let mut info = [0u8; 96];
    for (i, x) in info.iter_mut().enumerate() {
        *x = ((i * 5 + 1) % 3 == 0) as u8;
    }
    let mut tx = product::bptc196_encode(&info);
    tx[40] ^= 1;
    let mut out = [0u8; 96];
    assert_eq!(product::bptc196_decode(&tx, &mut out), 1);
    assert_eq!(out, info);
    let data: [u8; 18] = core::array::from_fn(|i| (i * 17 + 3) as u8);
    let tx = product::trellis34_encode(&data);
    let mut sym = [0f32; 98];
    for k in 0..98 {
        sym[k] = product::dibit_to_symbol(u32::from(tx[2 * k]) << 1 | u32::from(tx[2 * k + 1])) as f32;
    }
    let mut d2 = [0u8; 18];
    assert_eq!(product::trellis34_decode(&sym, &mut d2), 0);
    assert_eq!(d2, data);
}

#[test]
fn hamming_corrects_one_bit() {
    for k in [Hamming::H1393, Hamming::H15113, Hamming::H16114, Hamming::H17123] {
        let (ki, p) = (k.info_bits(), k.parity_bits());
        let info = 0x155u32 & ((1 << ki) - 1);
        let w = (info << p) | codes::hamming_parity(k, info);
        for b in 0..ki + p {
            let mut x = w ^ (1 << b);
            assert_eq!(codes::hamming_correct(k, &mut x), 1);
            assert_eq!(x, w);
        }
    }
}

#[test]
fn csbk_and_data_header_round_trip() {
    let c = lc::Csbk { lb: true, pf: false, opcode: 0x26, fid: 0, data: [1, 2, 3, 4, 5, 6, 7, 8] };
    let mut info = [0u8; 96];
    lc::csbk_info(&c, &mut info);
    assert_eq!(lc::csbk_parse(&info), Some(c));
    info[3] ^= 1;
    assert_eq!(lc::csbk_parse(&info), None);
    let h = data::DataHeader {
        dpf: data::DPF_CONFIRMED,
        sap: 4,
        group: true,
        dst: 1234,
        src: 4321,
        blocks: 5,
        pad: 3,
        fmf: true,
        fsn: 2,
        ns: 3,
        ..Default::default()
    };
    let (ok, r) = data::parse_data_header(&data::pack_data_header(&h));
    assert!(ok);
    assert_eq!(r, h);
}

#[test]
fn text_formats() {
    let mut buf = [0u8; 64];
    let mut b = Buf::new(&mut buf);
    text::text_from_bytes(b"Hello", text::DD_ISO8859_1, false, &mut b);
    assert_eq!(&buf[..5], b"Hello");
    let mut b = Buf::new(&mut buf);
    text::text_from_bytes(&[0x00, 0x48, 0x00, 0x69], 3, true, &mut b);
    let n = b.n;
    assert_eq!(&buf[..n], b"Hi");
}

#[test]
fn utf16_le_sent_under_a_be_label_is_read_as_le() {
    // #300: the import radios send little-endian text under the big-endian format code
    for &fmt in &[text::DD_UTF16_BE, text::DD_UTF16] {
        for (src, want) in [(&[b'H', 0, b'i', 0, b'!', 0][..], &b"Hi!"[..]), (&[0, b'H', 0, b'i'][..], &b"Hi"[..])] {
            let mut buf = [0u8; 64];
            let mut b = Buf::new(&mut buf);
            text::text_from_bytes(src, fmt, false, &mut b);
            let n = b.n;
            assert_eq!(&buf[..n], want);
        }
    }
}

/// A deterministic noise source for the soft decoder tests (sum of uniforms, close to Gaussian).
fn noise(state: &mut u64) -> f32 {
    let mut s = 0.0;
    for _ in 0..12 {
        *state ^= *state << 13;
        *state ^= *state >> 7;
        *state ^= *state << 17;
        s += (*state >> 40) as f32 / (1u64 << 24) as f32;
    }
    s - 6.0
}

#[test]
fn soft_bptc_reads_what_the_hard_decoder_cannot() {
    use crate::product::{bptc196_decode, bptc196_decode_soft, bptc196_encode};
    let mut st = 0x0123_4567_89AB_CDEF_u64;
    let (mut hard_ok, mut soft_ok, mut wrong) = (0, 0, 0);
    for t in 0..300 {
        let mut info = [0u8; 96];
        for (i, b) in info.iter_mut().enumerate() {
            *b = ((t * 31 + i * 7 + (i * i) % 5) % 3 == 0) as u8;
        }
        let tx = bptc196_encode(&info);
        // +-1 with noise of sigma 0.65: about 6 % of the bits are wrong
        let mut soft = [0f32; 196];
        let mut bits = [0u8; 196];
        for i in 0..196 {
            soft[i] = (1.0 - 2.0 * f32::from(tx[i])) + 0.65 * noise(&mut st);
            bits[i] = u8::from(soft[i] < 0.0);
        }
        let mut out = [0u8; 96];
        if bptc196_decode(&bits, &mut out) >= 0 && out == info {
            hard_ok += 1;
        }
        let mut out = [0u8; 96];
        if bptc196_decode_soft(&soft, &mut out) >= 0 {
            if out == info {
                soft_ok += 1;
            } else {
                wrong += 1;
            }
        }
    }
    assert!(soft_ok >= 290 && hard_ok <= 150 && wrong <= 1, "hard {hard_ok}, soft {soft_ok}, wrong {wrong} of 300");
    // a clean block comes back unchanged; noise alone gives no word near it
    let info = [1u8; 96];
    let tx = bptc196_encode(&info);
    let soft: [f32; 196] = core::array::from_fn(|i| 1.0 - 2.0 * f32::from(tx[i]));
    let mut out = [0u8; 96];
    assert_eq!(bptc196_decode_soft(&soft, &mut out), 0);
    assert_eq!(out, info);
    let mut found = 0;
    for _ in 0..200 {
        let soft: [f32; 196] = core::array::from_fn(|_| noise(&mut st));
        found += i32::from((0..=16).contains(&bptc196_decode_soft(&soft, &mut out)));
    }
    assert_eq!(found, 0, "noise blocks decoded with few bits changed");
}

#[test]
fn soft_slot_type_and_emb() {
    use crate::codes::{golay2008_decode_soft, golay2008_parity, qr1676_decode_soft, qr1676_parity};
    let info = 0x13u32;
    let w = (info << 12) | golay2008_parity(info);
    let mut soft: [f32; 20] = core::array::from_fn(|j| if (w >> (19 - j)) & 1 != 0 { -1.0 } else { 1.0 });
    // four weak wrong bits: one more than the hard decoder corrects
    for j in [1, 6, 11, 17] {
        soft[j] *= -0.2;
    }
    assert_eq!(golay2008_decode_soft(&soft, |_| true), Some((4, info)));
    assert_eq!(golay2008_decode_soft(&soft, |i| i >> 4 == 2).map(|r| r.1 >> 4), Some(2));
    let info = 0x2Bu32;
    let w = (info << 9) | qr1676_parity(info);
    let mut soft: [f32; 16] = core::array::from_fn(|j| if (w >> (15 - j)) & 1 != 0 { -1.0 } else { 1.0 });
    for j in [0, 7, 12] {
        soft[j] *= -0.2;
    }
    assert_eq!(qr1676_decode_soft(&soft, |_| true), Some((3, info)));
}

#[test]
fn soft_embedded_lc_reads_what_the_hard_decoder_cannot() {
    use crate::product::{emb_lc_decode, emb_lc_decode_soft, emb_lc_encode};
    let mut st = 0x0FED_CBA9_8765_4321_u64;
    let (mut hard_ok, mut soft_ok, mut wrong) = (0, 0, 0);
    for t in 0..300usize {
        let lc: [u8; 9] = core::array::from_fn(|i| (t * 37 + i * 101 + 5) as u8);
        let mut frag = [[0u8; 32]; 4];
        emb_lc_encode(&lc, &mut frag);
        let mut soft = [[0f32; 32]; 4];
        let mut bits = [[0u8; 32]; 4];
        for f in 0..4 {
            for i in 0..32 {
                soft[f][i] = (1.0 - 2.0 * f32::from(frag[f][i])) + 0.6 * noise(&mut st);
                bits[f][i] = u8::from(soft[f][i] < 0.0);
            }
        }
        let mut out = [0u8; 9];
        hard_ok += i32::from(emb_lc_decode(&bits, &mut out) >= 0 && out == lc);
        let mut out = [0u8; 9];
        if emb_lc_decode_soft(&soft, &mut out) >= 0 {
            if out == lc {
                soft_ok += 1;
            } else {
                wrong += 1;
            }
        }
    }
    assert!(soft_ok >= 285 && hard_ok <= 200 && wrong <= 1, "hard {hard_ok}, soft {soft_ok}, wrong {wrong} of 300");
    // noise alone: no word with few bits changed
    let mut out = [0u8; 9];
    let mut found = 0;
    for _ in 0..300 {
        let soft: [[f32; 32]; 4] = core::array::from_fn(|_| core::array::from_fn(|_| noise(&mut st)));
        found += i32::from((0..=6).contains(&emb_lc_decode_soft(&soft, &mut out)));
    }
    assert_eq!(found, 0);
}
