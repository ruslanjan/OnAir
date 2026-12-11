// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Tests of the soft block decoder.

use super::soft::{TRIES, decode_block, may_be_suffix};
use crate::acars::signal::{self, BlockSpec, Rng};

/// The soft bits of a block as the framer hands them over (text, check bytes, DEL) and its text bytes.
fn block() -> (Vec<f32>, Vec<u8>) {
    let spec = BlockSpec {
        mode: b'2',
        reg: ".N123AB".into(),
        ack: 0x15,
        label: *b"H1",
        block_id: b'3',
        text: Some("M01ABA0123#M1B/PS POS N52123 E004321".into()),
        last: true,
    };
    let frame = signal::build_frame(&spec);
    // 16 pre-key, '+', '*', SYN, SYN, SOH come first
    let body = &frame[21..];
    let soft = signal::frame_bits(body)
        .iter()
        .map(|&b| if b == 1 { 1.0 } else { -1.0 })
        .collect();
    (soft, body[..body.len() - 3].to_vec())
}

fn decode(soft: &[f32]) -> Option<(Vec<u8>, i32)> {
    decode_block(soft, &mut { TRIES })
}

#[test]
fn clean_block() {
    let (soft, txt) = block();
    assert_eq!(decode(&soft), Some((txt, 0)));
    let n = soft.len();
    assert!(may_be_suffix(&soft[n - 32..n - 24], 1.0));
    assert!(!may_be_suffix(&soft[n - 40..n - 32], 1.0));
}

#[test]
fn the_least_sure_bit_of_a_character_with_wrong_parity_is_turned() {
    let (mut soft, txt) = block();
    for at in [3, 20 * 8 + 5, 31 * 8 + 7] {
        soft[at] *= -0.1;
    }
    assert_eq!(decode(&soft), Some((txt, 3)));
}

#[test]
fn the_check_sequence_picks_among_the_next_likely_corrections() {
    let (clean, txt) = block();
    // the wrong bit is not the least sure one of its character
    let mut soft = clean.clone();
    soft[20 * 8 + 5] *= -0.3;
    soft[20 * 8 + 1] *= 0.1;
    assert_eq!(decode(&soft), Some((txt.clone(), 1)));
    // two wrong bits in one character: the parity does not see them
    let mut soft = clean.clone();
    soft[25 * 8 + 2] *= -0.2;
    soft[25 * 8 + 6] *= -0.3;
    assert_eq!(decode(&soft), Some((txt.clone(), 2)));
    // a wrong bit in a check byte, and one in the text
    let mut soft = clean.clone();
    let n = soft.len();
    soft[n - 16 - 3] *= -0.2;
    soft[14 * 8] *= -0.2;
    assert_eq!(decode(&soft), Some((txt.clone(), 2)));
    // without the DEL after the check bytes nothing from the list is tried
    let mut soft = clean.clone();
    soft[25 * 8 + 2] *= -0.2;
    soft[25 * 8 + 6] *= -0.3;
    for v in &mut soft[n - 8..] {
        *v = -1.0;
    }
    assert_eq!(decode(&soft), None);
    // sure bits are not turned: two strong wrong bits in a character stay wrong
    let mut soft = clean.clone();
    soft[25 * 8 + 2] *= -1.0;
    soft[25 * 8 + 6] *= -1.0;
    assert_eq!(decode(&soft), None);
    // more wrong bits than the list reaches
    let mut soft = clean;
    for k in 0..6 {
        soft[(14 + 2 * k) * 8 + 1] *= -0.3;
        soft[(14 + 2 * k) * 8 + 4] *= -0.3;
    }
    assert_eq!(decode(&soft), None);
}

#[test]
fn the_tries_are_counted() {
    let (mut soft, _) = block();
    soft[25 * 8 + 2] *= -0.2;
    soft[25 * 8 + 6] *= -0.3;
    let mut left = 0;
    assert_eq!(decode_block(&soft, &mut left), None);
    let mut left = TRIES;
    assert!(decode_block(&soft, &mut left).is_some());
    assert!(left < TRIES);
}

#[test]
fn noise_is_no_block() {
    let mut r = Rng::new(7);
    let mut passed = 0;
    for _ in 0..20_000 {
        let bytes = 20 + r.below(60) as usize;
        let mut soft: Vec<f32> = (0..bytes * 8)
            .map(|_| (r.uni() + r.uni() + r.uni() - 1.5) as f32)
            .collect();
        // the suffix and the DEL are there by chance
        let n = soft.len();
        for (k, v) in soft[n - 32..n - 24].iter_mut().enumerate() {
            *v = if signal::ETX >> k & 1 == 1 { 0.5 } else { -0.5 };
        }
        for v in &mut soft[n - 8..n - 1] {
            *v = 0.5;
        }
        passed += decode(&soft).is_some() as u32;
    }
    assert_eq!(passed, 0);
}

#[test]
fn short_or_broken_input() {
    assert_eq!(decode(&[]), None);
    assert_eq!(decode(&[1.0; 64]), None);
    assert_eq!(decode(&[0.0; 400]), None);
    assert_eq!(decode(&[f32::NAN; 400]), None);
    assert_eq!(decode(&vec![1.0; 8 * 400]), None);
}
