// SPDX-License-Identifier: GPL-3.0-or-later
//! Tests of the RDS data layer.

use super::ec::BURSTS;
use super::*;

#[test]
fn checkword_and_offsets() {
    for off in OFFSETS {
        assert_eq!(syndrome(encode_block(0x1234, off)), off);
    }
    // a one-bit error never gives a valid syndrome of the same position
    let b = encode_block(0xC201, OFFSET_A);
    for i in 0..26 {
        assert_ne!(syndrome(b ^ (1 << i)), OFFSET_A);
    }
}

#[test]
fn encoder_to_decoder() {
    let mut enc = RdsEncoder::new(0xC201, 10, "ONAIR RS", "OnAir Rust port test signal");
    let mut dec = RdsDecoder::default();
    let mut bits = Vec::new();
    // start in the middle of a block
    for _ in 0..80 {
        enc.next_group(&mut bits);
    }
    let mut prev = false;
    let mut ev = Vec::new();
    for &d in &bits[13..] {
        dec.push_bit(d ^ prev);
        prev = d;
        ev.extend(dec.drain_events());
    }
    assert!(
        ev.contains(&RdsEvent::Ps {
            pi: Some(0xC201),
            ps: "ONAIR RS".into()
        }),
        "{ev:?}"
    );
    assert!(
        ev.contains(&RdsEvent::Rt {
            pi: Some(0xC201),
            rt: "OnAir Rust port test signal".into()
        }),
        "{ev:?}"
    );
    assert_eq!(ev.len(), 2, "{ev:?}");
    assert_eq!(dec.pty, 10);
}

/// The data bits of `n` groups of the test encoder (differential decoding done).
fn data_bits(enc: &mut RdsEncoder, n: usize) -> Vec<bool> {
    let mut ch = Vec::new();
    for _ in 0..n {
        enc.next_group(&mut ch);
    }
    let mut prev = false;
    ch.iter()
        .map(|&d| {
            let b = d ^ prev;
            prev = d;
            b
        })
        .collect()
}

#[test]
fn burst_syndromes_are_unique_and_not_offsets() {
    for (i, &(s, _)) in BURSTS.iter().enumerate() {
        assert_ne!(s, 0);
        for &(t, _) in &BURSTS[i + 1..] {
            assert_ne!(s, t);
        }
    }
}

#[test]
fn one_and_two_bit_bursts_are_corrected() {
    let offs = [OFFSET_A, OFFSET_B, OFFSET_C, OFFSET_D];
    for (pos, off) in offs.into_iter().enumerate() {
        let b = encode_block(0xA5C3, off);
        for &(_, pat) in &BURSTS {
            let bad = b ^ pat;
            assert_eq!(
                ec::correct(bad, syndrome(bad), pos),
                Some(b),
                "pos {pos} pat {pat:x}"
            );
        }
    }
    // C' in position 2
    let b = encode_block(0x1234, OFFSET_C2);
    assert_eq!(ec::correct(b ^ 0x300, syndrome(b ^ 0x300), 2), Some(b));
}

/// One wrong channel symbol in every group (two wrong data bits, each time
/// at another place): without the correction no group would pass.
#[test]
fn damaged_groups_decode_after_a_repeat() {
    let mut enc = RdsEncoder::new(0xC201, 10, "ONAIR RS", "Error correction");
    let mut bits = data_bits(&mut enc, 200);
    // the first 20 groups stay clean (acquisition), then blocks B or D of each group
    for g in 20..200 {
        let block = if g % 2 == 0 { 1 } else { 3 };
        let at = g * 104 + block * 26 + (g * 7) % 25;
        bits[at] ^= true;
        bits[at + 1] ^= true;
    }
    let mut dec = RdsDecoder::default();
    let mut ev = Vec::new();
    for &b in &bits[..20 * 104] {
        dec.push_bit(b);
    }
    let clean_groups = dec.groups;
    dec.ps.clear();
    dec.rt.clear();
    for &b in &bits[20 * 104..] {
        dec.push_bit(b);
        ev.extend(dec.drain_events());
    }
    assert!(dec.synced());
    assert_eq!(dec.blocks_bad, 0);
    assert_eq!(dec.blocks_corrected, 180);
    // most damaged groups are used: each one came before (clean or corrected)
    assert!(
        dec.groups - clean_groups > 150,
        "{}",
        dec.groups - clean_groups
    );
    assert_eq!(dec.ps, "ONAIR RS");
    assert_eq!(dec.rt, "Error correction");
    assert_eq!(dec.pi, Some(0xC201));
}

/// A corrected group that never came before is not used.
#[test]
fn a_single_corrected_group_is_not_used() {
    let mut enc = RdsEncoder::new(0x1234, 3, "STATION1", "Text one");
    let bits = data_bits(&mut enc, 40);
    let mut dec = RdsDecoder::default();
    for &b in &bits {
        dec.push_bit(b);
    }
    let groups = dec.groups;
    // a group of another station, with a one-bit error in block D
    let mut other = RdsEncoder::new(0x1234, 3, "CHANGED!", "Text one");
    let mut ob = data_bits(&mut other, 1);
    ob[3 * 26 + 5] ^= true;
    // the first data bit depends on the last channel bit of the stream before: skip block A
    for &b in &ob[26..] {
        dec.push_bit(b);
    }
    assert_eq!(dec.blocks_corrected, 1);
    assert_eq!(dec.groups, groups);
    assert_eq!(dec.ps, "STATION1");
}
