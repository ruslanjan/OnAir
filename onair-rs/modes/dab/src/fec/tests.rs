// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn tables_have_their_sizes() {
    let fi = freq_interleaver();
    assert_eq!(fi.len(), CARRIERS);
    let mut seen = std::collections::HashSet::new();
    for &k in &fi {
        assert!(k != 0 && (-768..=768).contains(&k));
        assert!(seen.insert(k));
    }
    assert_eq!(
        kept_positions(&fic_blocks(), 3096).map(|v| v.len()),
        Some(2304)
    );
    // every UEP row and the usual EEP profiles fit their sizes
    for i in 0..64 {
        assert!(
            sub_coding(
                uep_geometry(i).unwrap().0,
                Protection {
                    eep: false,
                    uep_index: i,
                    ..Default::default()
                }
            )
            .is_some(),
            "uep {i}"
        );
    }
    for br in [32u32, 48, 64, 96, 128, 192] {
        for level in 0..4 {
            if let Some(size) = eep_size(br, 0, level) {
                let c = sub_coding(
                    size,
                    Protection {
                        eep: true,
                        option: 0,
                        level,
                        uep_index: 0,
                    },
                )
                .unwrap();
                assert_eq!(c.bitrate, br);
            }
        }
    }
}

#[test]
fn viterbi_decodes_a_punctured_word() {
    let mut x = 12345u32;
    let bits: Vec<u8> = (0..768)
        .map(|_| {
            x = x.wrapping_mul(1_103_515_245).wrapping_add(12345);
            ((x >> 16) & 1) as u8
        })
        .collect();
    let mother = conv_encode(&bits);
    let kept = kept_positions(&fic_blocks(), mother.len()).unwrap();
    let mut soft = vec![0i8; mother.len()];
    for (i, &p) in kept.iter().enumerate() {
        let v = if mother[p as usize] == 1 { 40 } else { -40 };
        // a few errors
        soft[p as usize] = if i % 37 == 0 { -v } else { v };
    }
    let mut out = Vec::new();
    Viterbi::new().decode(&soft, 768, &mut out);
    assert_eq!(out, bits);
}

#[test]
fn scramble_is_the_prbs() {
    let mut b = vec![0u8; 16];
    scramble(&mut b);
    // EN 300 401 clause 10: the PRBS starts 0000 0111 1011 1110
    assert_eq!(&b[..16], &[0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0]);
}
