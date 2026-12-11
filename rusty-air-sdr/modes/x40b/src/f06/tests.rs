// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (FSK2001000.java, F06a.java, CRC.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

use super::*;
use crate::common::testutil::*;
use rusty_air_sdr_core::RxOutput;

fn rows(o: &RxOutput) -> Vec<(String, String, String)> {
    o.decodes
        .iter()
        .map(|d| {
            let f = |k: &str| {
                d.fields
                    .iter()
                    .find(|x| x.0 == k)
                    .map(|x| x.1.clone())
                    .unwrap_or_default()
            };
            (f("kind"), f("id"), f("text"))
        })
        .collect()
}
fn kind_text(o: &RxOutput, k: &str) -> String {
    rows(o)
        .into_iter()
        .filter(|r| r.0 == k)
        .map(|r| r.2 + "\n")
        .collect()
}
/// Blocks decoded right, and blocks shown with CRC OK whose figures are wrong.
fn blocks_right(text: &[String], o: &RxOutput) -> (usize, usize) {
    let (mut ok, mut wrong) = (0, 0);
    for (k, id, t) in rows(o) {
        if k != "Block" || id.len() < 2 {
            continue;
        }
        let idx: usize = id[1..].parse().unwrap_or(0);
        if idx < 2 || idx >= text.len() {
            continue;
        }
        let crc = t.contains("CRC OK");
        let same = t.starts_with(&text[idx]);
        if crc && same {
            ok += 1;
        } else if crc && !text.iter().any(|x| !x.is_empty() && t.starts_with(x)) {
            wrong += 1;
        }
    }
    (ok, wrong)
}

#[test]
fn crc_check_value() {
    assert_eq!(crc16x25(b"123456789"), 0x906E);
}

#[test]
fn reads_blocks_all_cases() {
    let (b, text) = f06_message(5, 20);
    for (centre, p, rev) in [
        (1500.0, Path::at(0.0), false),
        (1500.0, Path::at(-44.0), false),
        (1100.0, Path::at(0.0), false),
        (2700.0, Path::at(0.0), false),
        (
            1500.0,
            Path {
                offset: 10.0,
                drift: -0.5,
                ppm: 500.0,
                ..Default::default()
            },
            false,
        ),
        (1500.0, Path::at(0.0), true),
        (
            -1500.0,
            Path {
                lower: true,
                offset: 5.0,
                ..Default::default()
            },
            false,
        ),
    ] {
        let mut x = f06_signal(&b, centre, RATE, &p, rev);
        add_noise(&mut x, sigma_3k(15.0, RATE), 3);
        let o = run(receiver().as_mut(), &x, 4096);
        let (ok, _) = blocks_right(&text, &o);
        assert!(ok >= 19, "{centre} {} {rev}: {ok}", p.offset);
        assert_eq!(rows(&o).iter().filter(|r| r.0 == "Header").count(), 2);
    }
    let o = run(
        receiver().as_mut(),
        &f06_signal(&b, 1500.0, RATE, &Path::default(), false),
        4096,
    );
    let h = kind_text(&o, "Header");
    assert!(
        h.contains("23 blocks, 1 message(s)") && h.contains("Message 1 at block #2"),
        "{h}"
    );
}

#[test]
fn one_bit_corrected() {
    let (mut b, text) = f06_message(5, 20);
    for k in [3usize, 8, 15] {
        b[k][60 + 7 * k] ^= 1;
    }
    let mut x = f06_signal(&b, 1500.0, RATE, &Path::default(), false);
    add_noise(&mut x, sigma_3k(25.0, RATE), 4);
    let o = run(receiver().as_mut(), &x, 4096);
    let fixed = rows(&o)
        .iter()
        .filter(|r| r.2.contains("one bit corrected"))
        .count();
    assert_eq!(blocks_right(&text, &o).0, 20);
    assert_eq!(fixed, 3);
}

#[test]
fn f06a_file_and_ascii() {
    let mut h = [0u8; 16];
    h[1] = (5 << 5) | 1;
    h[3] = 2 << 5;
    let fh = [
        0, 0, 0, 40, b'N', b'O', b'T', b'E', b'.', b'T', b'X', b'T', 0, 0, 0, 0,
    ];
    let c1 = [
        0xde, 0xad, 0xbe, 0xef, b'H', b'E', b'L', b'L', b'O', b' ', b'R', b'I', b'V', b'E', b'T',
        b'!',
    ];
    let c2 = [
        b'L', b'I', b'N', b'E', b' ', b'T', b'W', b'O', 13, 10, b'E', b'N', b'D', 0, 0, 0,
    ];
    let b = vec![
        f06_block(0, &h, 1),
        f06_block(1, &[0; 16], 2),
        f06_block(2, &fh, 3),
        f06_block(3, &c1, 4),
        f06_block(4, &c2, 5),
    ];
    let mut x = f06_signal(&b, 1500.0, RATE, &Path::at(9.0), false);
    add_noise(&mut x, sigma_3k(15.0, RATE), 6);
    let o = run(receiver().as_mut(), &x, 4096);
    let files = kind_text(&o, "File");
    let blocks = kind_text(&o, "Block");
    assert!(
        files.contains("file named NOTE.TXT, size 40 bytes | CRC OK"),
        "{files}"
    );
    assert!(files.contains("0xdeadbeef"), "{files}");
    assert!(
        blocks.contains("HELLO RIVET!") && blocks.contains("LINE TWO<CR><LF>END<EOF>"),
        "{blocks}"
    );
    assert!(
        status_text(&o).contains("F06a")
            || last_table(&o, "-facts").is_some_and(|t| t.rows.iter().any(|r| r[1] == "F06a file"))
    );

    let mut h = [0u8; 16];
    h[1] = 1;
    let a1 = [
        0x34, 0x36, b'A', b'B', b'C', b' ', b'1', b'2', b'3', b' ', b'X', b'Y', b'Z', b'.', b'.',
        b'.',
    ];
    let b = vec![
        f06_block(0, &h, 1),
        f06_block(1, &a1, 2),
        f06_block(2, b"PLAIN TEXT BLOCK", 3),
    ];
    let mut x = f06_signal(&b, 1500.0, RATE, &Path::default(), false);
    add_noise(&mut x, sigma_3k(15.0, RATE), 7);
    let s = kind_text(&run(receiver().as_mut(), &x, 4096), "Block");
    assert!(s.contains("PLAIN TEXT BLOCK | CRC OK"), "{s}");
}

#[test]
fn weak_signal() {
    // 90 % of the blocks at 8 dB in 3 kHz (dial +17 Hz, clock +200 ppm), no wrong block with CRC OK
    let (mut ok, mut wrong) = (0, 0);
    for seed in [1u64, 2] {
        let (b, text) = f06_message(500 + seed, 20);
        let mut x = f06_signal(
            &b,
            1500.0,
            RATE,
            &Path {
                offset: 17.0,
                ppm: 200.0,
                ..Default::default()
            },
            false,
        );
        add_noise(&mut x, sigma_3k(8.0, RATE), 90 + seed);
        let (k, w) = blocks_right(&text, &run(receiver().as_mut(), &x, 4096));
        ok += k;
        wrong += w;
    }
    assert!(ok >= 36, "{ok} / 40");
    assert_eq!(wrong, 0);
}

#[test]
fn no_false_rows_and_blocks() {
    for seed in [7u64, 8] {
        let mut z = vec![C32::default(); (RATE * 60.0) as usize];
        add_noise(&mut z, 1.0, seed);
        assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
    }
    let mut x = tone_seq(&[(1000.0, 30.0)], RATE, &Path::default());
    add_noise(&mut x, sigma_3k(0.0, RATE), 9);
    assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());
    let mut x = crate::f01::f01_signal(
        &random_groups(3, 60, false),
        1500.0,
        RATE,
        &Path::default(),
        false,
    );
    add_noise(&mut x, sigma_3k(15.0, RATE), 10);
    assert!(run(receiver().as_mut(), &x, 4096).decodes.is_empty());

    let mut g = generator();
    let x = gen_samples(g.as_mut(), (RATE * 12.0) as usize);
    let s = |o: &RxOutput| {
        o.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    let a = run(receiver().as_mut(), &x, 1);
    let b = run(receiver().as_mut(), &x, 37);
    let c = run(receiver().as_mut(), &x, 4096);
    assert!(!a.decodes.is_empty());
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
    robustness(receiver(), RATE);
}
