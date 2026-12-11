// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (XPA.java, XPA2.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! The generator: XPA and XPA2 tone sequences.

use super::*;

/// Tone numbers; a character equal to the one before is sent as the repeat tone.
pub fn xpa_tones(groups: &[String], two: bool) -> Vec<i32> {
    let (space, rep, end, hi, sync_hi) = if two {
        (0, 5, 3, 15, 4)
    } else {
        (4, 17, 5, 19, 15)
    };
    let mut t = Vec::new();
    for _ in 0..5 {
        t.extend([0, 0, hi, hi]);
    }
    for _ in 0..8 {
        t.extend([2, sync_hi]);
    }
    if !two {
        t.extend([16, 16]);
    }
    let (mut prev, mut prev_rep) = (0u8, false);
    let mut put = |t: &mut Vec<i32>, c: u8| {
        let tone = if c == b' ' {
            space
        } else {
            6 + (c - b'0') as i32
        };
        if c == prev && !prev_rep {
            t.push(rep);
            prev_rep = true;
        } else {
            t.push(tone);
            prev_rep = false;
        }
        prev = c;
    };
    for g in groups {
        for c in g.bytes() {
            put(&mut t, c);
        }
        put(&mut t, b' ');
    }
    t.extend([end, rep]);
    t
}

pub fn xpa_signal(groups: &[String], two: bool, baud: f64, fs: f64, p: &Path) -> Vec<C32> {
    let (base, sp) = if two { (978.0, 15.625) } else { (520.0, 40.0) };
    let seg: Vec<(f64, f64)> = xpa_tones(groups, two)
        .into_iter()
        .map(|k| (base + k as f64 * sp, 1.0 / baud))
        .collect();
    tone_seq(&seg, fs, p)
}

pub fn generator() -> Box<dyn Generator> {
    let x = xpa_signal(
        &random_groups(1, 30, false),
        false,
        20.0,
        RATE,
        &Path::at(300.0),
    );
    Box::new(LoopGen::new(ID, x, sigma_3k(12.0, RATE), 1))
}
pub fn generator2() -> Box<dyn Generator> {
    let x = xpa_signal(
        &random_groups(2, 12, false),
        true,
        7.8125,
        RATE,
        &Path::at(-200.0),
    );
    Box::new(LoopGen::new(ID2, x, sigma_3k(12.0, RATE), 1))
}
