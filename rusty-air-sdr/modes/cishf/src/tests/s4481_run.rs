// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
pub(super) fn cis128_low_snr() {
    identified(
        Kind::C128,
        ofdm_burst(false, 0),
        5.0,
        20.0,
        C128_SNR,
        1.0,
        "CIS-128",
    );
}
pub(super) const C128_SNR: f64 = 7.0;

pub(super) fn c3000_burst() -> Vec<Complex32> {
    let o = GenOpts {
        symbols: 3000 * 6,
        ..Default::default()
    };
    g::gen_cis3000(&o)
}

#[test]
pub(super) fn cis3000_identified() {
    identified(
        Kind::C3000,
        c3000_burst(),
        -38.0,
        50.0,
        20.0,
        1.0,
        "CIS-3000",
    );
    // CIS-12 is not CIS-3000
    let r = cis_run(
        Kind::C3000,
        g::gen_cis12(&GenOpts::default(), None),
        0.0,
        0.0,
        20.0,
        1.0,
        4096,
    );
    assert!(r.decodes.is_empty(), "{:?}", r.decodes);
}

#[test]
pub(super) fn cis3000_low_snr() {
    identified(
        Kind::C3000,
        c3000_burst(),
        7.0,
        20.0,
        C3000_SNR,
        1.0,
        "CIS-3000",
    );
}
pub(super) const C3000_SNR: f64 = 15.0;

#[test]
pub(super) fn block_sizes_identifiers() {
    block_text(Kind::Cis36, cis36_burst(20.0), 1.0);
    block_text(Kind::Hdr, ofdm_burst(true, 0), 1.0);
    block_text(Kind::C3000, c3000_burst(), 0.5);
}

// ---------------------------------------------------------------- STANAG 4481 FSK

/// Per channel text (index 0 single, 1 .. 16) and the final channel list.
pub(super) fn s4481_run(
    burst: Vec<Complex32>,
    cfo: f64,
    ppm: f64,
    snr: f64,
    loops: f64,
) -> (Vec<String>, Vec<s4481::ChannelInfo>, i32) {
    let mut sg = S4481Gen::with(burst, cfo, ppm, Some(snr), 5);
    let n = (sg.period() as f64 * loops) as usize;
    let mut rx = S4481::new();
    let mut o = S4481Out::default();
    let mut text = vec![String::new(); 17];
    let mut buf = vec![Complex32::default(); 4096];
    let mut done = 0;
    let mut chans: Vec<s4481::ChannelInfo> = Vec::new();
    let mut mode = 0;
    while done < n {
        let k = 4096.min(n - done);
        sg.generate(&mut buf[..k]);
        rx.push(&buf[..k], &mut o);
        for (ch, t) in o.text.drain(..) {
            text[ch.clamp(0, 16) as usize].push_str(&t);
        }
        o.events.clear();
        done += k;
        // the channels while the signal is on
        if rx.mode != 0 {
            mode = rx.mode;
        }
        for c in rx.channels() {
            if let Some(o) = chans
                .iter_mut()
                .find(|o: &&mut s4481::ChannelInfo| o.n == c.n)
            {
                // the newest state that still has a measured speed
                if c.baud > 0.0 {
                    *o = c;
                }
            } else {
                chans.push(c);
            }
        }
    }
    (text, chans, mode)
}

pub(super) const FOX: &str = "THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG";

#[test]
pub(super) fn s4481_multi_channel() {
    let (text, chans, mode) = s4481_run(s4481::test_burst(), 0.0, 40.0, 20.0, 1.0);
    assert_eq!(mode, 2);
    assert!(text[3].contains(FOX), "{text:?}");
    assert!(text[11].contains(FOX), "{text:?}");
    let c7 = chans.iter().find(|c| c.n == 7).expect("channel 7");
    assert!(!c7.start_stop && c7.baud == 75.0, "{c7:?}");
    assert!(text[7].is_empty());
}

#[test]
pub(super) fn s4481_multi_low_snr() {
    let (text, _, _) = s4481_run(s4481::test_burst(), 0.0, 20.0, S4481_MULTI_SNR, 1.0);
    assert!(
        text[3].contains("BROWN FOX") && text[11].contains("BROWN FOX"),
        "{text:?}"
    );
}
pub(super) const S4481_MULTI_SNR: f64 = 2.0;

pub(super) fn single_burst(baud: f64) -> Vec<Complex32> {
    let c = GenCfg {
        baud,
        ..Default::default()
    };
    s4481::gen_stanag4481(
        &c,
        &[Content {
            n: 0,
            text: format!("RYRY {FOX} 0123456789"),
            sync_bits: 0,
            seed: 1,
        }],
        9.0,
    )
}

#[test]
pub(super) fn s4481_single_channel() {
    for (baud, cfo) in [(75.0, 20.0), (50.0, -35.0), (100.0, 0.0)] {
        let (text, chans, mode) = s4481_run(single_burst(baud), cfo, 50.0, 15.0, 1.0);
        assert_eq!(mode, 1, "{baud}");
        assert!(text[0].contains(FOX), "{baud}: {text:?}");
        let c0 = chans.iter().find(|c| c.n == 0).expect("single channel");
        assert_eq!(c0.baud, baud, "{c0:?}");
        assert!(c0.start_stop);
        assert!((c0.space_hz - c0.mark_hz - 850.0).abs() < 30.0, "{c0:?}");
    }
}

#[test]
pub(super) fn s4481_single_low_snr() {
    let (text, _, _) = s4481_run(single_burst(75.0), 10.0, 20.0, S4481_SINGLE_SNR, 1.0);
    assert!(text[0].contains("BROWN FOX"), "{text:?}");
}
pub(super) const S4481_SINGLE_SNR: f64 = 0.0;

#[test]
pub(super) fn s4481_block_sizes() {
    let run_blocks = |block: usize| {
        let mut sg = S4481Gen::with(single_burst(75.0), 5.0, 0.0, Some(20.0), 3);
        let n = sg.period();
        let mut rx = s4481::S4481Receiver::new();
        run(&mut sg, &mut rx, n, block)
    };
    let a = run_blocks(4096);
    let b = run_blocks(37);
    let c = run_blocks(1);
    assert!(a.text.contains(FOX));
    assert_eq!(a.text, b.text);
    assert_eq!(a.text, c.text);
    let s = |r: &Run| {
        r.decodes
            .iter()
            .map(|d| d.summary.clone())
            .collect::<Vec<_>>()
    };
    assert_eq!(s(&a), s(&b));
    assert_eq!(s(&a), s(&c));
}
