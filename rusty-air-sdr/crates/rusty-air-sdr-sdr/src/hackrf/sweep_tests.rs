// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::hackrf::tests::FakeHackRf;
use crate::usb::fake::{ChanStream, Log};

fn block(start_hz: u64, i: i8, q: i8) -> Vec<u8> {
    let mut b = vec![0u8; SWEEP_BLOCK_BYTES];
    b[0] = 0x7F;
    b[1] = 0x7F;
    b[2..10].copy_from_slice(&start_hz.to_le_bytes());
    for p in b[SWEEP_HEADER_BYTES..].chunks_exact_mut(2) {
        p[0] = i as u8;
        p[1] = q as u8;
    }
    b
}

#[test]
fn init_sweep_data_is_as_libhackrf_makes_it() {
    let c = SweepConfig::linear(100, 6000, gain_for_total(40, false));
    let d = init_sweep_data(&c);
    assert_eq!(d.len(), 13);
    assert_eq!(&d[..4], &15_000_000u32.to_le_bytes());
    assert_eq!(&d[4..8], &7_500_000u32.to_le_bytes());
    assert_eq!(d[8], 0);
    assert_eq!(&d[9..11], &100u16.to_le_bytes());
    assert_eq!(&d[11..13], &6000u16.to_le_bytes());
}

#[test]
fn the_parser_finds_blocks_across_calls_and_after_garbage() {
    let mut p = SweepParser::default();
    let mut got = Vec::new();
    let mut bytes = vec![1u8, 2, 3];
    bytes.extend(block(100_000_000, 64, -64));
    bytes.extend(block(115_000_000, 0, 32));
    let (a, b) = bytes.split_at(5000);
    for part in [a, b] {
        p.push(part, 7.5e6, &mut |f, s| got.push((f, s.len(), s[0])));
    }
    assert_eq!(p.skipped, 3);
    assert_eq!(got.len(), 2);
    assert_eq!(got[0].0, 107.5e6);
    assert_eq!(got[0].1, SWEEP_BLOCK_SAMPLES);
    assert_eq!(got[0].2, Complex32::new(0.5, -0.5));
    assert_eq!(got[1].0, 122.5e6);
}

#[test]
fn start_sends_the_sweep_requests_and_gives_blocks() {
    let log = Log::default();
    let ctl = Box::new(FakeHackRf {
        log: log.clone(),
        board: 2,
        refuse_gain: false,
    });
    let (tx, rx) = std::sync::mpsc::channel();
    let c = SweepConfig::linear(
        1,
        31,
        GainSetting {
            lna: 16,
            vga: 20,
            amp: false,
        },
    );
    let sw = HackRfSweep::start(ctl, Box::new(ChanStream(rx)), &c).unwrap();
    let mut two = block(1_000_000, 10, 10);
    two.extend(block(16_000_000, 10, 10));
    tx.send(two).unwrap();
    let a = sw.next(Duration::from_secs(2)).unwrap().unwrap();
    let b = sw.next(Duration::from_secs(2)).unwrap().unwrap();
    assert_eq!((a.0, b.0), (8.5e6, 23.5e6));
    {
        let l = lock(&log);
        let init: Vec<_> = l.iter().filter(|r| r.request == INIT_SWEEP).collect();
        assert_eq!(init.len(), 1);
        assert_eq!(
            (init[0].value, init[0].index),
            (SWEEP_BLOCK_BYTES as u16, 0)
        );
        assert!(
            l.iter()
                .any(|r| r.request == req::SET_TRANSCEIVER_MODE && r.value == MODE_RX_SWEEP)
        );
    }
    drop(tx);
    assert!(sw.next(Duration::from_secs(2)).is_err());
    drop(sw);
    let l = lock(&log);
    assert_eq!(
        l.last().map(|r| (r.request, r.value)),
        Some((req::SET_TRANSCEIVER_MODE, MODE_OFF))
    );
}

#[test]
fn bad_settings_are_refused() {
    let mut f = FakeHackRf {
        log: Log::default(),
        board: 2,
        refuse_gain: false,
    };
    let mut c = SweepConfig::linear(100, 50, gain_for_total(40, false));
    assert!(init_sweep(&mut f, &c).is_err());
    c.hi_mhz = 200;
    c.bytes_per_step = 1000;
    assert!(init_sweep(&mut f, &c).is_err());
}
