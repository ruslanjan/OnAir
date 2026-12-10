// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The rules of "confirmed channels only" (finding N9: a fast scan of
//! 130-960 MHz did not list the strongest carrier, a continuous 4800 Bd
//! control channel on 155.475 MHz).

use super::*;

const BIN: f64 = 9375.0;

fn hop(center: f64) -> Hop {
    Hop {
        center_hz: center,
        lo_hz: center - 1.0e6,
        hi_hz: center + 1.0e6,
        dc_bin: true,
        ..Hop::default()
    }
}

fn hit(id: u64, f: f64, bw: f64, t: f64) -> Hit {
    Hit {
        id,
        freq_hz: f,
        bw_hz: bw,
        peak_db: -40.0,
        last_seen: t,
        active: true,
        ..Hit::default()
    }
}

/// `sweeps` sweeps; in each the hit is looked at from both steps.
fn run(steps: &[f64], h: impl Fn(f64) -> Hit, sweeps: u64) -> ChannelInfo {
    let mut q = Qualifier::new(QualifyParams::default());
    let mut t = 0.0;
    let mut last = h(0.0);
    for s in 0..sweeps {
        for &c in steps {
            t += 0.1;
            last = h(t);
            q.look(&hop(c), BIN, s, t, &[last]);
        }
    }
    q.channels(&[last], false).remove(0)
}

#[test]
fn a_steady_modulated_carrier_is_not_a_spur() {
    let f = 155.475e6;
    // 4800 Bd 4FSK: about 8 kHz wide (less than one bin), steady level
    let c = run(&[f + 0.8e6], |t| hit(1, f, 8000.0, t), 30);
    assert!(c.looks >= 24);
    assert!(!c.spur, "{c:?}");
    assert!(c.reliable(), "{c:?}");
    // a pure line is a spur
    let c = run(&[f + 0.8e6], |t| hit(2, f, 300.0, t), 30);
    assert!(c.spur, "{c:?}");
}

#[test]
fn a_signal_on_the_dc_spot_of_one_step_only_is_real() {
    let f = 155.475e6;
    // the steps overlap: the carrier is on the centre of one step and away
    // from the centre of the next
    let c = run(&[f, f + 0.8e6], |t| hit(1, f, 8000.0, t), 3);
    assert!(!c.dc, "{c:?}");
    assert!(c.reliable(), "{c:?}");
    // seen only on the centre of a step: the DC spike
    let c = run(&[f], |t| hit(2, f, 300.0, t), 3);
    assert!(c.dc, "{c:?}");
}
