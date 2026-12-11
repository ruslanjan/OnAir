// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The channel lists of each service and region.

use super::*;

pub(super) fn cb_mhz(n: i32, cept: bool) -> f64 {
    const US: [f64; 40] = [
        26.965, 26.975, 26.985, 27.005, 27.015, 27.025, 27.035, 27.055, 27.065, 27.075, 27.085,
        27.105, 27.115, 27.125, 27.135, 27.155, 27.165, 27.175, 27.185, 27.205, 27.215, 27.225,
        27.255, 27.235, 27.245, 27.265, 27.275, 27.285, 27.295, 27.305, 27.315, 27.325, 27.335,
        27.345, 27.355, 27.365, 27.375, 27.385, 27.395, 27.405,
    ];
    if cept && (23..=25).contains(&n) {
        return 27.235 + 0.010 * (n - 23) as f64;
    }
    US[(n - 1).clamp(0, 39) as usize]
}

pub(super) fn build_au_uhf() -> Vec<Channel> {
    const F: [f64; 80] = [
        476.4250, 476.4500, 476.4750, 476.5000, 476.5250, 476.5500, 476.5750, 476.6000, 476.6250,
        476.6500, 476.6750, 476.7000, 476.7250, 476.7500, 476.7750, 476.8000, 476.8250, 476.8500,
        476.8750, 476.9000, 476.9250, 476.9500, 476.9750, 477.0000, 477.0250, 477.0500, 477.0750,
        477.1000, 477.1250, 477.1500, 477.1750, 477.2000, 477.2250, 477.2500, 477.2750, 477.3000,
        477.3250, 477.3500, 477.3750, 477.4000, 476.4375, 476.4625, 476.4875, 476.5125, 476.5375,
        476.5625, 476.5875, 476.6125, 476.6375, 476.6625, 476.6875, 476.7125, 476.7375, 476.7625,
        476.7875, 476.8125, 476.8375, 476.8625, 476.8875, 476.9125, 0.0, 0.0, 0.0, 477.0125,
        477.0375, 477.0625, 477.0875, 477.1125, 477.1375, 477.1625, 477.1875, 477.2125, 477.2375,
        477.2625, 477.2875, 477.3125, 477.3375, 477.3625, 477.3875, 477.4125,
    ];
    let mut v = Vec::new();
    for n in 1..=80i32 {
        let f = F[(n - 1) as usize];
        if f == 0.0 {
            continue;
        }
        let out = n <= 8 || (41..=48).contains(&n);
        let mut c = mk(
            n,
            &n.to_string(),
            f,
            Demod::Nfm,
            12500.0,
            &format!("Ch {n}"),
        );
        if out {
            c.tx_mhz = F[(n + 29) as usize];
            c.name += " repeater";
        }
        match n {
            5 | 35 => {
                c.emergency = true;
                c.name = format!("Ch {n} emergency");
            }
            11 => {
                c.calling = true;
                c.name = "Ch 11 calling".into();
            }
            22 | 23 => {
                c.bw_hz = 25000.0;
                c.name = format!("Ch {n} data");
            }
            _ => {}
        }
        v.push(c);
    }
    v
}

pub(super) fn build_cb(region: usize) -> Vec<Channel> {
    if region == 4 {
        return build_au_uhf();
    }
    let cept = region != 3;
    let mut v = Vec::new();
    for n in 1..=40 {
        let mut c = mk(
            n,
            &n.to_string(),
            cb_mhz(n, cept),
            Demod::Auto,
            10000.0,
            &format!("Channel {n}"),
        );
        if n == 9 {
            c.emergency = true;
            c.name = "9 Emergency".into();
        }
        if n == 19 {
            c.calling = true;
            c.name = "19 Truckers, road information".into();
        }
        v.push(c);
    }
    if region == 1 {
        for n in 41..=80 {
            v.push(mk(
                n,
                &n.to_string(),
                26.565 + 0.010 * (n - 41) as f64,
                Demod::Auto,
                10000.0,
                &format!("Channel {n}"),
            ));
        }
    }
    if region == 2 {
        for n in 1..=40 {
            v.push(mk(
                40 + n,
                &format!("U{n}"),
                27.60125 + 0.010 * (n - 1) as f64,
                Demod::Nfm,
                10000.0,
                &format!("27/81 channel {n}"),
            ));
        }
    }
    v
}

pub(super) fn build_frs() -> Vec<Channel> {
    let mut v = Vec::new();
    for n in 1..=22 {
        let mhz = if n <= 7 {
            462.5625 + 0.025 * (n - 1) as f64
        } else if n <= 14 {
            467.5625 + 0.025 * (n - 8) as f64
        } else {
            462.550 + 0.025 * (n - 15) as f64
        };
        let mut c = mk(
            n,
            &n.to_string(),
            mhz,
            Demod::Nfm,
            12500.0,
            &format!("Channel {n}"),
        );
        if n >= 15 {
            c.tx_mhz = 467.550 + 0.025 * (n - 15) as f64;
        }
        v.push(c);
    }
    v
}

pub(super) fn build_pmr() -> Vec<Channel> {
    (1..=16)
        .map(|n| {
            mk(
                n,
                &n.to_string(),
                446.00625 + 0.0125 * (n - 1) as f64,
                Demod::Nfm,
                12500.0,
                &format!("Channel {n}"),
            )
        })
        .collect()
}

pub(super) fn rpt(v: &mut Vec<Channel>, out_mhz: f64, shift: f64, label: &str, bw: f64) {
    let mut c = mk(0, label, out_mhz, Demod::Nfm, bw, label);
    c.tx_mhz = out_mhz + shift;
    v.push(c);
}

pub(super) fn calling(label: &str, mhz: f64, bw: f64, name: &str) -> Channel {
    let mut c = mk(0, label, mhz, Demod::Nfm, bw, name);
    c.calling = true;
    c
}

pub(super) fn build_ham(region: usize) -> Vec<Channel> {
    let mut v = Vec::new();
    match region {
        0 => {
            v.push(calling("V40", 145.500, 12500.0, "2 m calling 145.500"));
            for i in 0..16 {
                rpt(
                    &mut v,
                    145.600 + 0.0125 * i as f64,
                    -0.6,
                    &format!("RV{}", 48 + i),
                    12500.0,
                );
            }
            v.push(calling("U272", 433.500, 12500.0, "70 cm calling 433.500"));
            for i in 0..32 {
                let f = 438.650 + 0.025 * i as f64;
                rpt(&mut v, f, -7.6, &format!("{f:.4}"), 12500.0);
            }
        }
        1 => {
            v.push(calling(
                "146.520",
                146.520,
                15000.0,
                "2 m national calling 146.520",
            ));
            for i in 0..25 {
                let f = 146.610 + 0.015 * i as f64;
                rpt(&mut v, f, -0.6, &format!("{f:.3}"), 15000.0);
            }
            for i in 0..27 {
                let f = 147.000 + 0.015 * i as f64;
                rpt(&mut v, f, 0.6, &format!("{f:.3}"), 15000.0);
            }
            v.push(calling(
                "446.000",
                446.000,
                25000.0,
                "70 cm national calling 446.000",
            ));
            for i in 0..120 {
                let f = 442.000 + 0.025 * i as f64;
                rpt(&mut v, f, 5.0, &format!("{f:.3}"), 25000.0);
            }
        }
        _ => {
            v.push(calling("146.500", 146.500, 12500.0, "2 m calling 146.500"));
            for i in 0..15 {
                let f = 146.625 + 0.025 * i as f64;
                rpt(&mut v, f, -0.6, &format!("{f:.3}"), 12500.0);
            }
            v.push(calling(
                "438.500",
                438.500,
                25000.0,
                "70 cm calling 438.500",
            ));
            for i in 0..79 {
                let f = 438.025 + 0.025 * i as f64;
                rpt(&mut v, f, -5.0, &format!("{f:.3}"), 25000.0);
            }
        }
    }
    v.sort_by(|a, b| a.mhz.total_cmp(&b.mhz));
    for (i, c) in v.iter_mut().enumerate() {
        c.number = i as i32 + 1;
    }
    v
}

pub(super) fn hf(label: &str, khz: f64, name: &str, minutes: &[i32]) -> Channel {
    let mut c = mk(0, label, khz / 1000.0, Demod::Usb, 2700.0, name);
    c.minutes = minutes.to_vec();
    c
}

pub(super) fn build_hf() -> Vec<Channel> {
    let mut v = vec![
        hf("HFGCS 4724", 4724.0, "HFGCS 4724 kHz", &[]),
        hf("HFGCS 8992", 8992.0, "HFGCS 8992 kHz", &[]),
        hf("HFGCS 11175", 11175.0, "HFGCS 11175 kHz", &[]),
        hf("HFGCS 15016", 15016.0, "HFGCS 15016 kHz", &[]),
        hf(
            "MARS 13927",
            13927.0,
            "Military Auxiliary Radio System 13927 kHz",
            &[],
        ),
        hf("CFHF 11232", 11232.0, "Canadian Forces HF 11232 kHz", &[]),
    ];
    for k in [3413.0, 5505.0, 8957.0, 13264.0] {
        v.push(hf(
            &format!("Shannon {k}"),
            k,
            &format!("Shannon VOLMET {k} kHz"),
            &[],
        ));
    }
    for k in [5450.0, 11253.0] {
        v.push(hf(
            &format!("RAF {k}"),
            k,
            &format!("RAF Volmet (Military One) {k} kHz"),
            &[],
        ));
    }
    for k in [3485.0, 6604.0, 10051.0, 13270.0] {
        v.push(hf(
            &format!("Gander {k}"),
            k,
            &format!("Gander VOLMET {k} kHz"),
            &[20, 50],
        ));
        v.push(hf(
            &format!("New York {k}"),
            k,
            &format!("New York VOLMET {k} kHz"),
            &[0, 30],
        ));
    }
    v.sort_by(|a, b| a.mhz.total_cmp(&b.mhz).then(a.label.cmp(&b.label)));
    for (i, c) in v.iter_mut().enumerate() {
        c.number = i as i32 + 1;
    }
    v
}
