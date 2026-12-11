// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi networks: the generator's scenes through the receiver at stated SNRs, with carrier and clock offsets, block sizes and bad input
//! (after tests/wifi/test_wifi_rx.cpp and test_wifi_56.cpp).

use super::chan::{BAND5, BAND6, channel_mhz};
use super::proto::{ApSpec, OPEN, OWE, WPA2, WPA2_WPA3, WPA3, make_beacon};
use super::rx::{Ap, WifiReceiver};
use super::signal::*;
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

struct Opt {
    snr: f64,
    cfo: f64,
    ppm: f64,
    secs: f64,
    skip: usize,
    centre_mhz: f64,
    seed: u32,
    blk: usize,
}

impl Default for Opt {
    fn default() -> Self {
        Opt {
            snr: 30.,
            cfo: 0.,
            ppm: 0.,
            secs: 0.04,
            skip: 0,
            centre_mhz: 0.,
            seed: 1,
            blk: 65536,
        }
    }
}

fn run(frames: Vec<GenFrame>, o: &Opt) -> (WifiReceiver, Vec<String>) {
    let mut g = WifiGen::new(GenConfig {
        snr_db: o.snr,
        cfo_hz: o.cfo,
        clock_ppm: o.ppm,
        seed: o.seed,
        frames,
        ..Default::default()
    });
    let mut r = WifiReceiver::new();
    r.set_tuning(o.centre_mhz * 1e6, 0.);
    if o.skip > 0 {
        let mut junk = vec![Complex32::new(0., 0.); o.skip];
        g.generate(&mut junk);
    }
    let total = (o.secs * 20e6) as usize;
    let mut buf = vec![Complex32::new(0., 0.); total];
    g.generate(&mut buf);
    let mut out = RxOutput::default();
    for c in buf.chunks(o.blk) {
        r.process(c, &mut out);
    }
    let d = out.decodes.iter().map(|d| d.summary.clone()).collect();
    (r, d)
}

fn find<'a>(r: &'a WifiReceiver, bssid: &str) -> Option<&'a Ap> {
    r.aps.iter().find(|a| a.bssid == bssid)
}

fn check_24(r: &WifiReceiver, what: &str) {
    let home = find(r, "00:04:0E:12:34:56")
        .unwrap_or_else(|| panic!("{what}: no Home ({} APs)", r.aps.len()));
    assert!(
        home.ssid == "RustyAirSDR-Home"
            && home.security == WPA2
            && home.channel == 6
            && home.vendor == "AVM"
            && home.beacons >= 1,
        "{what}: {home:?}"
    );
    assert!(
        home.rates.starts_with("1 2 5.5 11"),
        "{what}: rates {}",
        home.rates
    );
    let cafe = find(r, "FC:EC:DA:AB:CD:EF").unwrap_or_else(|| panic!("{what}: no Cafe"));
    assert!(
        cafe.ssid == "RustyAirSDR-Cafe"
            && cafe.security == WPA2_WPA3
            && cafe.akms == "PSK, SAE"
            && cafe.pmf == 1,
        "{what}: {cafe:?}"
    );
    let hid = find(r, "02:11:22:33:44:55").unwrap_or_else(|| panic!("{what}: no hidden AP"));
    assert!(
        hid.hidden
            && hid.ssid.is_empty()
            && hid.security == OPEN
            && hid.vendor == "local"
            && hid.interval == 200,
        "{what}: {hid:?}"
    );
}

#[test]
fn dsss_clean_30_db() {
    let (r, d) = run(
        test_schedule(),
        &Opt {
            secs: 0.05,
            ..Default::default()
        },
    );
    check_24(&r, "clean");
    assert!(find(&r, "00:04:0E:12:34:56").is_some_and(|a| a.probe_resps >= 1));
    assert!(
        r.counts.per_type[2] >= 1 && r.counts.bad_fcs == 0,
        "data {} bad {}",
        r.counts.per_type[2],
        r.counts.bad_fcs
    );
    assert!(r.core.snr_avg > 20., "SNR {}", r.core.snr_avg);
    assert_eq!(r.clients.clients.len(), 1);
    assert!(
        d.iter()
            .any(|s| s.contains("beacon \"RustyAirSDR-Home\", ch 6, WPA2, 100 TU (AVM)")),
        "{d:?}"
    );
}

#[test]
fn dsss_offsets_12_db_and_clock() {
    for cfo in [50e3, -50e3] {
        let (r, _) = run(
            test_schedule(),
            &Opt {
                snr: 12.,
                cfo,
                secs: 0.08,
                seed: 5,
                ..Default::default()
            },
        );
        check_24(&r, &format!("{cfo} Hz, 12 dB"));
        assert!(
            (r.core.cfo_hz - cfo).abs() < 15e3,
            "offset {}",
            r.core.cfo_hz
        );
    }
    let (r, _) = run(
        test_schedule(),
        &Opt {
            snr: 20.,
            ppm: 25.,
            cfo: 20e3,
            secs: 0.08,
            ..Default::default()
        },
    );
    check_24(&r, "25 ppm, 20 dB");
}

#[test]
fn dsss_2_mbit_long_and_short_preamble() {
    let ap = ApSpec {
        bssid: [0x00, 0x04, 0x0E, 1, 2, 3],
        ssid: "Two".into(),
        ..Default::default()
    };
    let b = make_beacon(&ap, false, None);
    for phy in [PHY_DSSS2_LONG, PHY_DSSS2_SHORT] {
        let (r, d) = run(
            vec![GenFrame::new(b.clone(), phy, 0.002, 30e3, 1.0)],
            &Opt {
                snr: 18.,
                ppm: -20.,
                secs: 0.03,
                ..Default::default()
            },
        );
        let a = find(&r, "00:04:0E:01:02:03")
            .unwrap_or_else(|| panic!("phy {phy}: nothing ({:?})", r.core.dsss.stats));
        assert!(a.ssid == "Two" && a.beacons >= 4, "phy {phy}: {a:?}");
        assert_eq!(d.len() as u64, a.beacons);
    }
}

fn check_56(r: &WifiReceiver, band: i32, ch: i32, what: &str) {
    let amac = if band == BAND5 {
        "24:A4:3C:50:00:01"
    } else {
        "24:A4:3C:60:00:01"
    };
    let (a, b, c) = (
        find(r, amac),
        find(r, "00:04:0E:77:88:99"),
        find(r, "FC:EC:DA:12:34:56"),
    );
    let (Some(a), Some(b), Some(c)) = (a, b, c) else {
        panic!("{what}: APs {} (ofdm {:?})", r.aps.len(), r.core.ofdm.stats);
    };
    let w = if super::chan::block_centre_channel(band, ch, 80) != 0 {
        80
    } else {
        20
    };
    if band == BAND5 {
        assert!(
            a.ssid == "RustyAirSDR-5G"
                && a.channel == ch
                && a.heard_on == ch
                && a.width == w
                && a.standard == "a/n/ac/ax"
                && a.security == WPA2_WPA3,
            "{what}: {a:?}"
        );
        assert!(
            a.bss_color == 17
                && a.twt
                && a.country == "DE "
                && a.power_constraint == 3
                && a.mdid == 0x1234
                && a.akms.contains("SAE"),
            "{what}: {a:?}"
        );
        assert!(
            a.neighbors.contains("6 GHz ch 5")
                && a.neighbors.contains("co-located")
                && a.neighbors.contains("24:A4:3C:60:00:01"),
            "{}",
            a.neighbors
        );
        assert!(
            b.ssid == "RustyAirSDR-Old"
                && b.standard == "a/n"
                && b.width == 20
                && b.security == WPA2
                && b.vendor == "AVM",
            "{what}: {b:?}"
        );
        assert!(
            c.ssid == "RustyAirSDR-ac" && c.standard == "a/n/ac" && c.security == WPA2 && c.channel == ch,
            "{what}: {c:?}"
        );
        assert!(a.probe_resps >= 1 && !a.fils && !a.unsolicited);
    } else {
        assert!(
            a.ssid == "RustyAirSDR-6E"
                && a.channel == ch
                && a.width == w
                && a.standard == "ax/be"
                && a.security == WPA3
                && a.pmf == 2
                && a.he6_reg == 0
                && a.eht
                && a.akms == "SAE",
            "{what}: {a:?}"
        );
        assert!(
            a.fils && a.fils_frames >= 1 && a.unsolicited && a.bss_color == 17 && a.twt,
            "{what}: {a:?}"
        );
        assert!(
            b.ssid == "RustyAirSDR-6E-Open"
                && b.security == OWE
                && b.standard == "ax"
                && b.bss_color == 33
                && b.pmf == 2
                && b.akms == "OWE",
            "{what}: {b:?}"
        );
        assert!(
            c.hidden && c.ssid.is_empty() && c.security == WPA3,
            "{what}: {c:?}"
        );
    }
    assert_eq!(r.core.ofdm.stats.frames_bad, 0, "{what}");
}

#[test]
fn ofdm_scenes_5_and_6_ghz() {
    for (band, ch) in [
        (BAND5, 36),
        (BAND5, 149),
        (BAND5, 100),
        (BAND6, 37),
        (BAND6, 2),
        (BAND6, 229),
    ] {
        let o = Opt {
            snr: 28.,
            centre_mhz: channel_mhz(band, ch),
            ..Default::default()
        };
        let (r, _) = run(test_schedule56(band, ch), &o);
        check_56(&r, band, ch, &format!("band {band} ch {ch}"));
    }
}

#[test]
fn ofdm_impairments() {
    let imps = [
        (
            "+100 kHz 25 dB",
            Opt {
                cfo: 100e3,
                snr: 25.,
                ..Default::default()
            },
        ),
        (
            "-120 kHz 22 dB",
            Opt {
                cfo: -120e3,
                snr: 22.,
                ..Default::default()
            },
        ),
        (
            "14 dB",
            Opt {
                snr: 14.,
                seed: 3,
                secs: 0.08,
                ..Default::default()
            },
        ),
        (
            "40 ppm +20 kHz",
            Opt {
                ppm: 40.,
                cfo: 20e3,
                snr: 25.,
                ..Default::default()
            },
        ),
        (
            "mid-frame +60 kHz -30 ppm",
            Opt {
                skip: 7001,
                cfo: 60e3,
                ppm: -30.,
                snr: 25.,
                ..Default::default()
            },
        ),
    ];
    for (name, mut o) in imps {
        for (band, ch) in [(BAND5, 44), (BAND6, 21)] {
            o.centre_mhz = channel_mhz(band, ch);
            let (r, _) = run(test_schedule56(band, ch), &o);
            check_56(&r, band, ch, name);
        }
    }
}

#[test]
fn block_sizes_give_the_same_decodes() {
    let o = |blk| Opt {
        snr: 20.,
        cfo: 25e3,
        ppm: 10.,
        secs: 0.035,
        blk,
        ..Default::default()
    };
    let (_, a) = run(test_schedule(), &o(4096));
    assert!(a.len() >= 8, "{a:?}");
    for blk in [37, 1] {
        assert_eq!(run(test_schedule(), &o(blk)).1, a, "block {blk}");
    }
    let o = |blk| Opt {
        snr: 20.,
        cfo: -30e3,
        secs: 0.012,
        centre_mhz: 5955.,
        blk,
        ..Default::default()
    };
    let (_, a) = run(test_schedule56(BAND6, 1), &o(4096));
    assert!(a.len() >= 6, "{a:?}");
    for blk in [37, 1] {
        assert_eq!(run(test_schedule56(BAND6, 1), &o(blk)).1, a, "block {blk}");
    }
}

#[test]
fn noise_and_bad_input() {
    let (r, d) = run(
        Vec::new(),
        &Opt {
            snr: 0.,
            secs: 0.05,
            ..Default::default()
        },
    );
    assert!(d.is_empty() && r.aps.is_empty());
    let mut r = WifiReceiver::new();
    let mut out = RxOutput::default();
    r.process(&[], &mut out);
    let mut x = vec![Complex32::new(f32::NAN, 1.); 5000];
    x.extend(vec![Complex32::new(f32::INFINITY, f32::NEG_INFINITY); 5000]);
    x.extend(vec![Complex32::new(1e30, -1e30); 5000]);
    let mut s = 12345u32;
    x.extend((0..200_000).map(|_| {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        Complex32::new(
            (s & 0xFFFF) as f32 / 32768. - 1.,
            (s >> 16) as f32 / 32768. - 1.,
        )
    }));
    x.extend(vec![Complex32::new(0.5, 0.5); 50_000]);
    for c in x.chunks(3001) {
        r.process(c, &mut out);
    }
    assert!(out.decodes.is_empty());
    r.reset();
    r.set_tuning(f64::NAN, 0.);
    r.process(&x[..1000], &mut out);
}
