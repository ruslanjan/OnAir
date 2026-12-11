// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::util::Rng;

fn sample_id() -> DroneId {
    DroneId {
        seq: 1000,
        state: 8179,
        serial: "OnAirTestDrone01".into(),
        lat_raw: deg_to_raw(51.4468),
        lon_raw: deg_to_raw(7.2679),
        alt_raw: 4054,
        height_raw: 305,
        v_north: 29,
        v_east: 84,
        yaw: 127,
        gps_ms: 1_650_894_651_295,
        app_lat_raw: deg_to_raw(43.2682071),
        app_lon_raw: deg_to_raw(6.6401597),
        home_lat_raw: deg_to_raw(51.4468438),
        home_lon_raw: deg_to_raw(7.2679321),
        device_type: 60,
        ..DroneId::default()
    }
}

#[test]
fn crcs_and_packet() {
    assert_eq!(crc24a(b"123456789"), 0xCDE703);
    let f = pack_drone_id(&sample_id());
    assert_eq!(crc24a(&f), 0);
    let d = parse_drone_id(&f).unwrap();
    assert!(d.crc16_ok);
    assert_eq!(
        DroneId {
            crc16_ok: false,
            ..d.clone()
        },
        sample_id()
    );
    assert!((d.lat() - 51.4468).abs() < 1e-5);
}

#[test]
fn turbo_round_trip_with_noise() {
    let f = pack_drone_id(&sample_id());
    let bits = turbo_encode(&f);
    assert_eq!(bits.len(), BURST_BITS);
    let mut rng = Rng::new(3);
    // BPSK at Es/N0 = 0 dB: the code rate is about 1/5, so this decodes
    let llr: Vec<f32> = bits
        .iter()
        .map(|&b| {
            let y = (1.0 - 2.0 * f64::from(b)) + rng.gauss();
            (2.0 * y) as f32
        })
        .collect();
    assert_eq!(turbo_decode(&llr, 8).unwrap(), f);
}

#[test]
fn burst_loopback_with_offset() {
    let mut bits = turbo_encode(&pack_drone_id(&sample_id()));
    let scr = scrambler_bits(BURST_BITS, 0);
    for (b, s) in bits.iter_mut().zip(&scr) {
        *b ^= s;
    }
    for first in [true, false] {
        let b = build_burst(&bits, first);
        let mut x = vec![Complex32::default(); 500];
        x.extend(&b);
        x.extend(vec![Complex32::default(); 500]);
        crate::util::mix(&mut x, 37e3, FS, 0);
        Rng::new(1).add_noise(&mut x, 0.1);
        let r = receive_burst(&x);
        assert!(r.zc, "{r:?}");
        assert!((r.cfo_hz - 37e3).abs() < 500.0, "{}", r.cfo_hz);
        assert_eq!(r.id.unwrap().serial, "OnAirTestDrone01");
    }
}
