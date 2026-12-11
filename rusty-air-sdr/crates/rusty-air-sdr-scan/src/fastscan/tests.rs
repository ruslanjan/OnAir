// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Known-answer tests of the pure parts of the scan.

use super::*;
use rusty_air_sdr_core::Complex32;

#[test]
fn ranges_parse_and_format() {
    let r = parse_ranges("390-600, 121.5; bad, 5-3, -1, ", 6.25);
    assert_eq!(r.len(), 2);
    assert_eq!(r[0], FreqRange::new(390e6, 600e6));
    assert!((r[1].lo_hz - 121.49375e6).abs() < 1e-3 && (r[1].hi_hz - 121.50625e6).abs() < 1e-3);
    assert_eq!(format_ranges(&r[..1]), "390-600");
    assert!(in_ranges(&r, 500e6) && !in_ranges(&r, 700e6));
    assert_eq!(span_of(&r).unwrap(), FreqRange::new(121.49375e6, 600e6));
    assert!(parse_ranges("é-5", 6.25).is_empty());
}

#[test]
fn profile_round_trip_and_presets() {
    let p = ScanProfile {
        name: "Mine".into(),
        bands: "390-600".into(),
        step_khz: 25.0,
        channel_khz: 12.5,
        ..ScanProfile::default()
    };
    assert_eq!(parse_profile(&serialize_profile(&p)).unwrap(), p);
    assert!(parse_profile("nothing").is_none());
    assert_eq!(parse_profile("step=0.01").unwrap().step_khz, 0.5);
    assert!(
        builtin_profiles()
            .iter()
            .any(|p| p.name.starts_with("Airband"))
    );
    let w = whole_span_profile(&radio_profile("rtlsdr"));
    assert_eq!(w.bands, "25-1700");
    assert_eq!(w.step_khz, 50.0);
    assert_eq!(
        whole_span(&profile_for_board("HackRF One", 0.0)).hi_hz,
        6000e6
    );
    let c = to_config(&p, true);
    assert_eq!(c.hits.grid_step_hz, 12500.0);
    assert_eq!(c.dwell_s, 0.0);
    assert_eq!(guess_mode(120e6), "am");
    assert_eq!(guess_mode(450e6), "fm");
}

#[test]
fn plan_covers_the_bands() {
    let mut r = radio_profile("rtlsdr");
    r.rate_hz = 2.4e6;
    let c = to_config(
        &ScanProfile {
            bands: "390-600".into(),
            exclusions: "400-420".into(),
            ..ScanProfile::default()
        },
        false,
    );
    let p = plan_fast(&c, &r);
    assert_eq!(p.fft_size, 256);
    assert_eq!(p.bins_per_hop, 192);
    assert!(p.averages > 10);
    assert_eq!(p.start_hz, 390e6);
    assert!(p.span().hi_hz >= 600e6 - p.bin_hz);
    // the steps join without gaps, except the excluded part
    for w in p.hops.windows(2) {
        assert!(w[1].first_bin >= w[0].first_bin + w[0].n_bins);
    }
    assert!(
        p.hops
            .iter()
            .all(|h| !(h.lo_hz >= 400e6 && h.hi_hz <= 420e6))
    );
    assert!(p.mask.iter().any(|&m| m));
    assert_eq!(p.order.len(), p.hops.len());
    assert!(p.pass_s > 0.0 && p.mhz_per_s > 0.0);
    assert!(ceiling_mhz_per_s(&r, 0.004) > p.mhz_per_s);
}

#[test]
fn candidates_and_tracker() {
    let mut db = vec![-90.0f32; 100];
    let fl = vec![-90.0f32; 100];
    db[20] = -60.0;
    db[21] = -70.0;
    db[50..56].fill(-75.0);
    let c = find_candidates(&db, &fl, 100e6, 1e3, 8.0, 4.0, 1, None);
    assert_eq!(c.len(), 2);
    assert!((c[0].freq_hz - 100.020e6).abs() < 200.0);
    // a flat run of 6 bins: about 6 kHz (less the window's own width)
    assert!((c[1].bw_hz - 6e3).abs() < 700.0, "{}", c[1].bw_hz);
    let mut mask = vec![false; 100];
    mask[20] = true;
    mask[21] = true;
    assert_eq!(
        find_candidates(&db, &fl, 100e6, 1e3, 8.0, 4.0, 1, Some(&mask)).len(),
        1
    );

    let mut t = HitTracker::new(HitParams {
        hang_s: 1.0,
        ..HitParams::default()
    });
    let mut ev = Vec::new();
    t.observe(10.0, 100e6, 100.1e6, &c, &mut ev);
    assert_eq!(ev.len(), 2);
    assert_eq!(t.active_count(), 2);
    t.observe(10.5, 100e6, 100.1e6, &c[..1], &mut ev);
    assert_eq!(t.active_count(), 2, "hang time");
    t.observe(12.0, 100e6, 100.1e6, &c[..1], &mut ev);
    assert_eq!(t.active_count(), 1);
    assert!(matches!(ev.last(), Some(HitEvent::End(_))));
    t.set_filters(Vec::new(), vec![c[1].freq_hz], Vec::new());
    t.observe(13.0, 100e6, 100.1e6, &c, &mut ev);
    assert!(
        !t.hits()
            .iter()
            .any(|h| h.active && (h.freq_hz - c[1].freq_hz).abs() < 10.0)
    );
    let id = t.hits()[0].id;
    t.remove(id);
    assert!(t.hits().iter().all(|h| h.id != id));
}

#[test]
fn classes_and_images() {
    assert_eq!(classify(450e6, 1000.0, 1.0), SigClass::Carrier);
    assert_eq!(class_hint(450e6, 12500.0, 1.0), "NFM");
    assert_eq!(class_hint(125e6, 12500.0, 0.3), "AM voice (keyed)");
    assert_eq!(class_hint(450e6, 20000.0, 1.0), "narrow digital / FM");
    assert_eq!(class_hint(450e6, 60000.0, 1.0), "digital");
    assert_eq!(class_hint(98e6, 200e3, 1.0), "WFM broadcast");
    assert!(is_image_of(99.5e6, -80.0, 100.5e6, -40.0, 100e6, 1e3, 18.0));
    assert!(!is_image_of(
        99.5e6, -50.0, 100.5e6, -40.0, 100e6, 1e3, 18.0
    ));
    let c = ChannelInfo {
        hint: "digital".into(),
        ..ChannelInfo::default()
    };
    assert_eq!(c.type_text(), "digital (unconfirmed)");
}

#[test]
fn core_puts_a_tone_on_the_grid() {
    let mut r = radio_profile("bandsim");
    r.rate_hz = 1.024e6;
    let c = to_config(
        &ScanProfile {
            bands: "100-102".into(),
            min_dur_s: 0.0,
            ..ScanProfile::default()
        },
        false,
    );
    let mut sc = FastScanner::new(&c, &r).unwrap();
    sc.begin_pass();
    let hops = sc.plan().hops.clone();
    let f = 100.9e6;
    let mut seed = 3u32;
    for (i, h) in hops.iter().enumerate() {
        let x: Vec<Complex32> = (0..sc.plan().samples_per_hop)
            .map(|n| {
                seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
                let nz = ((seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 0.004;
                let d = f - h.center_hz;
                let mut v = Complex32::new(nz, -nz * 0.7);
                if d.abs() < r.rate_hz / 2.0 {
                    let ph = std::f64::consts::TAU * d * n as f64 / r.rate_hz;
                    v += Complex32::from_polar(0.1, ph as f32);
                }
                v
            })
            .collect();
        sc.process_hop(i, &x, h.center_hz, 10.0 + i as f64);
    }
    let t = sc.traces();
    let b = (0..t.bins())
        .max_by(|&a, &b| t.max[a].total_cmp(&t.max[b]))
        .unwrap();
    assert!((t.freq_of(b) - f).abs() <= t.bin_hz);
    // -20 dBFS; the step shape correction and the bin edge take up to 6 dB
    assert!((t.max[b] + 20.0).abs() < 6.0, "{}", t.max[b]);
    let ch = sc.channels(false);
    assert_eq!(ch.len(), 1);
    assert!((ch[0].hit.freq_hz - f).abs() <= t.bin_hz);
}
