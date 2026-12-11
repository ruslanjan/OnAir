// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn pcr_pacing_follows_the_clock() {
    let mut g = TsGen::new(TsGenConfig::default());
    let data: Vec<u8> = g.packets_for(5.0).iter().flatten().copied().collect();
    let mut p = PcrPacer::new();
    let total: f64 = data.chunks(TS_PACKET * 50).map(|c| p.dur(c)).sum();
    assert!((total - 5.0).abs() < 0.3, "{total}");
}

#[test]
fn sniffing() {
    assert!(
        sniff(b"<html><body>", "text/html").is_err_and(|f| f.fatal && f.msg.contains("web page"))
    );
    assert!(sniff(b"<?xml version", "").is_err_and(|f| f.msg.contains("DASH")));
    let mut ts = vec![0u8; 400];
    ts[0] = 0x47;
    ts[188] = 0x47;
    assert!(sniff(&ts, "video/mp2t").is_ok());
    assert!(starts_m3u(b"\xEF\xBB\xBF\n#EXTM3U\n"));
}
