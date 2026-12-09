// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Information elements that say what an access point can do: HT / VHT / HE / EHT capabilities and operation, the 6 GHz operation
// information, the Reduced Neighbor Report, RSN key management, country, power constraint and mobility domain (IEEE 802.11-2020 9.4.2,
// 802.11ax-2021 9.4.2.248 - 249, 802.11be-2024 9.4.2.312 - 313). Bounds-checked: a truncated element is skipped. Port of wifi_elems.cpp.

use super::*;

pub(super) fn rate_x10(nsd: i32, bits: f64, tsym: f64) -> i32 {
    (nsd as f64 * bits * 10.0 / tsym).round() as i32
}

pub(super) fn nsd_ht_vht(w: i32) -> i32 {
    match w {
        160.. => 468,
        80.. => 234,
        40.. => 108,
        _ => 52,
    }
}

pub fn ht_rate_x10(w: i32, sgi: bool) -> i32 {
    rate_x10(
        if w >= 40 { 108 } else { 52 },
        5.0,
        if sgi { 3.6 } else { 4.0 },
    )
}

pub fn vht_rate_x10(w: i32, sgi: bool, mcs: i32) -> i32 {
    let b = if mcs >= 9 {
        8.0 * 5.0 / 6.0
    } else if mcs == 8 {
        6.0
    } else {
        5.0
    };
    rate_x10(nsd_ht_vht(w), b, if sgi { 3.6 } else { 4.0 })
}

pub fn he_rate_x10(w: i32, mcs: i32) -> i32 {
    let nsd = match w {
        160.. => 1960,
        80.. => 980,
        40.. => 468,
        _ => 234,
    };
    let b = if mcs >= 11 {
        10.0 * 5.0 / 6.0
    } else if mcs >= 9 {
        8.0 * 5.0 / 6.0
    } else {
        5.0
    };
    rate_x10(nsd, b, 13.6)
}

pub fn short_ssid(s: &str) -> u32 {
    crc32(s.as_bytes())
}

pub fn fmt_short_ssid(s: u32) -> String {
    format!("{s:08X}")
}

/// Primary, width, centre channel and the standard once all elements are in; band 0 / 1 / 2 or -1.
pub fn combine(e: &mut Elems, band: i32) {
    e.primary = if e.he6 && e.he6_primary != 0 {
        e.he6_primary
    } else if e.ht_op {
        e.ht_primary
    } else {
        0
    };
    let (mut w, mut c) = (20, 0);
    if e.ht_op && e.ht_op_wide && e.ht_sec_offset != 0 {
        w = 40;
    }
    if e.vht_op {
        match e.vht_op_width {
            1 => {
                w = if e.vht_c1 != 0 && (e.vht_c1 - e.vht_c0).abs() == 8 {
                    160
                } else {
                    80
                };
                c = e.vht_c0;
                if w == 160 {
                    c = if e.vht_c1 != 0 { e.vht_c1 } else { e.vht_c0 };
                }
            }
            2 => {
                w = 160;
                c = e.vht_c0;
            }
            3 => {
                w = 80;
                c = e.vht_c0;
            }
            _ => {}
        }
    }
    if e.he6 {
        w = e.he6_width;
        c = if w == 160 && e.he6_c1 != 0 {
            e.he6_c1
        } else {
            e.he6_c0
        };
    }
    if e.eht_op && e.eht_width != 0 {
        w = e.eht_width;
        c = if w >= 160 && e.eht_c1 != 0 {
            e.eht_c1
        } else {
            e.eht_c0
        };
    }
    e.width_mhz = w;
    e.centre_channel = c;
    let mut s: Vec<&str> = Vec::new();
    match band {
        1 => s.push("a"),
        0 => s.push("g"),
        _ => {}
    }
    if e.ht {
        s.push("n");
    }
    if e.vht && band != 0 {
        s.push("ac");
    }
    if e.he {
        s.push("ax");
    }
    if e.eht {
        s.push("be");
    }
    e.standard = s.join("/");
}

/// Plain words: "Wi-Fi 6 (HE) 2x2, up to 80 MHz wide, up to 1201 Mbit/s, TWT, BSS color 5".
pub fn caps_text(e: &Elems) -> String {
    let (mut max_w, mut ss, mut mbps10) = (20, 0, 0);
    let mut generation = "";
    if e.eht {
        generation = "Wi-Fi 7 (EHT)";
        max_w = max_w.max(e.width_mhz);
    } else if e.he {
        generation = "Wi-Fi 6 (HE)";
        let wb = e.he_width_bits;
        max_w = if wb & 0xC != 0 {
            160
        } else if wb & 2 != 0 {
            80
        } else if wb & 1 != 0 {
            40
        } else {
            20
        };
        ss = e.he_streams;
        mbps10 = ss * he_rate_x10(max_w, e.he_max_mcs);
    } else if e.vht {
        generation = "Wi-Fi 5 (VHT)";
        max_w = if e.vht_width_set != 0 { 160 } else { 80 };
        ss = e.vht_streams;
        mbps10 = ss * vht_rate_x10(max_w, true, e.vht_max_mcs);
    } else if e.ht {
        generation = "Wi-Fi 4 (HT)";
        max_w = if e.ht40 { 40 } else { 20 };
        ss = e.ht_streams;
        mbps10 = ss * ht_rate_x10(max_w, e.ht_sgi);
    }
    let mut s = generation.to_string();
    if ss != 0 {
        s += &format!(" {ss}x{ss}");
    }
    if !generation.is_empty() {
        s += &format!(", up to {max_w} MHz wide");
    }
    if mbps10 != 0 {
        s += &format!(", up to {} Mbit/s", mbps10 / 10);
    }
    if e.he && (e.he_twt_req || e.he_twt_resp) {
        s += ", TWT";
    }
    if e.bss_color >= 0 {
        s += &format!(
            ", BSS color {}{}",
            e.bss_color,
            if e.bss_color_disabled {
                " (disabled)"
            } else {
                ""
            }
        );
    }
    s
}
