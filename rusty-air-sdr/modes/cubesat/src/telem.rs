// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Telemetry fields of a decoded frame: a plain ASCII text beacon, and the GOMX-1 beacon A (U482C, NORAD 39430) after the layout of
//! gr-satellites' python/telemetry/gomx_1.py (Daniel Estevez EA4GPZ, GPL-3.0-or-later).
//!
//! Port of `beaconText` and `parseGomx1` of `core/src/cubesat/cubesat_telem.cpp`.

/// The longest run of printable ASCII (tab, CR, LF too) of at least 12 characters, most of them letters, digits or spaces; else None.
pub fn beacon_text(d: &[u8]) -> Option<String> {
    let pr = |c: u8| (32..127).contains(&c) || c == b'\r' || c == b'\n' || c == b'\t';
    let (mut best_s, mut best_n, mut s) = (0, 0, 0);
    for i in 0..=d.len() {
        if i < d.len() && pr(d[i]) {
            continue;
        }
        if i - s > best_n {
            best_n = i - s;
            best_s = s;
        }
        s = i + 1;
    }
    if best_n < 12 {
        return None;
    }
    let run = &d[best_s..best_s + best_n];
    let alnum = run
        .iter()
        .filter(|c| c.is_ascii_alphanumeric() || **c == b' ')
        .count();
    (alnum * 10 >= best_n * 6).then(|| {
        run.iter()
            .map(|&c| {
                if c.is_ascii_whitespace() {
                    ' '
                } else {
                    c as char
                }
            })
            .collect()
    })
}

struct Bits<'a> {
    d: &'a [u8],
    pos: usize,
}

impl Bits<'_> {
    fn u(&mut self, n: usize) -> u32 {
        let v = rusty_air_sdr_common::bits::get_bits_msb(self.d, self.pos, n) as u32;
        self.pos += n;
        v
    }
    fn s16(&mut self) -> i32 {
        self.u(16) as u16 as i16 as i32
    }
}

/// GOMX-1 beacon A: the whole CSP packet (header, time, flags, OBC, COM, EPS). Fields (name, value with unit).
pub fn gomx1(d: &[u8]) -> Option<Vec<(String, String)>> {
    if d.len() < 9 + 18 + 22 + 63 + 40 + 9 + 55 {
        return None;
    }
    let mut b = Bits { d, pos: 32 };
    let mut o: Vec<(String, String)> = Vec::new();
    let mut put = |k: String, v: String| o.push((k, v));
    put("time_s".into(), b.u(32).to_string());
    put("flags".into(), b.u(8).to_string());
    put("obc_boot_count".into(), b.u(16).to_string());
    for i in 1..=2 {
        put(
            format!("obc_temp{i}"),
            format!("{:.2} degC", b.s16() as f64 / 4.0),
        );
    }
    for i in 1..=6 {
        put(
            format!("obc_panel_temp{i}"),
            format!("{:.2} degC", b.s16() as f64 / 4.0),
        );
    }
    for k in [
        "com_bytes_corrected",
        "com_rx_packets",
        "com_rx_errors",
        "com_tx_packets",
    ] {
        put(k.into(), b.u(16).to_string());
    }
    for i in 1..=2 {
        put(format!("com_temp{i}"), format!("{} degC", b.s16()));
    }
    put("com_rssi".into(), format!("{} dBm", b.s16()));
    put("com_rf_error".into(), format!("{} Hz", b.s16()));
    put(
        "com_battery".into(),
        format!("{:.2} V", b.u(16) as f64 / 100.0),
    );
    put("com_tx_current".into(), format!("{} mA", b.u(16)));
    put("com_boot_count".into(), b.u(16).to_string());
    for i in 1..=3 {
        put(
            format!("eps_boost_v{i}"),
            format!("{:.3} V", b.u(16) as f64 / 1000.0),
        );
    }
    put(
        "eps_battery_v".into(),
        format!("{:.3} V", b.u(16) as f64 / 1000.0),
    );
    for i in 1..=6 {
        put(format!("eps_out_current{i}"), format!("{} mA", b.u(16)));
    }
    for i in 1..=3 {
        put(format!("eps_in_current{i}"), format!("{} mA", b.u(16)));
    }
    put("eps_boost_current".into(), format!("{} mA", b.u(16)));
    put("eps_battery_current".into(), format!("{} mA", b.u(16)));
    for i in 1..=6 {
        put(format!("eps_temp{i}"), format!("{} degC", b.s16()));
    }
    Some(o)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn text_and_gomx1() {
        assert_eq!(
            beacon_text(b"\x01\x02TLM bat=7.92V ok\r\n\xff").as_deref(),
            Some("TLM bat=7.92V ok  ")
        );
        assert_eq!(beacon_text(b"\x01short\x02"), None);
        assert_eq!(beacon_text(b"!!!!!!!!!!!!!!!!!!!!"), None);
        let mut p = vec![0u8; 216];
        p[4..8].copy_from_slice(&1234u32.to_be_bytes());
        p[11..13].copy_from_slice(&(-160i16).to_be_bytes());
        let f = gomx1(&p).unwrap();
        assert_eq!(f[0], ("time_s".into(), "1234".into()));
        assert_eq!(f[3].1, "-40.00 degC");
        assert!(gomx1(&p[..100]).is_none());
    }
}
