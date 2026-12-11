// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meshtastic measurement payloads: Telemetry (device, environment, power, air quality, local statistics) and Paxcount.

use super::{Data, Decoded};
use crate::abi::{Node, S2048};
use crate::cfn::format_f;
use crate::pb::{Field, Reader};
use rusty_air_sdr_common::text::Buf;

/// The extra EnvironmentMetrics sensors (telemetry.proto fields 7 to 20) that the packet carries, each as a short label and value.
fn env_extras(p: &[u8], w: &mut Buf) {
    let mut r = Reader::new(p);
    while let Some(g) = r.next() {
        let x = f64::from(g.as_f32());
        match (g.num, g.wire) {
            (7, 0) => {
                w.str(", IAQ ");
                w.udec(g.value);
            }
            (8, 5) => {
                w.str(", distance ");
                w.fixed(format_f, 0, x);
                w.str(" mm");
            }
            (9, 5) => {
                w.str(", lux ");
                w.fixed(format_f, 1, x);
            }
            (10, 5) => {
                w.str(", white lux ");
                w.fixed(format_f, 1, x);
            }
            (12, 5) => {
                w.str(", UV lux ");
                w.fixed(format_f, 1, x);
            }
            (13, 0) => {
                w.str(", wind dir ");
                w.udec(g.value);
                w.str(" deg");
            }
            (14, 5) => {
                w.str(", wind ");
                w.fixed(format_f, 1, x);
                w.str(" m/s");
            }
            (15, 5) => {
                w.str(", weight ");
                w.fixed(format_f, 2, x);
                w.str(" kg");
            }
            (16, 5) => {
                w.str(", gust ");
                w.fixed(format_f, 1, x);
                w.str(" m/s");
            }
            (18, 5) => {
                w.str(", radiation ");
                w.fixed(format_f, 2, x);
                w.str(" uR/h");
            }
            (19, 5) => {
                w.str(", rain 1h ");
                w.fixed(format_f, 1, x);
                w.str(" mm");
            }
            (20, 5) => {
                w.str(", rain 24h ");
                w.fixed(format_f, 1, x);
                w.str(" mm");
            }
            _ => {}
        }
    }
}

/// Device metrics (telemetry.proto DeviceMetrics, `local` false) or local stats (LocalStats, `local` true) into the node update.
fn metrics(m: &Field, local: bool, u: &mut Node) {
    let mut r = Reader::new(m.data);
    while let Some(g) = r.next() {
        if local {
            match (g.num, g.wire) {
                (1, 0) => u.uptime_s = g.value as i64,
                (2, 5) => u.channel_util_pct = g.as_f32() as f64,
                (3, 5) => u.air_util_tx_pct = g.as_f32() as f64,
                _ => {}
            }
        } else {
            match (g.num, g.wire) {
                (1, 0) => u.battery_pct = if g.value > 100 { 101.0 } else { g.value as f64 }, // 101 = on external power, shown as "powered"
                (2, 5) => u.voltage = g.as_f32() as f64,
                (3, 5) => u.channel_util_pct = g.as_f32() as f64,
                (4, 5) => u.air_util_tx_pct = g.as_f32() as f64,
                (5, 0) => u.uptime_s = g.value as i64,
                _ => {}
            }
        }
    }
}

/// TELEMETRY_APP (telemetry.proto Telemetry): device metrics (2), environment metrics (3) or local stats (6); the last one present gives the detail line.
/// PAXCOUNTER_APP (paxcount.proto): people counted by Wi-Fi and BLE devices seen.
pub(super) fn paxcount(d: &Data, out: &mut Decoded) {
    let mut r = Reader::new(d.payload);
    let (mut wifi, mut ble, mut up) = (0u64, 0u64, 0u64);
    while let Some(f) = r.next() {
        match (f.num, f.wire) {
            (1, 0) => wifi = f.value,
            (2, 0) => ble = f.value,
            (3, 0) => up = f.value,
            _ => {}
        }
    }
    out.detail.write(|w| {
        w.str("paxcounter: wifi ");
        w.udec(wifi);
        w.str(", ble ");
        w.udec(ble);
        w.str(", uptime ");
        w.udec(up);
        w.str(" s");
    });
}

pub(super) fn telemetry(d: &Data, out: &mut Decoded) {
    let mut r = Reader::new(d.payload);
    let mut u = Node::default();
    let mut det = S2048::default();
    while let Some(f) = r.next() {
        if f.num == 2 && f.wire == 2 {
            metrics(&f, false, &mut u);
            let powered = u.battery_pct > 100.0; // the firmware reports 101 when external power is used
            det.write(|w| {
                if powered {
                    w.str("powered, ");
                    w.fixed(format_f, 2, u.voltage);
                    w.str(" V");
                } else if u.battery_pct >= 0.0 {
                    w.str("battery ");
                    w.idec(u.battery_pct as i32 as i64);
                    w.str(" %, ");
                    w.fixed(format_f, 2, u.voltage);
                    w.str(" V");
                } else {
                    w.str("device metrics");
                }
                w.str(", ch util ");
                w.fixed(format_f, 1, u.channel_util_pct);
                w.str(" %, air tx ");
                w.fixed(format_f, 1, u.air_util_tx_pct);
                w.str(" %");
            });
        } else if f.num == 4 && f.wire == 2 {
            // air quality (telemetry.proto, AirQualityMetrics)
            let mut mr = Reader::new(f.data);
            let (mut pm25, mut pm10, mut co2) = (None, None, None);
            while let Some(g) = mr.next() {
                match (g.num, g.wire) {
                    (2, 0) => pm25 = Some(g.value),
                    (3, 0) => pm10 = Some(g.value),
                    (13, 0) => co2 = Some(g.value),
                    _ => {}
                }
            }
            det.write(|w| {
                w.str("air quality");
                if let Some(v) = pm25 {
                    w.str(", PM2.5 ");
                    w.udec(v);
                }
                if let Some(v) = pm10 {
                    w.str(", PM10 ");
                    w.udec(v);
                }
                if let Some(v) = co2 {
                    w.str(", CO2 ");
                    w.udec(v);
                    w.str(" ppm");
                }
            });
        } else if f.num == 5 && f.wire == 2 {
            // power channels (PowerMetrics): voltage and current as fixed32 floats
            let mut mr = Reader::new(f.data);
            let mut v = [None::<f32>; 3];
            let mut i = [None::<f32>; 3];
            while let Some(g) = mr.next() {
                if g.wire == 5 && (1..=6).contains(&g.num) {
                    let idx = ((g.num - 1) / 2) as usize;
                    if (g.num - 1) % 2 == 0 {
                        v[idx] = Some(g.as_f32());
                    } else {
                        i[idx] = Some(g.as_f32());
                    }
                }
            }
            det.write(|w| {
                w.str("power");
                for k in 0..3 {
                    if let Some(vv) = v[k] {
                        w.str(", ch");
                        w.udec((k + 1) as u64);
                        w.str(" ");
                        w.fixed(format_f, 2, f64::from(vv));
                        w.str(" V");
                        if let Some(ii) = i[k] {
                            w.str(" ");
                            w.fixed(format_f, 1, f64::from(ii));
                            w.str(" mA");
                        }
                    }
                }
            });
        } else if f.num == 3 && f.wire == 2 {
            let mut mr = Reader::new(f.data);
            while let Some(g) = mr.next() {
                match (g.num, g.wire) {
                    (1, 5) => {
                        u.temp_c = g.as_f32() as f64;
                        u.has_env = 1;
                    }
                    (2, 5) => {
                        u.humidity = g.as_f32() as f64;
                        u.has_env = 1;
                    }
                    (3, 5) => {
                        u.pressure_hpa = g.as_f32() as f64;
                        u.has_env = 1;
                    }
                    _ => {}
                }
            }
            det.write(|w| {
                w.str("environment ");
                w.fixed(format_f, 1, u.temp_c);
                w.str(" C, ");
                w.fixed(format_f, 0, u.humidity);
                w.str(" %, ");
                w.fixed(format_f, 0, u.pressure_hpa);
                w.str(" hPa");
                env_extras(f.data, w);
            });
        } else if f.num == 6 && f.wire == 2 {
            metrics(&f, true, &mut u);
            det.write(|w| {
                w.str("local stats, uptime ");
                w.idec(u.uptime_s);
                w.str(" s");
            });
        }
    }
    if det.len == 0 {
        out.detail.set(b"telemetry");
    } else {
        out.detail = det;
    }
    out.node = Some(u);
}
