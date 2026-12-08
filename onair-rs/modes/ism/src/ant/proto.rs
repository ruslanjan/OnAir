// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! ANT / ANT+ air frames and device profile pages. Port of core/src/ant/ant_proto.cpp.

pub const FRAME_BYTES: usize = 17; // marker (2) + channel id (4) + length (1) + payload (8) + CRC (2)
pub const PAYLOAD: usize = 8;
pub const ANT_PLUS_MARKER: u16 = 0xA6C5;
/// The ANT+ channel (RF channel 57).
pub const CHANNEL_HZ: f64 = 2457e6;
/// Nominal GFSK deviation.
pub const DEV_HZ: f64 = 160e3;
/// The heart rate profile's message period (about 4.06 a second).
pub const HRM_PERIOD_SEC: f64 = 8070.0 / 32768.0;

pub const HEART_RATE: u8 = 120;
pub const BIKE_SPEED_CADENCE: u8 = 121;
pub const BIKE_CADENCE: u8 = 122;
pub const BIKE_SPEED: u8 = 123;
pub const STRIDE_SDM: u8 = 124;
pub const BIKE_POWER: u8 = 11;
pub const ENVIRONMENT: u8 = 25;

/// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF.
pub fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Frame {
    /// Network marker (0xA6C5: ANT+).
    pub marker: u16,
    pub device_number: u16,
    /// Bit 7: the pairing request bit; the type is the low 7 bits.
    pub device_type: u8,
    pub trans_type: u8,
    pub length: u8,
    pub payload: [u8; PAYLOAD],
    pub crc: u16,
    pub crc_ok: bool,
}

impl Frame {
    pub fn ant_plus(&self) -> bool {
        self.marker == ANT_PLUS_MARKER
    }
    pub fn typ(&self) -> u8 {
        self.device_type & 0x7F
    }
    pub fn pairing(&self) -> bool {
        self.device_type & 0x80 != 0
    }
}

/// Read the fields; returns false when the length byte is not 10 (the CRC result is in `crc_ok`).
pub fn parse_frame(b: &[u8; FRAME_BYTES]) -> (Frame, bool) {
    let mut payload = [0u8; PAYLOAD];
    payload.copy_from_slice(&b[7..15]);
    let crc = (b[15] as u16) << 8 | b[16] as u16;
    let f = Frame {
        marker: (b[0] as u16) << 8 | b[1] as u16,
        device_number: b[2] as u16 | (b[3] as u16) << 8,
        device_type: b[4],
        trans_type: b[5],
        length: b[6],
        payload,
        crc,
        crc_ok: crc16(&b[..15]) == crc,
    };
    (f, f.length == 0x0A)
}

pub fn build_frame(f: &Frame) -> [u8; FRAME_BYTES] {
    let mut o = [0u8; FRAME_BYTES];
    o[0] = (f.marker >> 8) as u8;
    o[1] = f.marker as u8;
    o[2] = f.device_number as u8;
    o[3] = (f.device_number >> 8) as u8;
    o[4] = f.device_type;
    o[5] = f.trans_type;
    o[6] = 0x0A;
    o[7..15].copy_from_slice(&f.payload);
    let c = crc16(&o[..15]);
    o[15] = (c >> 8) as u8;
    o[16] = c as u8;
    o
}

/// The air bits: a preamble that alternates into the first marker bit, then the frame, most significant bit first.
pub fn frame_bits(f: &Frame) -> Vec<u8> {
    let b = build_frame(f);
    let pre: u8 = if b[0] & 0x80 != 0 { 0xAA } else { 0x55 };
    let mut bits = Vec::with_capacity(8 + FRAME_BYTES * 8);
    for byte in std::iter::once(pre).chain(b.iter().copied()) {
        for k in (0..8).rev() {
            bits.push((byte >> k) & 1);
        }
    }
    bits
}

pub fn device_type_name(t: u8) -> &'static str {
    match t {
        HEART_RATE => "Heart rate monitor",
        BIKE_SPEED_CADENCE => "Bike speed and cadence",
        BIKE_CADENCE => "Bike cadence",
        BIKE_SPEED => "Bike speed",
        STRIDE_SDM => "Footpod (stride)",
        BIKE_POWER => "Bike power meter",
        17 => "Fitness equipment",
        15 => "Multi-sport speed and distance",
        119 => "Weight scale",
        16 => "Remote control",
        ENVIRONMENT => "Environment sensor",
        20 => "Light electric vehicle",
        18 => "Blood pressure monitor",
        19 => "Geocache",
        31 => "Muscle oxygen monitor",
        40 => "Bike radar",
        35 => "Bike lights",
        34 => "Shifting",
        _ => "ANT device",
    }
}

/// The ANT+ manufacturer ids that matter in practice, or "".
pub fn manufacturer_name(id: i32) -> &'static str {
    const NAMES: [&str; 128] = [
        "",
        "Garmin",
        "Garmin (FR405)",
        "Zephyr",
        "Dayton",
        "IDT",
        "SRM",
        "Quarq",
        "iBike",
        "Saris",
        "Spark HK",
        "Tanita",
        "Echowell",
        "Dynastream OEM",
        "Nautilus",
        "Dynastream",
        "Timex",
        "Metrigear",
        "Xelic",
        "Beurer",
        "Cardiosport",
        "A&D",
        "HMM",
        "Suunto",
        "Thita Elektronik",
        "G.Pulse",
        "Clean Mobile",
        "Pedal Brain",
        "Peaksware",
        "Saxonar",
        "Lemond Fitness",
        "Dexcom",
        "Wahoo Fitness",
        "Octane Fitness",
        "Archinoetics",
        "The Hurt Box",
        "Citizen Systems",
        "Magellan",
        "Osynce",
        "Holux",
        "Concept2",
        "",
        "One Giant Leap",
        "Ace Sensor",
        "Brim Brothers",
        "Xplova",
        "Perception Digital",
        "BF1 Systems",
        "Pioneer",
        "Spantec",
        "Metalogics",
        "4iiii",
        "Seiko Epson",
        "Seiko Epson OEM",
        "IFOR Powell",
        "Maxwell Guider",
        "StarTrac",
        "Breakaway",
        "Alatech",
        "MIO Technology",
        "Rotor",
        "Geonaute",
        "ID Bike",
        "Specialized",
        "Wtek",
        "Physical Enterprises",
        "North Pole Engineering",
        "BKool",
        "Cateye",
        "Stages Cycling",
        "Sigma Sport",
        "TomTom",
        "Peripedal",
        "Wattbike",
        "",
        "",
        "Moxy",
        "CicloSport",
        "Powerbahn",
        "Acorn Projects",
        "Lifebeam",
        "Bontrager",
        "Wellgo",
        "Scosche",
        "Magura",
        "Woodway",
        "Elite",
        "Nielsen-Kellerman",
        "DK City",
        "Tacx",
        "Direction Technology",
        "Magtonic",
        "1partcarbon",
        "Inside Ride",
        "Sound of Motion",
        "Stryd",
        "ICG",
        "DK City",
        "Giant",
        "Look",
        "Polar",
        "Ritchey",
        "Schwinn",
        "LiveRider",
        "Grantham",
        "Sigma Sport",
        "Favero",
        "Trainingpeaks",
        "Bryton",
        "SRAM",
        "Navman",
        "COBI",
        "Spivi",
        "Mio Magellan",
        "Mio Magellan",
        "Coros",
        "Shimano",
        "Mio Technology",
        "Zwift",
        "JetBlack",
        "Lezyne",
        "Saris",
        "iFit",
        "Johnson Health Tech",
        "Keiser",
        "Precor",
        "Sole Fitness",
        "Zwift",
    ];
    match id {
        255 => "development",
        0..=127 => NAMES[id as usize],
        _ => "",
    }
}

pub fn battery_status_name(s: i32) -> &'static str {
    match s {
        1 => "new",
        2 => "good",
        3 => "ok",
        4 => "low",
        5 => "critical",
        _ => "unknown",
    }
}

/// A decoded data page.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Reading {
    /// Data page number without the toggle bit (None: a profile without a page byte).
    pub page: Option<u8>,
    pub toggle: bool,
    pub page_name: String,
    pub text: String,
    pub heart_rate: Option<i32>,
    pub beat_count: Option<i32>,
    pub beat_time_sec: Option<f64>,
    pub rr_interval_sec: Option<f64>,
    pub cadence_event_time: Option<i32>,
    pub cadence_revs: Option<i32>,
    pub speed_event_time: Option<i32>,
    pub speed_revs: Option<i32>,
    pub inst_power_w: Option<i32>,
    pub inst_cadence_rpm: Option<i32>,
    pub accum_power_w: Option<i32>,
    pub power_events: Option<i32>,
    pub pedal_power_pct: Option<i32>,
    pub sdm_speed_ms: Option<f64>,
    pub sdm_distance_m: Option<f64>,
    pub stride_count: Option<i32>,
    pub sdm_cadence_spm: Option<i32>,
    pub temperature_c: Option<f64>,
    pub manufacturer: Option<i32>,
    pub serial: Option<i64>,
    pub hw_rev: Option<i32>,
    pub sw_rev: Option<i32>,
    pub model: Option<i32>,
    pub operating_time_sec: Option<f64>,
    pub battery_pct: Option<i32>,
    pub battery_status: Option<i32>,
    pub battery_v: Option<f64>,
}

fn u16le(p: &[u8]) -> i32 {
    p[0] as i32 | (p[1] as i32) << 8
}

fn mfr_text(id: i32) -> String {
    let m = manufacturer_name(id);
    if m.is_empty() {
        format!("manufacturer {id}")
    } else {
        m.to_string()
    }
}

fn battery(r: &mut Reading, p: &[u8]) {
    r.battery_pct = (p[1] != 0xFF).then_some(p[1] as i32);
    r.battery_v = (p[3] & 0x0F != 0x0F).then(|| (p[3] & 0x0F) as f64 + p[2] as f64 / 256.0);
    r.battery_status = Some(((p[3] >> 4) & 7) as i32);
}

/// The manufacturer, product and battery pages every profile shares (80, 81, 82).
fn common_page(r: &mut Reading, p: &[u8]) {
    match r.page {
        Some(80) => {
            r.page_name = "Manufacturer".into();
            r.hw_rev = Some(p[3] as i32);
            r.manufacturer = Some(u16le(&p[4..]));
            r.model = Some(u16le(&p[6..]));
            r.text = format!(
                "{}, model {}, hardware rev {}",
                mfr_text(u16le(&p[4..])),
                u16le(&p[6..]),
                p[3]
            );
        }
        Some(81) => {
            r.page_name = "Product".into();
            r.sw_rev = Some(p[3] as i32);
            let ser = u32::from_le_bytes([p[4], p[5], p[6], p[7]]);
            r.serial = Some((ser & 0x7FFF_FFFF) as i64);
            r.text = format!("software rev {}, serial {}", p[3], ser);
        }
        Some(82) => {
            r.page_name = "Battery".into();
            battery(r, p);
            let st = battery_status_name(r.battery_status.unwrap_or(0));
            r.text = match r.battery_v {
                Some(v) => format!("battery {st}, {v:.2} V"),
                None => format!("battery {st}"),
            };
        }
        _ => {}
    }
}

fn hex(p: &[u8]) -> String {
    p.iter()
        .map(|b| format!("{b:02X}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// The page of a device of type `typ`.
pub fn decode_payload(typ: u8, p: &[u8; PAYLOAD]) -> Reading {
    let mut r = Reading {
        page: Some(p[0] & 0x7F),
        toggle: p[0] & 0x80 != 0,
        ..Default::default()
    };
    let page = p[0] & 0x7F;
    match typ {
        HEART_RATE => {
            // every page carries the heart rate fields in bytes 4 - 7
            let bt = u16le(&p[4..]) as f64 / 1024.0;
            r.beat_time_sec = Some(bt);
            r.beat_count = Some(p[6] as i32);
            r.heart_rate = Some(p[7] as i32);
            let extra = match page {
                0 => {
                    r.page_name = "Heart rate".into();
                    String::new()
                }
                1 => {
                    r.page_name = "Operating time".into();
                    let t = (p[1] as u32 | (p[2] as u32) << 8 | (p[3] as u32) << 16) as f64 * 2.0;
                    r.operating_time_sec = Some(t);
                    format!(", on for {:.1} h", t / 3600.0)
                }
                2 => {
                    r.page_name = "Manufacturer".into();
                    r.manufacturer = Some(p[1] as i32);
                    r.serial = Some(u16le(&p[2..]) as i64);
                    format!(", {}, serial {}", mfr_text(p[1] as i32), u16le(&p[2..]))
                }
                3 => {
                    r.page_name = "Product".into();
                    r.hw_rev = Some(p[1] as i32);
                    r.sw_rev = Some(p[2] as i32);
                    r.model = Some(p[3] as i32);
                    format!(", hw {} sw {} model {}", p[1], p[2], p[3])
                }
                4 => {
                    r.page_name = "Previous beat".into();
                    let prev = u16le(&p[2..]) as f64 / 1024.0;
                    let mut rr = bt - prev;
                    if rr < 0.0 {
                        rr += 64.0;
                    }
                    r.rr_interval_sec = Some(rr);
                    format!(", R-R {:.0} ms", rr * 1000.0)
                }
                5 => {
                    r.page_name = "Swim interval".into();
                    format!(", interval average {} bpm, max {} bpm", p[1], p[2])
                }
                6 => {
                    r.page_name = "Capabilities".into();
                    format!(", features 0x{:02X} enabled 0x{:02X}", p[2], p[3])
                }
                7 => {
                    r.page_name = "Battery".into();
                    battery(&mut r, p);
                    let st = battery_status_name(r.battery_status.unwrap_or(0));
                    match r.battery_pct {
                        Some(b) => format!(", battery {b}% ({st})"),
                        None => format!(", battery {st}"),
                    }
                }
                _ => String::new(),
            };
            r.text = if p[7] > 0 {
                format!("{} bpm, beat {} at {:.3} s{}", p[7], p[6], bt, extra)
            } else {
                format!(
                    "no heart rate (sensor not on the skin?), beat {}{}",
                    p[6], extra
                )
            };
        }
        BIKE_SPEED_CADENCE => {
            // this profile has no page byte: all 8 bytes are counters
            r.page = None;
            r.toggle = false;
            r.page_name = "Speed and cadence".into();
            r.cadence_event_time = Some(u16le(&p[0..]));
            r.cadence_revs = Some(u16le(&p[2..]));
            r.speed_event_time = Some(u16le(&p[4..]));
            r.speed_revs = Some(u16le(&p[6..]));
            r.text = format!(
                "cadence {} revs at {:.3} s, wheel {} revs at {:.3} s",
                u16le(&p[2..]),
                u16le(&p[0..]) as f64 / 1024.0,
                u16le(&p[6..]),
                u16le(&p[4..]) as f64 / 1024.0
            );
        }
        BIKE_CADENCE | BIKE_SPEED => {
            let cad = typ == BIKE_CADENCE;
            r.page_name = if cad { "Cadence" } else { "Speed" }.into();
            let (t, n) = (u16le(&p[4..]), u16le(&p[6..]));
            if cad {
                r.cadence_event_time = Some(t);
                r.cadence_revs = Some(n);
            } else {
                r.speed_event_time = Some(t);
                r.speed_revs = Some(n);
            }
            let extra = match page {
                1 => {
                    let ot = (p[1] as u32 | (p[2] as u32) << 8 | (p[3] as u32) << 16) as f64 * 2.0;
                    r.operating_time_sec = Some(ot);
                    format!(", on for {:.1} h", ot / 3600.0)
                }
                2 => {
                    r.manufacturer = Some(p[1] as i32);
                    r.serial = Some(u16le(&p[2..]) as i64);
                    format!(", {} serial {}", mfr_text(p[1] as i32), u16le(&p[2..]))
                }
                3 => {
                    r.hw_rev = Some(p[1] as i32);
                    r.sw_rev = Some(p[2] as i32);
                    r.model = Some(p[3] as i32);
                    format!(", hw {} sw {} model {}", p[1], p[2], p[3])
                }
                _ => String::new(),
            };
            r.text = format!("{} revs at {:.3} s{}", n, t as f64 / 1024.0, extra);
        }
        BIKE_POWER => match page {
            0x10 => {
                r.page_name = "Power".into();
                r.power_events = Some(p[1] as i32);
                r.pedal_power_pct = (p[2] != 0xFF).then_some((p[2] & 0x7F) as i32);
                r.inst_cadence_rpm = (p[3] != 0xFF).then_some(p[3] as i32);
                r.accum_power_w = Some(u16le(&p[4..]));
                r.inst_power_w = Some(u16le(&p[6..]));
                let mut t = format!("{} W", u16le(&p[6..]));
                if let Some(c) = r.inst_cadence_rpm {
                    t += &format!(", {c} rpm");
                }
                if let Some(b) = r.pedal_power_pct {
                    t += &format!(
                        ", {b}% {}",
                        if p[2] & 0x80 != 0 { "right" } else { "pedal" }
                    );
                }
                r.text = t;
            }
            0x11 | 0x12 => {
                r.page_name = if page == 0x12 {
                    "Crank torque"
                } else {
                    "Wheel torque"
                }
                .into();
                r.inst_cadence_rpm = (p[3] != 0xFF).then_some(p[3] as i32);
                r.text = format!(
                    "{} torque page, {} rpm",
                    if page == 0x12 { "crank" } else { "wheel" },
                    r.inst_cadence_rpm.unwrap_or(-1)
                );
            }
            0x01 => {
                r.page_name = "Calibration".into();
                r.text = format!("calibration id 0x{:02X}", p[1]);
            }
            0x02 => {
                r.page_name = "Get/set parameters".into();
                r.text = "parameters page".into();
            }
            _ => common_page(&mut r, p),
        },
        STRIDE_SDM => match page {
            1 => {
                r.page_name = "Speed and distance".into();
                let d = p[3] as f64 + (p[4] >> 4) as f64 / 16.0;
                let v = (p[4] & 0x0F) as f64 + p[5] as f64 / 256.0;
                r.sdm_distance_m = Some(d);
                r.sdm_speed_ms = Some(v);
                r.stride_count = Some(p[6] as i32);
                r.text = format!(
                    "{v:.2} m/s ({:.1} km/h), distance {d:.2} m, strides {}",
                    v * 3.6,
                    p[6]
                );
            }
            2 => {
                r.page_name = "Cadence".into();
                let v = (p[4] & 0x0F) as f64 + p[5] as f64 / 256.0;
                r.sdm_cadence_spm = Some(p[3] as i32);
                r.sdm_speed_ms = Some(v);
                r.text = format!("{} strides a minute, {v:.2} m/s", p[3]);
            }
            _ => common_page(&mut r, p),
        },
        ENVIRONMENT => {
            if page == 1 {
                r.page_name = "Temperature".into();
                let cur = i16::from_le_bytes([p[6], p[7]]) as f64 / 100.0;
                r.temperature_c = Some(cur);
                let lo = p[3] as i32 | ((p[4] & 0x0F) as i32) << 8;
                let hi = (p[4] >> 4) as i32 | (p[5] as i32) << 4;
                let s12 = |v: i32| (if v & 0x800 != 0 { v - 0x1000 } else { v }) as f64 / 10.0;
                r.text = format!("{cur:.2} C (24 h low {:.1}, high {:.1})", s12(lo), s12(hi));
            } else {
                common_page(&mut r, p);
            }
        }
        _ => {
            common_page(&mut r, p);
            if r.text.is_empty() {
                r.text = format!("page {}: {}", page, hex(&p[1..]));
            }
        }
    }
    if r.page_name.is_empty() {
        r.page_name = format!("Page {page}");
    }
    r
}
