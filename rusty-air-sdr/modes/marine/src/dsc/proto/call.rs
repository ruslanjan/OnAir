// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Digital Selective Calling (ITU-R M.493, operation M.541): 10-bit symbols, DX/RX time diversity, phasing, call
// parsing and builders. Port of core/src/marine/marine_dsc.cpp. The decoder works on bits (100 Bd FSK on MF/HF,
// 1200 Bd AFSK on VHF channel 70), so it is tested without the radio layer.

use super::*;

/// A parsed call.
#[derive(Debug, Clone, PartialEq)]
pub struct DscCall {
    pub format: i32,
    pub format_name: String,
    pub category: i32,
    pub category_name: String,
    pub from_mmsi: String,
    pub to: String,
    pub distress: bool,
    pub nature: i32,
    pub nature_name: String,
    pub pos: Option<(f64, f64)>,
    pub pos_text: String,
    pub time: Option<(i32, i32)>,
    pub telecmd1: i32,
    pub telecmd2: i32,
    pub telecmd_text: String,
    pub freq_rx: String,
    pub freq_tx: String,
    pub distress_mmsi: String,
    pub eos: i32,
    pub ecc_ok: bool,
    pub erasures: i32,
    pub vhf: bool,
    pub text: String,
    pub kind: String,
    pub from_country: String,
    pub to_country: String,
    pub distress_country: String,
    pub from_type: String,
    pub to_type: String,
    pub symbols: Vec<i32>,
    pub repaired: i32,
    pub recovered: bool,
}

impl Default for DscCall {
    fn default() -> Self {
        DscCall {
            format: -1,
            format_name: String::new(),
            category: -1,
            category_name: String::new(),
            from_mmsi: String::new(),
            to: String::new(),
            distress: false,
            nature: -1,
            nature_name: String::new(),
            pos: None,
            pos_text: String::new(),
            time: None,
            telecmd1: -1,
            telecmd2: -1,
            telecmd_text: String::new(),
            freq_rx: String::new(),
            freq_tx: String::new(),
            distress_mmsi: String::new(),
            eos: -1,
            ecc_ok: false,
            erasures: 0,
            vhf: false,
            text: String::new(),
            kind: String::new(),
            from_country: String::new(),
            to_country: String::new(),
            distress_country: String::new(),
            from_type: String::new(),
            to_type: String::new(),
            symbols: Vec::new(),
            repaired: 0,
            recovered: false,
        }
    }
}

/// What the call is, from the format specifier, category, first telecommand and the end of sequence (M.493 sections
/// 4 and 6, M.541).
pub fn call_kind(c: &DscCall) -> String {
    let ack = c.eos == 122;
    if c.format == 112 {
        return "Distress alert".into();
    }
    if c.category == 112 && c.telecmd1 == 110 {
        return if c.format == 116 {
            "Distress alert acknowledgement"
        } else {
            "Distress alert relay acknowledgement"
        }
        .into();
    }
    if c.category == 112 && c.telecmd1 == 112 {
        return match c.format {
            116 => "Distress alert relay (all ships)",
            102 => "Distress alert relay (area)",
            _ => "Distress alert relay",
        }
        .into();
    }
    let who = match c.format {
        116 => "All ships",
        102 => "Area",
        114 => "Group",
        120 | 123 => "Individual",
        _ => return c.format_name.clone(),
    };
    if c.telecmd1 == 118 {
        return if ack {
            "Test acknowledgement"
        } else {
            "Test call"
        }
        .into();
    }
    if c.telecmd1 == 121 {
        return "Position update".into();
    }
    if c.telecmd1 == 103 {
        return if ack {
            "Position reply"
        } else {
            "Position request (polling)"
        }
        .into();
    }
    if ack && c.pos.is_some() {
        return "Position reply".into();
    }
    if ack {
        return format!("{who} call acknowledgement");
    }
    match c.category {
        110 => format!("{who} urgency call"),
        108 => format!("{who} safety call"),
        _ => format!("{who} call"),
    }
}

/// Parse the merged information symbols of a call (-1 = unreadable). `b` as for the builders; eos = 117/122/127.
pub fn parse_call(b: &[i32], eos: i32, ecc_ok: bool, erasures: i32) -> DscCall {
    let mut c = DscCall {
        eos,
        ecc_ok,
        erasures,
        ..DscCall::default()
    };
    let get = |k: usize| b.get(k).copied().unwrap_or(-1);
    let mut i = 0usize;
    let take5 = |i: &mut usize| -> [i32; 5] {
        let s = [get(*i), get(*i + 1), get(*i + 2), get(*i + 3), get(*i + 4)];
        *i += 5;
        s
    };
    c.format = get(i);
    i += 1;
    c.format_name = format_name(c.format).into();
    let mut to_text = String::new();
    if c.format == 112 {
        c.distress = true;
        c.category = 112;
    } else {
        match c.format {
            116 => to_text = "all ships".into(),
            120 | 114 | 123 => to_text = mmsi_lenient(&take5(&mut i)),
            102 => {
                let s5 = take5(&mut i);
                if s5.iter().all(|v| (0..=99).contains(v)) {
                    let d: Vec<char> = s5
                        .iter()
                        .flat_map(|v| {
                            [
                                (b'0' + (v / 10) as u8) as char,
                                (b'0' + (v % 10) as u8) as char,
                            ]
                        })
                        .collect();
                    let q = d[0] as u8 - b'0';
                    // quadrant, latitude (2), longitude (3), latitude span (2), longitude span (2); NW corner
                    to_text = format!(
                        "area ref {}{}{} {}{}{}{}, {}{} deg x {}{} deg",
                        if q == 2 || q == 3 { 'S' } else { 'N' },
                        d[1],
                        d[2],
                        if q == 1 || q == 3 { 'W' } else { 'E' },
                        d[3],
                        d[4],
                        d[5],
                        d[6],
                        d[7],
                        d[8],
                        d[9]
                    );
                }
            }
            _ => {}
        }
        c.category = get(i);
        i += 1;
    }
    c.category_name = category_name(c.category).into();
    c.from_mmsi = mmsi_lenient(&take5(&mut i));
    let distress_block = |c: &mut DscCall, i: &mut usize| {
        c.nature = get(*i);
        *i += 1;
        c.nature_name = nature_name(c.nature).into();
        let p = take5(i);
        if let Some((la, lo, t)) = position_from_symbols(&p) {
            c.pos = Some((la, lo));
            c.pos_text = t;
        }
        c.time = time_from_symbols(get(*i), get(*i + 1));
        *i += 2;
        c.telecmd2 = get(*i); // the type of communication wanted afterwards
        *i += 1;
    };
    if c.format == 112 {
        distress_block(&mut c, &mut i);
        c.telecmd1 = -1;
        c.to = "all stations".into();
    } else {
        c.to = to_text;
        c.telecmd1 = get(i);
        i += 1;
        if c.category == 112 && (c.telecmd1 == 110 || c.telecmd1 == 112) {
            c.distress = true;
            c.distress_mmsi = mmsi_lenient(&take5(&mut i));
            distress_block(&mut c, &mut i);
        } else {
            c.telecmd2 = get(i);
            i += 1;
            let f: Vec<i32> = (0..6).map(|k| get(i + k)).collect();
            let left = b.len().saturating_sub(i);
            if left >= 6 && f[0] == 55 {
                if let Some((la, lo, t)) = position_from_symbols(&f[1..6]) {
                    c.pos = Some((la, lo));
                    c.pos_text = t;
                }
                if left >= 8 {
                    c.time = time_from_symbols(get(i + 6), get(i + 7));
                }
            } else if left >= 3 {
                c.freq_rx = frequency_text(&f[0..3]);
                if left >= 6 {
                    c.freq_tx = frequency_text(&f[3..6]);
                }
            }
        }
    }
    if c.format == 112 || c.category == 112 {
        c.distress = true;
    }
    {
        let mut t = String::new();
        if c.telecmd1 >= 0 {
            t = telecmd1_name(c.telecmd1).into();
        }
        if c.format == 112 || (c.distress && c.telecmd1 >= 0) {
            let n = telecmd1_name(c.telecmd2);
            if !n.is_empty() {
                if !t.is_empty() {
                    t.push_str("; ");
                }
                t.push_str("then ");
                t.push_str(n);
            }
        } else if c.telecmd2 >= 0 {
            let n = telecmd2_name(c.telecmd2);
            if !n.is_empty() && c.telecmd2 != 126 {
                if !t.is_empty() {
                    t.push_str("; ");
                }
                t.push_str(n);
            }
        }
        c.telecmd_text = t;
    }
    c.symbols = b.to_vec();
    let f = mmsi_info(&c.from_mmsi);
    c.from_country = f.country.into();
    c.from_type = f.kind.name().into();
    c.distress_country = mmsi_info(&c.distress_mmsi).country.into();
    if c.to.len() == 9 && c.to.chars().all(|ch| ch.is_ascii_digit() || ch == '~') {
        let t = mmsi_info(&c.to);
        c.to_country = t.country.into();
        c.to_type = t.kind.name().into();
    }
    c.kind = call_kind(&c);
    let pos = if c.pos.is_some() {
        format!(" at {}", c.pos_text)
    } else {
        String::new()
    };
    let tm = c
        .time
        .map(|(h, m)| format!(" {h:02}:{m:02} UTC"))
        .unwrap_or_default();
    c.text = format!(
        "{} from {} to {}{}{}{}{}",
        c.format_name,
        if c.from_mmsi.is_empty() {
            "?"
        } else {
            &c.from_mmsi
        },
        if c.to.is_empty() { "?" } else { &c.to },
        if c.nature >= 0 {
            format!(" - {}", c.nature_name)
        } else {
            String::new()
        },
        pos,
        tm,
        if c.ecc_ok { "" } else { " (check failed)" }
    );
    c
}
