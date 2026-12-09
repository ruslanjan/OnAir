// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl<'a> Uper<'a> {
    pub(super) fn new(p: &'a [u8]) -> Self {
        Uper {
            p,
            pos: 0,
            bad: false,
        }
    }
    pub(super) fn get(&mut self, k: u32) -> u64 {
        let mut v = 0u64;
        for _ in 0..k {
            if self.pos >= self.p.len() * 8 {
                self.bad = true;
                return 0;
            }
            v = (v << 1) | ((self.p[self.pos / 8] >> (7 - self.pos % 8)) & 1) as u64;
            self.pos += 1;
        }
        v
    }
    pub(super) fn b(&mut self) -> bool {
        self.get(1) != 0
    }
    pub(super) fn skip(&mut self, k: u32) {
        if self.pos + k as usize > self.p.len() * 8 {
            self.bad = true;
            self.pos = self.p.len() * 8;
        } else {
            self.pos += k as usize;
        }
    }
    pub(super) fn have(&self, k: usize) -> bool {
        self.pos + k <= self.p.len() * 8
    }
}

/// ITS station type names.
pub fn station_type_name(t: i32) -> &'static str {
    const K: [&str; 16] = [
        "unknown",
        "pedestrian",
        "cyclist",
        "moped",
        "motorcycle",
        "car",
        "bus",
        "light truck",
        "heavy truck",
        "trailer",
        "special vehicle",
        "tram",
        "",
        "",
        "",
        "roadside unit",
    ];
    if (0..16).contains(&t) && !K[t as usize].is_empty() {
        K[t as usize]
    } else {
        "other"
    }
}

/// DescriptiveName, IA5String (1..63).
pub(super) fn desc_name(u: &mut Uper) {
    let l = u.get(6) as u32 + 1;
    u.skip(7 * l);
}

pub(super) fn spat(u: &mut Uper) -> String {
    const PH: [&str; 10] = [
        "unavailable",
        "dark",
        "stop then proceed",
        "stop",
        "pre-movement",
        "permissive",
        "protected",
        "permissive clearance",
        "protected clearance",
        "caution",
    ];
    if u.b() {
        return String::new(); // SPAT extension: layout unknown
    }
    let has_ts = u.b();
    let has_name = u.b();
    u.skip(1);
    if has_ts {
        u.skip(20);
    }
    if has_name {
        desc_name(u);
    }
    let count = u.get(5) + 1;
    if u.b() {
        return String::new();
    }
    let (o_name, o_moy, o_ts, o_lanes) = (u.b(), u.b(), u.b(), u.b());
    u.skip(2);
    if o_name {
        desc_name(u);
    }
    if u.b() {
        u.skip(16);
    }
    let id = u.get(16);
    u.skip(7);
    u.skip(16);
    if o_moy {
        u.skip(20);
    }
    if o_ts {
        u.skip(16);
    }
    if o_lanes {
        let l = u.get(4) as u32 + 1;
        u.skip(8 * l);
    }
    let groups = u.get(8) + 1;
    if u.bad {
        return String::new();
    }
    let mut s = format!("intersection {id}, {groups} groups");
    if count > 1 {
        s += &format!(" (+{} more)", count - 1);
    }
    for _ in 0..groups.min(3) {
        if u.b() {
            break;
        }
        let (on, om, or) = (u.b(), u.b(), u.b());
        if on {
            desc_name(u);
        }
        let sg = u.get(8);
        let ev = u.get(4) + 1;
        if u.b() {
            break;
        }
        let (o_timing, o_speeds, o_reg) = (u.b(), u.b(), u.b());
        let st = u.get(4) as usize;
        if u.bad || st > 9 {
            break;
        }
        s += &format!("; sg{sg} {}", PH[st]);
        if !o_timing {
            if o_speeds || o_reg || om || or {
                break;
            }
            continue;
        }
        let (o_start, o_max, o_likely, o_conf, o_next) = (u.b(), u.b(), u.b(), u.b(), u.b());
        if o_start {
            u.skip(16);
        }
        let mn = u.get(16);
        let mx = if o_max { u.get(16) } else { 36001 };
        if u.bad {
            break;
        }
        s += &format!(" min {:.1}s", (mn % 36001) as f64 * 0.1);
        if mx != 36001 {
            s += &format!(" max {:.1}s", (mx % 36001) as f64 * 0.1);
        }
        if o_likely {
            u.skip(16);
        }
        if o_conf {
            u.skip(4);
        }
        if o_next {
            u.skip(16);
        }
        if o_speeds || o_reg || om || or || ev > 1 {
            break; // the rest of this group is not decoded
        }
    }
    s
}

pub(super) fn map_data(u: &mut Uper, o: &mut ItsMsg) -> String {
    if u.b() {
        return String::new();
    }
    let (o_ts, o_lt, o_li, o_inter) = (u.b(), u.b(), u.b(), u.b());
    u.skip(4);
    if o_ts {
        u.skip(20);
    }
    u.skip(7);
    if o_lt {
        u.skip(3);
    }
    if o_li {
        u.skip(7);
    }
    if !o_inter {
        return "no intersections".into();
    }
    let count = u.get(5) + 1;
    if u.b() {
        return String::new();
    }
    let (o_name, o_width, o_limits) = (u.b(), u.b(), u.b());
    u.skip(2);
    if o_name {
        desc_name(u);
    }
    if u.b() {
        u.skip(16);
    }
    let id = u.get(16);
    u.skip(7);
    if u.b() {
        return String::new();
    }
    let (o_elev, o_pos_reg) = (u.b(), u.b());
    let la = u.get(31) as i64 - 900000000;
    let lo = u.get(32) as i64 - 1799999999;
    if o_elev {
        u.skip(16);
    }
    if u.bad {
        return String::new();
    }
    o.lat = la as f64 * 1e-7;
    o.lon = lo as f64 * 1e-7;
    o.has_pos = la != 900000001 && lo != 1800000001;
    let mut s = format!("intersection {id}");
    if count > 1 {
        s += &format!(" (+{} more)", count - 1);
    }
    if o_pos_reg {
        return s;
    }
    if o_width {
        u.skip(15);
    }
    if o_limits {
        let l = u.get(4) as u32 + 1;
        u.skip(17 * l);
    }
    let lanes = u.get(8) + 1;
    if !u.bad {
        s += &format!(", {lanes} lanes");
    }
    s
}

pub(super) fn ivi(u: &mut Uper) -> String {
    const KIND: [&str; 5] = [
        "general",
        "vehicle info",
        "road config",
        "traffic sign",
        "layout",
    ];
    const ST: [&str; 4] = ["new", "update", "cancel", "negation"];
    if u.b() {
        return String::new();
    }
    let o_cont = u.b();
    if u.b() {
        return String::new();
    }
    let (o_ts, o_from, o_to, o_conn) = (u.b(), u.b(), u.b(), u.b());
    let prov = u.get(18);
    let num = u.get(15);
    if o_ts {
        u.skip(42);
    }
    if o_from {
        u.skip(42);
    }
    if o_to {
        u.skip(42);
    }
    if o_conn {
        u.skip(3);
    }
    let status = u.get(2) as usize;
    if u.bad {
        return String::new();
    }
    let mut s = format!("IVI {num} {}, provider {}", ST[status], prov & 0xFF);
    if o_cont {
        let n = u.get(3) + 1;
        s += &format!(", {n} container{}", if n > 1 { "s" } else { "" });
        if !u.b() {
            let k = u.get(3) as usize;
            if !u.bad && k < 5 {
                s += &format!(", first {}", KIND[k]);
            }
        }
    }
    s
}

pub(super) fn cpm_vam(u: &mut Uper, kind: u64, o: &mut ItsMsg) -> String {
    u.skip(16);
    let present = if kind == 14 {
        if u.b() {
            return String::new();
        }
        let (st, se, po, fs) = (u.b(), u.b(), u.b(), u.b());
        if u.b() {
            return String::new();
        }
        u.skip(2);
        [
            (st, " station"),
            (se, " sensors"),
            (po, " objects"),
            (fs, " free-space"),
        ]
        .iter()
        .filter(|x| x.0)
        .map(|x| x.1)
        .collect::<String>()
    } else {
        if u.b() {
            return String::new();
        }
        let (lo, cl, co, mo) = (u.b(), u.b(), u.b(), u.b());
        if u.b() {
            return String::new();
        }
        [
            (lo, " low-freq"),
            (cl, " cluster"),
            (co, " cluster-op"),
            (mo, " prediction"),
        ]
        .iter()
        .filter(|x| x.0)
        .map(|x| x.1)
        .collect::<String>()
    };
    let st = u.get(8) as i32;
    let la = u.get(31) as i64 - 900000000;
    let lo = u.get(32) as i64 - 1800000000;
    if u.bad {
        return String::new();
    }
    o.lat = la as f64 * 1e-7;
    o.lon = lo as f64 * 1e-7;
    o.has_pos = la != 900000001 && lo != 1800000001;
    let mut s = format!("station type {}", station_type_name(st));
    if !present.is_empty() {
        s += &format!("; has{present}");
    }
    s
}
