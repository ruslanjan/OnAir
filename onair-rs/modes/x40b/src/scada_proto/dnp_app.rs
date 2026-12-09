// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tracker: DNP3 application layer.

use super::*;

impl Tracker {
    pub(super) fn dnp_app(
        &mut self,
        a: &[u8],
        src: i32,
        dst: i32,
        from_master: bool,
        m: &mut Message,
    ) {
        let t = m.time_sec;
        if a.len() < 2 {
            m.func = "application fragment".into();
            m.summary = "too short to read".into();
            return;
        }
        let (ac, fc) = (a[0] as i32, a[1] as i32);
        let seq = ac & 0x0F;
        let (con, uns) = (ac & 0x20 != 0, ac & 0x10 != 0);
        let (master, outst) = if from_master { (src, dst) } else { (dst, src) };
        m.func = dnp_function_name(fc).into();
        let mut parts: Vec<String> = Vec::new();
        if matches!(fc, 32 | 33 | 131) {
            m.encrypted = true;
            self.counts.encrypted += 1;
            m.summary = "Secure Authentication message: shown raw, not decoded".into();
            return;
        }
        let resp = fc == 129 || fc == 130;
        let mut pos = 2;
        let has_od = !dnp_broadcast(outst);
        if has_od {
            self.device(Proto::Dnp3, outst, "outstation", t);
        }
        let mut pts: Vec<(i32, i32, String)> = Vec::new();
        if resp {
            if a.len() < 4 {
                m.summary = "response too short to read".into();
                return;
            }
            let iin = dnp_iin_text(a[2], a[3]);
            if has_od {
                self.device(Proto::Dnp3, outst, "outstation", t).last_iin = iin.clone();
            }
            if a[2] != 0 || a[3] != 0 {
                parts.push(format!("IIN: {iin}"));
            }
            pos = 4;
        }
        let data = resp || req_carries_data(fc);
        let mut class_poll = [false; 4];
        let mut n_obj = 0;
        while pos + 3 <= a.len() {
            let (g, v, q) = (a[pos] as i32, a[pos + 1] as i32, a[pos + 2] as i32);
            pos += 3;
            if g == 120 {
                m.encrypted = true;
                self.counts.encrypted += 1;
                parts.push("g120 Secure Authentication object: not decoded".into());
                break;
            }
            let (pre, rc) = ((q >> 4) & 7, q & 0x0F);
            let (mut start, mut stop, mut count): (i64, i64, i64) = (-1, -1, 0);
            let need = |k: usize| pos + k <= a.len();
            let mut ok = true;
            match rc {
                0 if need(2) => {
                    start = a[pos] as i64;
                    stop = a[pos + 1] as i64;
                    pos += 2;
                }
                1 if need(4) => {
                    start = le16(&a[pos..]) as i64;
                    stop = le16(&a[pos + 2..]) as i64;
                    pos += 4;
                }
                2 if need(8) => {
                    start = le32(&a[pos..]) as i64;
                    stop = le32(&a[pos + 4..]) as i64;
                    pos += 8;
                }
                6 => {}
                7 | 0xB if need(1) => {
                    count = a[pos] as i64;
                    pos += 1;
                }
                8 if need(2) => {
                    count = le16(&a[pos..]) as i64;
                    pos += 2;
                }
                9 if need(4) => {
                    count = le32(&a[pos..]) as i64;
                    pos += 4;
                }
                0..=2 | 7..=9 | 0xB => {
                    parts.push("object header cut short".into());
                    ok = false;
                }
                _ => {
                    parts.push(format!(
                        "g{g}v{v} qualifier 0x{q:02X} not known: the rest is not read"
                    ));
                    ok = false;
                }
            }
            if !ok {
                break;
            }
            if rc <= 2 {
                if stop < start {
                    parts.push(format!(
                        "g{g}v{v} range {start}-{stop} not valid: the rest is not read"
                    ));
                    break;
                }
                count = stop - start + 1;
            }
            n_obj += 1;
            let mut desc = format!("g{g}v{v}");
            if rc <= 2 {
                desc += &format!(" [{start}-{stop}]");
            } else if rc == 6 {
                desc += " all";
            } else {
                desc += &format!(" x{count}");
            }
            if g == 60 && (1..=4).contains(&v) {
                class_poll[(v - 1) as usize] = true;
                continue;
            }
            if !data || rc == 6 {
                parts.push(desc);
                continue;
            }
            let (sz, bits) = obj_size(g, v);
            let ov = obj_val(g, v);
            let psz = match pre {
                1 | 4 => 1,
                2 | 5 => 2,
                3 | 6 => 4,
                _ => 0,
            };
            if bits > 0 {
                if pre != 0 {
                    parts
                        .push(desc + ": packed objects with an index prefix: the rest is not read");
                    break;
                }
                let nb = ((count as usize).saturating_mul(bits)).div_ceil(8);
                if pos + nb > a.len() {
                    parts.push(desc + ": cut short");
                    break;
                }
                if has_od && matches!(g, 1 | 10 | 3) {
                    for i in 0..count {
                        let bit = (i as usize) * bits;
                        let val = (a[pos + bit / 8] >> (bit % 8)) & ((1 << bits) - 1);
                        let table = match g {
                            1 => 10,
                            10 => 11,
                            _ => 16,
                        };
                        const DBL: [&str; 4] = ["intermediate", "off", "on", "indeterminate"];
                        let s = if bits == 2 {
                            DBL[(val & 3) as usize]
                        } else if val != 0 {
                            "1"
                        } else {
                            "0"
                        };
                        pts.push((table, (start.max(0) + i) as i32, s.into()));
                    }
                }
                if g == 80 && fc == 2 {
                    desc += " (clear device restart)";
                }
                pos += nb;
                parts.push(desc);
                continue;
            }
            if sz.is_none() && pre < 4 {
                parts.push(desc + ": object size not known, the rest is not read");
                break;
            }
            let mut cut = false;
            let mut extra = String::new();
            for i in 0..count {
                let mut idx = if start >= 0 { start + i } else { i };
                if pos + psz > a.len() {
                    cut = true;
                    break;
                }
                match pre {
                    1 => idx = a[pos] as i64,
                    2 => idx = le16(&a[pos..]) as i64,
                    3 => idx = le32(&a[pos..]) as i64,
                    _ => {}
                }
                let osz = match pre {
                    4 => a[pos] as usize,
                    5 => le16(&a[pos..]) as usize,
                    6 => le32(&a[pos..]) as usize,
                    _ => sz.unwrap_or(0),
                };
                pos += psz;
                if pos.saturating_add(osz) > a.len() {
                    cut = true;
                    break;
                }
                let d = &a[pos..pos + osz];
                if g == 50 && (v == 1 || v == 3) && osz >= 6 {
                    let ms = le32(d) as i64 | (le16(&d[4..]) as i64) << 32;
                    extra = format!("time {}", utc_ms(ms));
                } else if g == 52 && osz >= 2 {
                    extra = format!("delay {} {}", le16(d), if v == 1 { "s" } else { "ms" });
                } else if ov.table >= 0 && has_od && osz > ov.flag {
                    let mut val = decode_val(&ov, d);
                    if !resp {
                        val += " (command)";
                    }
                    if !val.is_empty() && pts.len() < MAX_POINTS {
                        pts.push((ov.table, idx as i32, val));
                    }
                }
                pos += osz;
            }
            if !extra.is_empty() {
                desc += &format!(" {extra}");
            }
            parts.push(if cut { desc + ": cut short" } else { desc });
            if cut {
                break;
            }
        }
        if has_od {
            let od = self.device(Proto::Dnp3, outst, "outstation", t);
            for (tb, i, v) in pts {
                od.set_point(tb, i, v, t);
            }
        }
        let mut head = String::new();
        if fc == 1 && class_poll.iter().any(|&c| c) {
            if class_poll.iter().all(|&c| c) {
                head = "integrity poll (class 0 1 2 3)".into();
            } else {
                let cl: Vec<String> = (0..4)
                    .filter(|&k| class_poll[k])
                    .map(|k| k.to_string())
                    .collect();
                head = format!("class poll (class {})", cl.join(" "));
            }
        } else if matches!(fc, 20..=22) && class_poll[1..].iter().any(|&c| c) {
            head = "classes".into();
            for k in 1..4 {
                if class_poll[k] {
                    head += &format!(" {k}");
                }
            }
        } else if fc == 2 && parts.first().is_some_and(|p| p.starts_with("g50v")) {
            head = "time sync".into();
        } else if fc == 23 {
            head = "time sync: delay measurement".into();
        } else if fc == 24 {
            head = "time sync: record current time".into();
        }
        if resp && n_obj == 0 {
            parts.insert(0, "no objects".into());
        }
        let mut all: Vec<String> = Vec::new();
        if !head.is_empty() {
            all.push(head);
        }
        all.extend(parts);
        if con {
            all.push("confirm requested".into());
        }
        m.summary = if all.is_empty() {
            "no objects".into()
        } else {
            all.join("; ")
        };

        let pk = (master, outst);
        if fc == 0 {
            // application confirm of a response that asked for one
            m.dir = 1;
            if let Some(p) = self.dnp_app.get(&(pk, seq + 16)).copied()
                && t - p.t < 10.0
            {
                m.pair = p.id;
                m.rtt_ms = (t - p.t) * 1000.0;
                self.dnp_app.remove(&(pk, seq + 16));
            }
            return;
        }
        if !resp {
            m.dir = 1;
            let had = self.dnp_app.contains_key(&(pk, seq));
            if has_od {
                let od = self.device(Proto::Dnp3, outst, "outstation", t);
                od.polls += 1;
                od.last_poll_sec = t;
                if had {
                    od.unanswered += 1;
                }
            }
            if self.dnp_app.len() < MAX_PENDING || had {
                self.dnp_app.insert(
                    (pk, seq),
                    PendingDnp {
                        id: self.next_id,
                        t,
                    },
                );
            }
            return;
        }
        if fc == 130 || uns {
            m.dir = 3;
            if has_od {
                self.device(Proto::Dnp3, outst, "outstation", t).unsolicited += 1;
            }
        } else {
            m.dir = 2;
            let p = self
                .dnp_app
                .get(&(pk, seq))
                .copied()
                .filter(|p| t - p.t < 10.0);
            if let Some(p) = p {
                m.pair = p.id;
                m.rtt_ms = (t - p.t) * 1000.0;
                self.dnp_app.remove(&(pk, seq));
            }
            if has_od {
                let od = self.device(Proto::Dnp3, outst, "outstation", t);
                od.replies += 1;
                if p.is_some() {
                    od.rtt_sum_ms += m.rtt_ms;
                    od.rtt_n += 1;
                }
            }
        }
        if con && self.dnp_app.len() < MAX_PENDING {
            self.dnp_app.insert(
                (pk, seq + 16),
                PendingDnp {
                    id: self.next_id,
                    t,
                },
            );
        }
    }
}
