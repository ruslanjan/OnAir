// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tracker: Modbus requests and responses.

use super::*;

impl Tracker {
    pub(super) fn add_modbus(&mut self, f: &Frame, m: &mut Message) {
        let b = &f.bytes;
        let l = b.len();
        let (a, fc) = (b[0] as i32, b[1] as i32);
        let t = f.time_sec;
        let slave = if a == 0 {
            "all (broadcast)".to_owned()
        } else {
            format!("slave {a}")
        };
        if !f.crc_ok {
            m.from = "?".into();
            m.to = slave;
            m.func = modbus_function_name(fc & 0x7F).into();
            m.summary = "CRC failed: not decoded".into();
            if a != 0 {
                self.device(Proto::Modbus, a, "slave", t).crc_bad += 1;
            }
            return;
        }
        let pend = self.mb_pending.get(&a).filter(|p| t - p.t < 5.0).cloned();
        let pfc = pend.as_ref().map(|p| p.fc);
        let fc_base = fc & 0x7F;
        let resp = if fc & 0x80 != 0 {
            true
        } else {
            match fc {
                1..=4 => l == b[2] as usize + 5 && (l != 8 || pfc == Some(fc)),
                5 | 6 | 8 | 22 => pend.as_ref().is_some_and(|p| p.fc == fc && &p.bytes == b),
                7 | 11 | 12 | 17 => l != 4,
                15 | 16 => l == 8,
                23 => {
                    !(l >= 13 && l == b[10] as usize + 13)
                        || (pfc == Some(23) && l == b[2] as usize + 5)
                }
                24 => l != 6,
                _ => pfc == Some(fc),
            }
        };
        m.func = if modbus_known_function(fc_base) {
            modbus_function_name(fc_base).into()
        } else {
            format!("function {fc_base} (not known)")
        };
        let pl = |table, idx| point_label(Proto::Modbus, table, idx);
        let table_of = match fc_base {
            1 => 0,
            2 => 1,
            4 => 3,
            _ => 4,
        };
        let body = |b: &[u8]| {
            if l > 4 {
                format!("data {}", hex(&b[2..l - 2], 32))
            } else {
                "no data".into()
            }
        };

        if !resp {
            m.dir = 1;
            m.from = "master".into();
            m.to = slave;
            self.device(Proto::Modbus, -1, "master", t);
            let mut pts: Vec<(i32, i32, String)> = Vec::new();
            let mut p = PendingMb {
                fc,
                t,
                bytes: b.clone(),
                ..Default::default()
            };
            match fc {
                1..=4 if l >= 8 => {
                    p.start = be16(&b[2..]);
                    p.qty = be16(&b[4..]);
                    m.summary = format!(
                        "{} {}{} from {}",
                        p.qty,
                        table_name(table_of),
                        if p.qty == 1 { "" } else { "s" },
                        pl(table_of, p.start)
                    );
                }
                5 if l >= 8 => {
                    let v = be16(&b[4..]);
                    m.summary = format!(
                        "{} = {}",
                        pl(0, be16(&b[2..])),
                        match v {
                            0xFF00 => "ON",
                            0 => "OFF",
                            _ => "invalid value",
                        }
                    );
                    pts.push((
                        0,
                        be16(&b[2..]),
                        if v == 0xFF00 {
                            "ON (written)"
                        } else {
                            "OFF (written)"
                        }
                        .into(),
                    ));
                }
                6 if l >= 8 => {
                    let (r, v) = (be16(&b[2..]), be16(&b[4..]));
                    m.summary = format!("{} = {v} (0x{v:04X})", pl(4, r));
                    pts.push((4, r, format!("{v} (0x{v:04X}, written)")));
                }
                8 if l >= 8 => {
                    m.summary = format!(
                        "sub-function {}, data 0x{:04X}",
                        be16(&b[2..]),
                        be16(&b[4..])
                    )
                }
                15 if l >= 9 => {
                    let (st, q) = (be16(&b[2..]), be16(&b[4..]));
                    let mut vs = String::new();
                    let mut i = 0;
                    while i < q && 7 + (i / 8) as usize + 2 < l {
                        let v = (b[7 + (i / 8) as usize] >> (i % 8)) & 1;
                        if i < 32 {
                            vs.push(if v == 1 { '1' } else { '0' });
                        }
                        pts.push((
                            0,
                            st + i,
                            if v == 1 {
                                "ON (written)"
                            } else {
                                "OFF (written)"
                            }
                            .into(),
                        ));
                        i += 1;
                    }
                    m.summary = format!(
                        "{q} coils from {}: {vs}{}",
                        pl(0, st),
                        if q > 32 { "..." } else { "" }
                    );
                }
                16 if l >= 9 => {
                    let (st, q) = (be16(&b[2..]), be16(&b[4..]));
                    let mut vs = Vec::new();
                    let mut i = 0;
                    while i < q && 7 + 2 * i as usize + 1 + 2 < l {
                        let v = be16(&b[7 + 2 * i as usize..]);
                        if i < 12 {
                            vs.push(v.to_string());
                        }
                        pts.push((4, st + i, format!("{v} (0x{v:04X}, written)")));
                        i += 1;
                    }
                    m.summary = format!(
                        "{q} registers from {}: {}{}",
                        pl(4, st),
                        vs.join(", "),
                        if q > 12 { ", ..." } else { "" }
                    );
                }
                22 if l >= 10 => {
                    m.summary = format!(
                        "{} AND 0x{:04X} OR 0x{:04X}",
                        pl(4, be16(&b[2..])),
                        be16(&b[4..]),
                        be16(&b[6..])
                    )
                }
                23 if l >= 13 => {
                    p.start = be16(&b[2..]);
                    p.qty = be16(&b[4..]);
                    let (ws, wq) = (be16(&b[6..]), be16(&b[8..]));
                    let mut i = 0;
                    while i < wq && 11 + 2 * i as usize + 1 + 2 < l {
                        pts.push((
                            4,
                            ws + i,
                            format!("{} (written)", be16(&b[11 + 2 * i as usize..])),
                        ));
                        i += 1;
                    }
                    m.summary = format!(
                        "read {} from {}, write {wq} from {}",
                        p.qty,
                        pl(4, p.start),
                        pl(4, ws)
                    );
                }
                24 if l >= 6 => m.summary = format!("FIFO at {}", pl(4, be16(&b[2..]))),
                _ => m.summary = body(b),
            }
            if a != 0 {
                let d = self.device(Proto::Modbus, a, "slave", t);
                d.polls += 1;
                d.last_poll_sec = t;
                if pend.is_some() {
                    d.unanswered += 1;
                }
                for (tb, i, v) in pts {
                    d.set_point(tb, i, v, t);
                }
                p.id = self.next_id;
                if self.mb_pending.len() < MAX_PENDING || self.mb_pending.contains_key(&a) {
                    self.mb_pending.insert(a, p);
                }
            }
            return;
        }

        // a response
        m.dir = 2;
        m.from = slave;
        m.to = "master".into();
        self.device(Proto::Modbus, -1, "master", t);
        let paired = pend.as_ref().filter(|p| p.fc == fc_base).cloned();
        let d = self.device(Proto::Modbus, a, "slave", t);
        d.replies += 1;
        if let Some(p) = &paired {
            m.pair = p.id;
            m.rtt_ms = (t - p.t) * 1000.0;
            d.rtt_sum_ms += m.rtt_ms;
            d.rtt_n += 1;
        }
        if fc & 0x80 != 0 {
            d.exceptions += 1;
            m.func = "exception".into();
            let c = b[2] as i32;
            m.summary = format!(
                "{} (code {c}) to {}",
                modbus_exception_name(c),
                modbus_function_name(fc_base)
            );
        } else {
            match fc {
                1 | 2 => {
                    let bc = b[2] as i32;
                    let q = paired.as_ref().map_or(bc * 8, |p| p.qty);
                    let mut vs = String::new();
                    let mut i = 0;
                    while i < q && i < bc * 8 && 3 + (i / 8) as usize + 2 < l {
                        let v = (b[3 + (i / 8) as usize] >> (i % 8)) & 1;
                        if i < 32 {
                            vs.push(if v == 1 { '1' } else { '0' });
                        }
                        if let Some(p) = &paired {
                            d.set_point(
                                table_of,
                                p.start + i,
                                if v == 1 { "ON" } else { "OFF" }.into(),
                                t,
                            );
                        }
                        i += 1;
                    }
                    m.summary = match &paired {
                        Some(p) => format!(
                            "{q} {}s from {}: {vs}{}",
                            table_name(table_of),
                            pl(table_of, p.start),
                            if q > 32 { "..." } else { "" }
                        ),
                        None => format!("{bc} bytes of bits (request not heard): {vs}"),
                    };
                }
                3 | 4 | 23 => {
                    let n = (b[2] / 2) as usize;
                    let mut vs = Vec::new();
                    for i in 0..n {
                        if 3 + 2 * i + 1 + 2 > l {
                            break;
                        }
                        let v = be16(&b[3 + 2 * i..]);
                        if i < 12 {
                            vs.push(v.to_string());
                        }
                        if let Some(p) = &paired {
                            d.set_point(
                                if fc == 23 { 4 } else { table_of },
                                p.start + i as i32,
                                format!("{v} (0x{v:04X})"),
                                t,
                            );
                        }
                    }
                    let more = if n > 12 { ", ..." } else { "" };
                    m.summary = if fc == 23 {
                        format!("{n} registers read: {}", vs.join(", "))
                    } else {
                        match &paired {
                            Some(p) => format!(
                                "{n} {}s from {}: {}{more}",
                                table_name(table_of),
                                pl(table_of, p.start),
                                vs.join(", ")
                            ),
                            None => format!(
                                "{n} registers (request not heard): {}{more}",
                                vs.join(", ")
                            ),
                        }
                    };
                }
                5 if l >= 8 => {
                    let on = be16(&b[4..]) == 0xFF00;
                    m.summary = format!(
                        "confirmed: {} = {}",
                        pl(0, be16(&b[2..])),
                        if on { "ON" } else { "OFF" }
                    );
                    d.set_point(0, be16(&b[2..]), if on { "ON" } else { "OFF" }.into(), t);
                }
                6 if l >= 8 => {
                    let v = be16(&b[4..]);
                    m.summary = format!("confirmed: {} = {v}", pl(4, be16(&b[2..])));
                    d.set_point(4, be16(&b[2..]), format!("{v} (0x{v:04X})"), t);
                }
                7 => m.summary = format!("exception status 0x{:02X}", b[2]),
                8 if l >= 8 => {
                    m.summary = format!(
                        "echo: sub-function {}, data 0x{:04X}",
                        be16(&b[2..]),
                        be16(&b[4..])
                    )
                }
                11 if l >= 8 => {
                    m.summary = format!("status 0x{:04X}, {} events", be16(&b[2..]), be16(&b[4..]))
                }
                12 => m.summary = format!("event log, {} bytes", b[2]),
                15 | 16 if l >= 8 => {
                    m.summary = format!(
                        "confirmed: {} {} from {}",
                        be16(&b[4..]),
                        if fc == 15 { "coils" } else { "registers" },
                        pl(if fc == 15 { 0 } else { 4 }, be16(&b[2..]))
                    )
                }
                17 if l >= 5 => {
                    m.summary = format!(
                        "server ID: {}",
                        hex(&b[3..3 + (b[2] as usize).min(l - 5)], 32)
                    )
                }
                22 if l >= 10 => {
                    m.summary = format!(
                        "confirmed: {} AND 0x{:04X} OR 0x{:04X}",
                        pl(4, be16(&b[2..])),
                        be16(&b[4..]),
                        be16(&b[6..])
                    )
                }
                24 => {
                    m.summary = format!("FIFO: {} values", if l >= 6 { be16(&b[4..]) } else { 0 })
                }
                _ => m.summary = body(b),
            }
        }
        if paired.is_some() {
            self.mb_pending.remove(&a);
        }
    }
}
