// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MAC PDUs and control messages, the table of talkgroups.

use super::*;

impl P25p2Rx {
    pub(super) fn control_msg(&mut self, op: u8, a: u64) {
        let f = |s: u32, w: u64| ((a >> s) & w) as u32;
        match op {
            MSG_GRP_V_GRANT => self.grant(
                f(24, 0xFFFF),
                f(0, 0xFFFFFF),
                f(40, 0xFFFF),
                true,
                f(56, 0xFF),
            ),
            MSG_UU_V_GRANT => self.grant(f(24, 0xFFFFFF), f(0, 0xFFFFFF), f(48, 0xFFFF), false, 0),
            MSG_GRP_V_GRANT_UPD => {
                let (g1, g2) = (f(32, 0xFFFF), f(0, 0xFFFF));
                self.touch_tg(i64::from(g1), -1, false);
                if g2 != g1 {
                    self.touch_tg(i64::from(g2), -1, false);
                }
            }
            MSG_IDEN_UP | MSG_IDEN_UP_VU => {
                let id = f(60, 15) as usize;
                let vu = op == MSG_IDEN_UP_VU;
                let spacing = f64::from(f(32, 0x3FF)) * 125.0;
                let tx = if vu {
                    let t = f(42, 0x3FFF);
                    (if (t >> 13) & 1 == 1 { 1.0 } else { -1.0 }) * f64::from(t & 0x1FFF) * spacing
                } else {
                    let t = f(42, 0x1FF);
                    (if (t >> 8) & 1 == 1 { 1.0 } else { -1.0 }) * f64::from(t & 0xFF) * 250_000.0
                };
                let r = Iden {
                    valid: true,
                    base_hz: (a & 0xFFFF_FFFF) as f64 * 5.0,
                    spacing_hz: spacing,
                    tx_off_hz: tx,
                };
                let o = self.idens[id];
                self.idens[id] = r;
                if !o.valid || o.base_hz != r.base_hz || o.spacing_hz != r.spacing_hz {
                    let d = Decode::new(
                        ID,
                        format!(
                            "P25 Phase 2 {} {id}: base {:.5} MHz, spacing {:.2} kHz, transmit offset {:+.3} MHz",
                            mac_msg_name(op),
                            r.base_hz / 1e6,
                            r.spacing_hz / 1e3,
                            r.tx_off_hz / 1e6
                        ),
                    )
                    .field("type", "iden_up")
                    .field("id", id)
                    .field("base_hz", format!("{:.0}", r.base_hz))
                    .field("spacing_hz", format!("{:.0}", r.spacing_hz));
                    self.emit(d);
                }
            }
            MSG_NET_STS => {
                let (wacn, sys, ch) = (f(36, 0xFFFFF), f(24, 0xFFF), f(8, 0xFFFF));
                if self.site != Some((wacn, sys)) {
                    self.site = Some((wacn, sys));
                    let d = Decode::new(
                        ID,
                        format!("P25 Phase 2 NET_STS_BCST WACN {wacn:05X} system {sys:03X}, control channel {}-{}", ch >> 12, ch & 0xFFF),
                    )
                    .field("type", "network")
                    .field("wacn", format!("{wacn:05X}"))
                    .field("system", format!("{sys:03X}"))
                    .field("freq_hz", format!("{:.0}", self.freq_of(ch)));
                    self.emit(d);
                }
            }
            MSG_RFSS_STS | MSG_ADJ_STS => {
                let (sys, rf, st, ch) = (f(40, 0xFFF), f(32, 0xFF), f(24, 0xFF), f(8, 0xFFFF));
                let adj = op == MSG_ADJ_STS;
                let k = (sys, rf, st);
                let news = if adj {
                    !self.adjacent.contains(&k) && self.adjacent.len() < 64 && {
                        self.adjacent.push(k);
                        true
                    }
                } else {
                    self.rfss != Some(k) && {
                        self.rfss = Some(k);
                        true
                    }
                };
                if news {
                    let d = Decode::new(
                        ID,
                        format!(
                            "P25 Phase 2 {} system {sys:03X}, RFSS {rf}, site {st} on channel {}-{}",
                            mac_msg_name(op),
                            ch >> 12,
                            ch & 0xFFF
                        ),
                    )
                    .field("type", if adj { "adjacent_site" } else { "site" })
                    .field("system", format!("{sys:03X}"))
                    .field("rfss", rf)
                    .field("site", st)
                    .field("freq_hz", format!("{:.0}", self.freq_of(ch)));
                    self.emit(d);
                }
            }
            _ => {}
        }
    }

    pub(super) fn mac_pdu(&mut self, ci: usize, m: &[u8]) {
        let len = m.len();
        match header_op(m[0]) {
            MAC_PTT if len >= PTT_LEN => {
                let alg = i32::from(m[PTT_ALG_OFF]);
                let key = be16(&m[PTT_KEY_OFF..]) as i32;
                let src = i64::from(be24(&m[PTT_SRC_OFF..]));
                let grp = i64::from(be16(&m[PTT_GRP_OFF..]));
                let c = &mut self.calls[ci];
                if c.active && !c.late && c.src == src && c.dst == grp {
                    self.last_act[ci] = self.now();
                } else if c.active && c.late {
                    c.src = src;
                    c.dst = grp;
                    c.group = true;
                    c.late = false;
                    self.last_act[ci] = self.now();
                } else {
                    self.start_call(ci, src, grp, true, Some(alg), -1, false);
                }
                self.keyed(ci, alg, key);
            }
            MAC_END_PTT if len >= PTT_LEN => {
                self.color = Some(be16(&m[END_COLOR_OFF..]) & 0xFFF);
                self.end_call(ci, "MAC_END_PTT");
            }
            MAC_IDLE => self.end_call(ci, "MAC_IDLE"),
            MAC_SIGNAL | MAC_ACTIVE | MAC_HANGTIME => {
                let mut pos = 1;
                while pos < len {
                    let op = m[pos];
                    let ml = mac_msg_len_at(&m[pos..]);
                    if op == MSG_NULL || ml == 0 || pos + ml > len {
                        break;
                    }
                    let p = &m[pos..pos + ml];
                    match op {
                        0x08 | 0x11 | 0x12 => {
                            let t = mac_raw_text(op, &p[1..]);
                            if self.raw_seen.len() < 256 && self.raw_seen.insert(t.clone()) {
                                let d = Decode::new(ID, format!("P25 Phase 2 {t}"))
                                    .field("type", "mac_raw");
                                self.emit(d);
                            }
                        }
                        MSG_GRP_V_USER if ml >= 7 => self.user_msg(
                            ci,
                            i32::from(p[1]),
                            i64::from(be16(&p[2..])),
                            i64::from(be24(&p[4..])),
                            true,
                        ),
                        MSG_UU_V_USER if ml >= 8 => self.user_msg(
                            ci,
                            i32::from(p[1]),
                            i64::from(be24(&p[2..])),
                            i64::from(be24(&p[5..])),
                            false,
                        ),
                        MSG_GRP_V_GRANT_EXT if ml >= 11 => self.grant(
                            be16(&p[6..]),
                            be24(&p[8..]),
                            be16(&p[2..]),
                            true,
                            u32::from(p[1]),
                        ),
                        MSG_GRP_V_GRANT_UPD_EXT if ml >= 8 => {
                            self.touch_tg(i64::from(be16(&p[6..])), -1, false)
                        }
                        _ if ml >= 9 => self.control_msg(op, be64(&p[1..])),
                        _ => {}
                    }
                    pos += ml;
                }
            }
            _ => {}
        }
    }

    pub(super) fn table(&self) -> TableOut {
        let mut rows: Vec<(u32, Vec<String>)> = self
            .talkgroups
            .iter()
            .map(|(g, t)| {
                let active = self
                    .calls
                    .iter()
                    .any(|c| c.active && c.group && c.dst == i64::from(*g));
                (
                    *g,
                    vec![
                        g.to_string(),
                        t.0.to_string(),
                        if t.1 >= 0 {
                            t.1.to_string()
                        } else {
                            String::new()
                        },
                        if t.2 {
                            "encrypted".into()
                        } else {
                            String::new()
                        },
                        if active {
                            "active".into()
                        } else {
                            String::new()
                        },
                    ],
                )
            })
            .collect();
        rows.sort_by_key(|r| r.0);
        TableOut {
            key: "talkgroups".into(),
            title: "P25 Phase 2 talkgroups".into(),
            columns: ["Talkgroup", "Seen", "Last unit", "Encryption", "State"]
                .map(String::from)
                .to_vec(),
            rows: rows.into_iter().map(|r| r.1).collect(),
        }
    }
}
