// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The SUBSET-026 header and packet layouts are read from the openETCS XML transcription of chapter 7 (THIRD_PARTY.md).

//! The SUBSET-026 packets of the user data.

/// A SUBSET-026 chapter 7 packet after the header, as one readable line.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub nid: i32,
    pub q_dir: i32,
    pub len_bits: i32,
    pub text: String,
}

pub(super) struct Br<'a> {
    pub(super) u: &'a [u8],
    pub(super) p: usize,
    pub(super) end: usize,
    pub(super) ok: bool,
}

impl Br<'_> {
    fn get(&mut self, n: usize) -> i32 {
        let mut v = 0;
        for _ in 0..n {
            if self.p >= self.end {
                self.ok = false;
                v <<= 1;
                continue;
            }
            v = (v << 1) | self.u[self.p] as i32;
            self.p += 1;
        }
        v
    }
}

pub(super) fn dist_text(scale: i32, raw: i32) -> String {
    if raw == 32767 {
        return "now/unknown".into();
    }
    match scale & 3 {
        0 => format!("{:.1} m", raw as f64 * 0.1),
        1 => format!("{:.1} m", raw as f64),
        2 => format!("{:.1} m", raw as f64 * 10.0),
        _ => "?".into(),
    }
}
pub(super) fn speed_text(v: i32) -> String {
    if v == 127 {
        "end".into()
    } else {
        format!("{} km/h", v * 5)
    }
}

pub(super) fn packet_body(nid: i32, r: &mut Br, p: &mut Packet) {
    let sc = r.get(2);
    match nid {
        5 => {
            let d = r.get(15);
            let new_c = r.get(1);
            let nid_c = if new_c != 0 { r.get(10) } else { -1 };
            let bg = r.get(14);
            r.get(1);
            r.get(2);
            r.get(6);
            let n_iter = if r.ok { r.get(5) } else { 0 };
            let mut t = format!("linking: next group {bg}");
            if nid_c >= 0 {
                t += &format!(" country {nid_c}");
            }
            t += &format!(" at {}", dist_text(sc, d));
            for _ in 0..n_iter {
                if !r.ok {
                    break;
                }
                let d = r.get(15);
                if r.get(1) != 0 {
                    r.get(10);
                }
                let bg = r.get(14);
                r.get(1);
                r.get(2);
                r.get(6);
                t += &format!(", {bg} at +{}", dist_text(sc, d));
            }
            p.text = t;
        }
        21 => {
            let (d, dir, ga) = (r.get(15), r.get(1), r.get(8));
            let mut t = format!(
                "gradient: at {}{}{} per mil",
                dist_text(sc, d),
                if dir != 0 { " +" } else { " -" },
                ga
            );
            let n = r.get(5);
            for _ in 0..n {
                if !r.ok {
                    break;
                }
                let (d, dir, ga) = (r.get(15), r.get(1), r.get(8));
                let g = if ga == 255 {
                    " end".to_string()
                } else {
                    format!("{}{}", if dir != 0 { " +" } else { " -" }, ga)
                };
                t += &format!(", +{}{}", dist_text(sc, d), g);
            }
            p.text = t;
        }
        27 => {
            let diffs = |r: &mut Br, cnt: i32| {
                for _ in 0..cnt {
                    if !r.ok {
                        break;
                    }
                    let q = r.get(2);
                    if q <= 2 {
                        r.get(4);
                    }
                    r.get(7);
                }
            };
            let (d, v) = (r.get(15), r.get(7));
            r.get(1);
            let c = r.get(5);
            diffs(r, c);
            let mut t = format!("speed: {} at {}", speed_text(v), dist_text(sc, d));
            let n = r.get(5);
            for _ in 0..n {
                if !r.ok {
                    break;
                }
                let (d, v) = (r.get(15), r.get(7));
                r.get(1);
                let c = r.get(5);
                diffs(r, c);
                t += &format!(", {} at +{}", speed_text(v), dist_text(sc, d));
            }
            p.text = t;
        }
        41 => {
            let (d, m) = (r.get(15), r.get(3));
            if m == 1 {
                r.get(8);
                r.get(15);
            }
            const LV: [&str; 8] = [
                "level 0", "NTC", "level 1", "level 2", "level 3", "?", "?", "?",
            ];
            p.text = format!(
                "level transition to {} at {}",
                LV[(m & 7) as usize],
                dist_text(sc, d)
            );
        }
        65 => {
            let id = r.get(8);
            let (d, l) = (r.get(15), r.get(15));
            r.get(1);
            let v = r.get(7);
            p.text = format!(
                "temporary speed {id}: {} at {} for {}",
                speed_text(v),
                dist_text(sc, d),
                dist_text(sc, l)
            );
        }
        68 => {
            if r.get(1) != 0 {
                p.text = format!(
                    "track conditions: initial state at {}",
                    dist_text(sc, r.get(15))
                );
                return;
            }
            let (d, l, m) = (r.get(15), r.get(15), r.get(4));
            const COND: [&str; 16] = [
                "non-stopping area",
                "tunnel stopping area",
                "sound horn",
                "powerless (lower pantograph)",
                "radio hole",
                "air tightness",
                "regenerative brake off",
                "eddy current service brake off",
                "magnetic shoe brake off",
                "powerless (main switch off)",
                "eddy current emergency brake off",
                "spare",
                "spare",
                "spare",
                "spare",
                "spare",
            ];
            p.text = format!(
                "track condition: {} at {} for {}",
                COND[(m & 15) as usize],
                dist_text(sc, d),
                dist_text(sc, l)
            );
        }
        72 => {
            r.get(2);
            r.get(1);
            r.get(15);
            r.get(4);
            if r.get(3) == 1 {
                r.get(8);
            }
            r.get(15);
            r.get(10);
            r.get(4);
            if r.get(3) == 1 {
                r.get(8);
            }
            if r.get(2) != 0 {
                r.get(1);
                if r.get(1) != 0 {
                    r.get(8);
                    r.get(10);
                    r.get(14);
                }
            }
            let n = r.get(8);
            let mut t = "text: ".to_string();
            for _ in 0..n {
                if !r.ok {
                    break;
                }
                let c = r.get(8);
                t.push(if (32..127).contains(&c) {
                    c as u8 as char
                } else {
                    ' '
                });
            }
            p.text = t;
        }
        79 => {
            if r.get(1) != 0 {
                r.get(10);
            }
            let (bg, off, qm, pos) = (r.get(14), r.get(15), r.get(1), r.get(24));
            p.text = format!(
                "geographical position: group {bg} {} from it, km {}.{:03} counting {}",
                dist_text(sc, off),
                pos / 1000,
                pos % 1000,
                if qm != 0 { "up" } else { "down" }
            );
        }
        _ => {}
    }
}

pub fn parse_packets(u: &[u8]) -> Vec<Packet> {
    let mut out = Vec::new();
    if u.len() < 58 {
        return out;
    }
    let mut pos = 50;
    for _ in 0..64 {
        let mut rd = Br {
            u,
            p: pos,
            end: u.len(),
            ok: true,
        };
        let nid = rd.get(8);
        if !rd.ok || nid == 255 {
            break;
        }
        let mut p = Packet {
            nid,
            q_dir: rd.get(2),
            ..Packet::default()
        };
        let start = pos;
        p.len_bits = rd.get(13);
        if !rd.ok || p.len_bits < 23 || start + p.len_bits as usize > u.len() {
            break;
        }
        let mut body = Br {
            u,
            p: rd.p,
            end: start + p.len_bits as usize,
            ok: true,
        };
        packet_body(nid, &mut body, &mut p);
        if !body.ok {
            p.text.clear();
        }
        if p.text.is_empty() {
            p.text = format!("packet {nid}, {} bits", p.len_bits);
        }
        pos = start + p.len_bits as usize;
        out.push(p);
    }
    out
}
