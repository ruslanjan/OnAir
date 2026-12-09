// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (GW.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! Packet parsing and the position reports.

use super::*;

impl Gw {
    pub(super) fn parse(&mut self, s: &[u8], snr: f32, out: &mut Sink) -> bool {
        let n = s.len();
        if n > 144 {
            const PAT: &[u8] = b"0011100010100011";
            let Some(pos) = s.windows(PAT.len()).position(|w| w == PAT) else {
                return false;
            };
            // Rivet needs the byte before the pattern; its value is only shown, so a first bit lost at the start of the
            // burst is padded
            let fr = if pos < 8 {
                let mut ps = vec![b'0'; 8 - pos];
                ps.extend_from_slice(s);
                bytes_from(&ps, 0)
            } else {
                bytes_from(s, pos - 8)
            };
            if fr.len() < 18 {
                return false;
            }
            if !(fr[8] == 0xf2
                && fr[9] == 0xf2
                && fr[10] == 0xf2
                && fr[11..17].iter().all(|&v| v == fr[11])
                && fr[17] == 0xff)
            {
                return false;
            }
            let hex: String = fr[..18].iter().map(|v| format!("{v:02x} ")).collect();
            self.last_station = format!("0x{:02x} ({})", fr[12], station_name(fr[12]));
            out.row(
                "Channel marker",
                format!("0x{:02x}", fr[12]),
                format!(
                    "free channel marker from station 0x{:02x} ({}) | {}",
                    fr[12],
                    station_name(fr[12]),
                    hex.trim_end()
                ),
                snr,
            );
            self.markers += 1;
            self.shore = true;
            return true;
        }
        if n > 63 && n < 95 {
            if s[0] != b'1' || s[1] != b'0' {
                return false;
            }
            let num = |a: usize, z: usize| {
                s[a..z]
                    .iter()
                    .fold(0, |v, &c| (v << 1) | (c == b'1') as i32)
            };
            let ty = num(2, 6);
            let count = (s[6] == b'1') as i32;
            let sub = num(7, 14);
            let m = bytes_from(s, 14);
            if m.len() < 6 {
                return false;
            }
            let hex = m[..6]
                .iter()
                .map(|v| format!("0x{v:x}"))
                .collect::<Vec<_>>()
                .join(",");
            let head = format!(
                "Type={ty} Count={count} Subtype={sub} ({}) ({hex})",
                String::from_utf8_lossy(&s[..14])
            );
            let ascii: String = m[..6].iter().map(|&v| gw_char(v)).collect();
            let id = format!("{ty}/{sub}");
            match (ty, sub) {
                (5, 102) => {
                    self.pos_rep.clear();
                    self.last_frag.clear();
                    self.pos_on = true;
                    self.pos_frag = 0;
                    self.row(&id, &head, &ascii, snr, out);
                }
                (5, 86) => {
                    self.shore = false;
                    if ascii.starts_with('$') {
                        self.pos_frag = 0;
                        self.pos_rep.clear();
                    } else if ascii == self.last_frag {
                        return true;
                    }
                    if self.pos_rep.len() < MAX_POS {
                        self.pos_rep += &ascii;
                    }
                    self.last_frag = ascii.clone();
                    self.pos_frag += 1;
                    self.row(&id, &head, &ascii, snr, out);
                }
                (5, 118) | (5, 54) => {
                    self.row(&id, &head, &ascii, snr, out);
                    self.position_line(&ascii, snr, out);
                }
                (2, 106) => self.row(&id, &head, &ascii, snr, out),
                (2, 101) => {
                    if m[..6] == [0xe2, 0x72, 0xff, 0xff, 0xe7, 0xe6] {
                        self.shore = true;
                        let full = mmsi(&m, 12, true);
                        let cmd = if full.len() >= 12 { &full[9..12] } else { "?" };
                        self.row(
                            &id,
                            &head,
                            &format!("{} | Command={cmd}", &full[..9.min(full.len())]),
                            snr,
                            out,
                        );
                    } else {
                        self.row(
                            &id,
                            &head,
                            &format!("MMSI : {}", mmsi(&m, 9, false)),
                            snr,
                            out,
                        );
                    }
                }
                (5, 41) => {
                    let full = mmsi(&m, 12, self.shore);
                    let mm = &full[..9.min(full.len())];
                    let cmd = if full.len() >= 12 { &full[9..12] } else { "?" };
                    let body = if self.shore {
                        format!("Traffic for : MMSI {mm} | Command={cmd}")
                    } else {
                        format!("Traffic for : {mm} | Command={cmd}")
                    };
                    self.row(&id, &head, &body, snr, out);
                }
                (5, 63) => self.row(&id, &head, "", snr, out),
                _ => return false,
            }
            return true;
        }
        if n > 7 && n < 12 {
            let c = &s[..6];
            if c == b"010101" || c == b"101010" {
                out.row("ACK", "", "GW ACK", snr);
                self.packets += 1;
                return true;
            }
        }
        false
    }

    pub(super) fn row(&mut self, id: &str, head: &str, body: &str, snr: f32, out: &mut Sink) {
        out.row(
            "Packet",
            id,
            if body.is_empty() {
                head.to_owned()
            } else {
                format!("{head} | {body}")
            },
            snr,
        );
        self.packets += 1;
    }

    pub(super) fn position_line(&mut self, last: &str, snr: f32, out: &mut Sink) {
        if !self.pos_on {
            return;
        }
        self.pos_on = false;
        if self.pos_frag < 10 {
            out.row(
                "Position",
                "",
                format!("position report incomplete: {} fragments", self.pos_frag),
                snr,
            );
            return;
        }
        if last != self.last_frag {
            self.pos_rep += last;
        }
        out.row("Position", "", self.pos_rep.clone(), snr);
    }
}
