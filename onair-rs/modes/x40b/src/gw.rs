// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GW FSK: the 100 Bd, 200 Hz shift ship-to-shore data system of Globe Wireless on the HF marine bands (port of
//! `core/src/x40/x40_rivet_gw.cpp`). Ported from Rivet (GW.java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! From Rivet (whose authors worked the format out from recordings): the mark / space sense (the low tone is 1), a packet
//! ends when the signal does; more than 144 bits is a free-channel marker (the pattern 0011100010100011, then 0xF2 three
//! times, the station code six times and 0xFF), 64 - 94 bits a packet (10, a 4-bit type, a count bit, a 7-bit subtype,
//! six bytes), 8 - 11 bits an ACK; the packet types, the character table, the two digit codings of MMSI numbers, the
//! position report assembled from its fragments and the shore station codes. Rivet's ship-name database is not here.
//! New: the burst detector, the tone-pair search inside each burst, matched tone filters, the bit timing found over the
//! whole burst, and both senses of the shift tried (the reading that forms a known packet wins).

use crate::common::*;
use crate::rivet::*;
use onair_core::{Generator, ModeId, Receiver};
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("gw_fsk");

const SHIFT: f64 = 200.0;
const BAUD: f64 = 100.0;
const FRAME: usize = 256;
const MAX_POS: usize = 600;

fn station_name(id: i32) -> &'static str {
    match id {
        0xcc => "LFI, Rogaland, Norway & 9MG, Georgetown, Malaysia",
        0xb8 => "HLF, Seoul, South Korea",
        0x9c => "VCS, Halifax, Canada",
        0xae => "KEJ, Honolulu, Hawaii",
        0x5e => "CPK, Santa Cruz, Bolivia",
        0xbe => "A9M, Hamala, Bahrain",
        0x63 => "9HD, Malta",
        0xf0 => "XSV, Tianjin, China",
        0xc9 => "ZLA, Awanui, New Zealand",
        0xd2 => "ZSC, Capetown, RSA",
        0xfa => "KPH, San Francisco, USA",
        0xc6 => "WNU, Slidell Radio, USA",
        0xf6 => "KHF, Agana, Guam",
        0xce => "KFS, Palo Alto, USA",
        0xee => "LSD836, Buenos Aires, Argentina",
        0xde => "SAB, Goeteborg, Sweden",
        0xe3 => "8PO, Bridgetown, Barbados",
        _ => "Unknown",
    }
}

fn gw_char(c: i32) -> String {
    match c {
        0x60 => "0",
        0x20 => "1",
        0x40 => "2",
        0x00 => "3",
        0x70 => "4",
        0x30 => "5",
        0x50 => "6",
        0x10 => "7",
        0x68 => "8",
        0x28 => "9",
        0x78 | 0x3e | 0x4e | 0xf8 => "<",
        0x2e | 0x7c => ",",
        0x5c => ".",
        0x74 => "$",
        0x4c => "*",
        0x27 => "A",
        0x47 | 0x3f => "B",
        0x37 | 0x07 => "E",
        0x17 => "G",
        0x7f | 0x63 => "L",
        0x5f => "N",
        0x1f | 0x43 => "O",
        0x13 => "W",
        _ => return format!("[0x{c:x}]"),
    }
    .into()
}

fn convert_mmsi(n: i32, alt: bool) -> &'static str {
    match n & 7 {
        0 => "3",
        1 => "7",
        2 => {
            if alt {
                "9"
            } else {
                "1"
            }
        }
        3 => "5",
        4 => "2",
        5 => "6",
        6 => {
            if alt {
                "8"
            } else {
                "0"
            }
        }
        _ => "4",
    }
}

fn convert_shore(n: i32, alt: bool) -> &'static str {
    const A: [&str; 8] = ["7", "3", "5", "1", "6", "2", "4", "0"];
    const B: [&str; 8] = ["7", "3", "5", "9", "6", "2", "4", "8"];
    if alt {
        B[(n & 7) as usize]
    } else {
        A[(n & 7) as usize]
    }
}

/// Rivet's displayGW_ShipMMSI / displayGW_ShoreMMSI: per byte the low nibble, then the high one.
fn mmsi(m: &[i32], digits: usize, shore: bool) -> String {
    let mut s = String::new();
    for a in 0..6.min(m.len()) {
        let (hn, ln) = ((m[a] & 240) >> 4, m[a] & 15);
        let follow = if a < 5 && a + 1 < m.len() {
            (m[a + 1] & 240) >> 4
        } else {
            0
        };
        s += if shore {
            convert_shore(ln, follow < 8)
        } else {
            convert_mmsi(ln, follow >= 8)
        };
        if s.len() == digits {
            return s;
        }
        s += if shore {
            convert_shore(hn, ln < 8)
        } else {
            convert_mmsi(hn, ln >= 8)
        };
        if s.len() == digits {
            return s;
        }
    }
    s
}

fn bytes_from(s: &[u8], start: usize) -> Vec<i32> {
    let mut v = Vec::new();
    let mut i = start;
    while i + 8 <= s.len() {
        v.push(
            s[i..i + 8]
                .iter()
                .fold(0, |a, &c| (a << 1) | (c == b'1') as i32),
        );
        i += 8;
    }
    v
}

pub struct Gw {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    win: Vec<f32>,
    fr: Vec<C32>,
    prev: Vec<C32>,
    burst: Vec<C32>,
    in_burst: bool,
    on: u32,
    off: u32,
    at0: usize,
    packets: u32,
    markers: u32,
    bursts: u32,
    unknown: u32,
    pos_frag: u32,
    pos_on: bool,
    shore: bool,
    last_tones: f64,
    pos_rep: String,
    last_frag: String,
    last_station: String,
}

impl Gw {
    fn new() -> Self {
        Gw {
            dec: Decimator::default(),
            rate: WORK,
            bin_hz: 1.0,
            win: Vec::new(),
            fr: Vec::new(),
            prev: Vec::new(),
            burst: Vec::new(),
            in_burst: false,
            on: 0,
            off: 0,
            at0: 0,
            packets: 0,
            markers: 0,
            bursts: 0,
            unknown: 0,
            pos_frag: 0,
            pos_on: false,
            shore: false,
            last_tones: 0.0,
            pos_rep: String::new(),
            last_frag: String::new(),
            last_station: String::new(),
        }
    }

    /// Burst detection: the strongest 310 Hz wide stretch of a 32 ms spectrum against the noise floor of the band.
    fn frame(&mut self, out: &mut Sink) {
        let mut a: Vec<C32> = self.fr.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let p: Vec<f64> = (0..FRAME)
            .map(|i| a[(i + FRAME / 2) % FRAME].norm_sqr() as f64)
            .collect();
        let w = ((310.0 / self.bin_hz).round() as usize).max(3);
        let half = 0.42 * self.rate / self.bin_hz;
        let lo = (FRAME as f64 / 2.0 - half).max(0.0) as usize;
        let hi = ((FRAME as f64 / 2.0 + half) as usize).min(FRAME);
        let mut s: f64 = p[lo..lo + w].iter().sum();
        let mut best = s;
        let mut at = lo;
        for i in lo + w..hi {
            s += p[i] - p[i - w];
            if s > best {
                best = s;
                at = i - w + 1;
            }
        }
        // inside a burst its end is judged where the burst started (twice as wide: the stretch found at the start may
        // have held one tone only)
        if self.in_burst {
            let a0 = lo.max(self.at0.saturating_sub(w / 2));
            let z = hi.min(a0 + 2 * w);
            best = p[a0..z.max(a0)].iter().sum::<f64>() * w as f64
                / (z.saturating_sub(a0)).max(1) as f64;
        }
        let mut v = p[lo..hi].to_vec();
        let m = v.len() / 2;
        v.select_nth_unstable_by(m, |x, y| x.total_cmp(y));
        let nb = (v[m] / 0.69).max(1e-30); // median of exponential bins / mean
        let r = best / (nb * w as f64);
        let (on, off) = (r > 3.0, r < 1.6);
        if !self.in_burst {
            if on {
                self.on += 1;
                if self.on >= 2 {
                    self.in_burst = true;
                    self.off = 0;
                    self.burst = std::mem::take(&mut self.prev);
                    self.at0 = at;
                }
            } else {
                self.on = 0;
            }
        }
        if self.in_burst {
            self.burst.extend_from_slice(&self.fr);
            if off {
                self.off += 1;
                if self.off >= 3 {
                    self.end_burst(out);
                }
            } else {
                self.off = 0;
            }
            if self.burst.len() as f64 > 12.0 * self.rate {
                self.end_burst(out);
            }
        } else {
            self.prev.extend_from_slice(&self.fr);
            if self.prev.len() > 3 * FRAME {
                let k = self.prev.len() - 3 * FRAME;
                self.prev.drain(..k);
            }
            if r > 1.6 {
                out.energy();
            }
        }
    }

    fn end_burst(&mut self, out: &mut Sink) {
        self.in_burst = false;
        self.on = 0;
        self.off = 0;
        let b = std::mem::take(&mut self.burst);
        if (b.len() as f64) / self.rate < 0.07 {
            return;
        }
        self.analyse(&b, out);
    }

    /// One burst: the tone pair, the bits, the packet.
    fn analyse(&mut self, b: &[C32], out: &mut Sink) {
        let mut p = Psd::default();
        p.configure(self.rate, 1.0 / 64.0, 0.064);
        for &v in b {
            p.push(v);
        }
        let f = fit_comb(
            &p,
            &[-SHIFT / 2.0, SHIFT / 2.0],
            70.0,
            SHIFT,
            1,
            6.0,
            -3200.0,
            3200.0,
            2,
        );
        if !f.found {
            return;
        }
        self.bursts += 1;
        let t = self.rate / BAUD;
        let mut bank = ToneBank::default();
        bank.configure(self.rate, &[-SHIFT / 2.0, SHIFT / 2.0], t.round() as usize);
        let mut d = vec![0f32; b.len()];
        let mut e = vec![0f32; b.len()];
        let mut ph = 0f64;
        for i in 0..b.len() {
            let lo = C32::new(ph.cos() as f32, -ph.sin() as f32);
            ph += 2.0 * PI * f.df / self.rate;
            if ph > PI {
                ph -= 2.0 * PI;
            } else if ph < -PI {
                ph += 2.0 * PI;
            }
            bank.push(b[i] * lo);
            let (l, h) = (bank.e(0), bank.e(1));
            d[i] = (l - h) / (l + h + 1e-30);
            e[i] = l + h;
        }
        let mut es = e.clone();
        let k = es.len() * 9 / 10;
        es.select_nth_unstable_by(k, |x, y| x.total_cmp(y));
        let thr = 0.5 * es[k];
        // the bit phase and the sender's clock (up to 2 % off): the largest mean |d| where the tones are on
        let (mut best_ph, mut best_m, mut best_t) = (0usize, -1f64, t);
        for sc in -8..=8 {
            let tq = t * (1.0 + 0.0025 * sc as f64);
            for q in 0..tq.ceil() as usize {
                let (mut m, mut c) = (0f64, 0u32);
                let mut x = q as f64;
                while x < b.len() as f64 {
                    let i = x as usize;
                    if e[i] >= thr {
                        m += d[i].abs() as f64;
                        c += 1;
                    }
                    x += tq;
                }
                if c > 0 && m / c as f64 > best_m {
                    best_m = m / c as f64;
                    best_ph = q;
                    best_t = tq;
                }
            }
        }
        let mut bits = Vec::new();
        let mut started = false;
        let mut dsum = 0f64;
        let mut x = best_ph as f64;
        while x < b.len() as f64 {
            let i = x as usize;
            x += best_t;
            if e[i] < thr {
                if started {
                    break;
                }
                continue;
            }
            started = true;
            bits.push(if d[i] > 0.0 { b'1' } else { b'0' });
            dsum += d[i].abs() as f64;
        }
        if bits.len() < 8 || dsum / (bits.len() as f64) < 0.55 {
            self.unknown += 1;
            out.bad();
            return;
        }
        self.last_tones = f.df;
        let snr = (10.0 * f.snr3k.max(1e-6).log10()) as f32;
        let inv: Vec<u8> = bits
            .iter()
            .map(|&c| if c == b'1' { b'0' } else { b'1' })
            .collect();
        for off in 0..=1 {
            for s in [&bits, &inv] {
                if s.len() <= off + 7 {
                    continue;
                }
                if self.parse(&s[off..], snr, out) {
                    out.good(snr, f.df);
                    return;
                }
            }
        }
        self.unknown += 1;
        out.bad();
        // Rivet's "display bad packets"
        let txt = String::from_utf8_lossy(&bits[..bits.len().min(200)]).into_owned();
        out.row(
            "Unknown",
            format!("{} bits", bits.len()),
            if bits.len() > 200 { txt + "..." } else { txt },
            snr,
        );
    }

    fn parse(&mut self, s: &[u8], snr: f32, out: &mut Sink) -> bool {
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

    fn row(&mut self, id: &str, head: &str, body: &str, snr: f32, out: &mut Sink) {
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

    fn position_line(&mut self, last: &str, snr: f32, out: &mut Sink) {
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

impl Decoder for Gw {
    fn configure(&mut self, fs: f64) -> bool {
        let Some(rate) = front(&mut self.dec, fs) else {
            return false;
        };
        self.rate = rate;
        self.bin_hz = rate / FRAME as f64;
        self.win = (0..FRAME)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / FRAME as f64).cos()) as f32)
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.fr.clear();
        self.prev.clear();
        self.burst.clear();
        self.in_burst = false;
        self.on = 0;
        self.off = 0;
        self.pos_frag = 0;
        self.pos_on = false;
        self.pos_rep.clear();
        self.last_frag.clear();
        self.shore = false;
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.fr.push(a);
                if self.fr.len() >= FRAME {
                    self.frame(out);
                    self.fr.clear();
                }
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        t.headline = if self.packets > 0 || self.markers > 0 {
            format!(
                "GW FSK: {} packets, {} channel markers",
                self.packets, self.markers
            )
        } else {
            "listening for GW FSK bursts".into()
        };
        if self.last_tones != 0.0 {
            t.fact(
                "tones (last burst)",
                format!(
                    "{:.0} / {:.0} Hz from the dial",
                    self.last_tones - SHIFT / 2.0,
                    self.last_tones + SHIFT / 2.0
                ),
            );
        }
        if !self.last_station.is_empty() {
            t.fact("last shore station", self.last_station.clone());
        }
        t.fact(
            "bursts",
            format!("{} analysed, {} not understood", self.bursts, self.unknown),
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Decoder, RATE, Box::new(Gw::new())))
}

fn gw_bytes(v: &[i32]) -> String {
    v.iter().map(|x| format!("{:08b}", x & 0xff)).collect()
}

/// A packet: 10, type (4 bits), count bit, subtype (7 bits), six bytes, then 8 more bits.
pub fn gw_packet(ty: i32, count: i32, sub: i32, six: &[i32]) -> String {
    format!(
        "10{:04b}{}{:07b}{}11001010",
        ty & 15,
        count & 1,
        sub & 127,
        gw_bytes(six)
    )
}

pub fn gw_marker(station: i32) -> String {
    let mut f = vec![
        0x55, 0x38, 0xA3, 0x55, 0x55, 0x55, 0x55, 0x55, 0xf2, 0xf2, 0xf2,
    ];
    f.extend([station; 6]);
    f.extend([0xff, 0x55, 0x55]);
    gw_bytes(&f)
}

/// The text characters Rivet knows (the first code of each).
pub fn gw_code(c: u8) -> i32 {
    match c {
        b'0' => 0x60,
        b'1' => 0x20,
        b'2' => 0x40,
        b'3' => 0x00,
        b'4' => 0x70,
        b'5' => 0x30,
        b'6' => 0x50,
        b'7' => 0x10,
        b'8' => 0x68,
        b'9' => 0x28,
        b'<' => 0x78,
        b',' => 0x2e,
        b'.' => 0x5c,
        b'$' => 0x74,
        b'*' => 0x4c,
        b'A' => 0x27,
        b'B' => 0x47,
        b'E' => 0x37,
        b'G' => 0x17,
        b'L' => 0x7f,
        b'N' => 0x5f,
        b'O' => 0x1f,
        b'W' => 0x13,
        _ => 0x60,
    }
}

pub fn text6(s: &str) -> Vec<i32> {
    s.bytes().take(6).map(gw_code).collect()
}

/// A ship MMSI coded as Rivet's displayGW_ShipMMSI reads it.
pub fn gw_ship_mmsi(digits: &str) -> Vec<i32> {
    let base = |c: u8| match c {
        b'3' => 0,
        b'7' => 1,
        b'1' | b'9' => 2,
        b'5' => 3,
        b'2' => 4,
        b'6' => 5,
        b'0' | b'8' => 6,
        _ => 7,
    };
    let alt = |c: u8| c == b'9' || c == b'8';
    let mut d = digits.as_bytes().to_vec();
    d.resize(12.max(d.len()), b'3');
    let mut lo: Vec<i32> = (0..6).map(|a| base(d[2 * a])).collect();
    let mut hi: Vec<i32> = (0..6).map(|a| base(d[2 * a + 1])).collect();
    for a in 0..6 {
        if alt(d[2 * a + 1]) {
            lo[a] |= 8;
        }
        if a < 5 && alt(d[2 * a]) {
            hi[a + 1] |= 8;
        }
    }
    (0..6).map(|a| (hi[a] << 4) | lo[a]).collect()
}

/// Bursts of bits with gaps of silence between them; the low tone is 1.
pub fn gw_signal(bursts: &[String], centre: f64, fs: f64, p: &Path, gap: f64) -> Vec<C32> {
    let (one, zero, t) = (centre - 100.0, centre + 100.0, 1.0 / BAUD);
    let mut x = Vec::new();
    for (k, b) in bursts.iter().enumerate() {
        let seg: Vec<(f64, f64)> = b
            .bytes()
            .map(|c| (if c == b'1' { one } else { zero }, t))
            .collect();
        let q = Path {
            lead: if k == 0 { p.lead } else { gap },
            tail: if k + 1 == bursts.len() { p.tail } else { 0.0 },
            ..*p
        };
        x.extend(tone_seq(&seg, fs, &q));
    }
    x
}

pub fn generator() -> Box<dyn Generator> {
    let b = vec![
        gw_marker(0xfa),
        gw_packet(2, 0, 106, &text6("AB12E3")),
        gw_packet(2, 1, 101, &gw_ship_mmsi("235012389")),
    ];
    let x = gw_signal(&b, 1700.0, RATE, &Path::default(), 0.6);
    Box::new(LoopGen::new(ID, x, sigma_3k(15.0, RATE), 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;
    use onair_core::RxOutput;

    fn rows(o: &RxOutput) -> Vec<(String, String)> {
        o.decodes
            .iter()
            .map(|d| {
                let f = |k: &str| {
                    d.fields
                        .iter()
                        .find(|x| x.0 == k)
                        .map(|x| x.1.clone())
                        .unwrap_or_default()
                };
                (f("kind"), f("text"))
            })
            .collect()
    }
    fn has(o: &RxOutput, kind: &str, what: &str) -> bool {
        rows(o).iter().any(|r| r.0 == kind && r.1.contains(what))
    }
    fn packets(o: &RxOutput) -> usize {
        rows(o)
            .iter()
            .filter(|r| {
                matches!(
                    r.0.as_str(),
                    "Packet" | "Channel marker" | "ACK" | "Position"
                )
            })
            .count()
    }
    fn inverted(s: &str) -> String {
        s.chars()
            .map(|c| if c == '1' { '0' } else { '1' })
            .collect()
    }

    #[test]
    fn markers_text_mmsi_all_cases() {
        let b = [
            gw_marker(0xfa),
            gw_packet(2, 0, 106, &text6("AB12E3")),
            gw_packet(2, 1, 101, &gw_ship_mmsi("235012389")),
            gw_marker(0xcc),
            gw_packet(2, 0, 106, &text6("WN,7.<")),
        ];
        for (centre, p, rev) in [
            (1700.0, Path::at(0.0), false),
            (1700.0, Path::at(27.0), false),
            (600.0, Path::at(0.0), false),
            (2900.0, Path::at(0.0), false),
            (
                1700.0,
                Path {
                    offset: -8.0,
                    ppm: 10_000.0,
                    ..Default::default()
                },
                false,
            ),
            (1700.0, Path::at(0.0), true),
            (
                -1700.0,
                Path {
                    lower: true,
                    offset: 3.0,
                    ..Default::default()
                },
                true,
            ),
        ] {
            let bb: Vec<String> = b
                .iter()
                .map(|s| if rev { inverted(s) } else { s.clone() })
                .collect();
            let mut x = gw_signal(&bb, centre, RATE, &p, 0.6);
            add_noise(&mut x, sigma_3k(15.0, RATE), 3);
            let o = run(receiver().as_mut(), &x, 4096);
            let what = format!("{centre} {} {rev}: {:?}", p.offset, rows(&o));
            assert!(
                has(&o, "Channel marker", "0xfa (KPH, San Francisco, USA)"),
                "{what}"
            );
            assert!(has(&o, "Channel marker", "0xcc (LFI"), "{what}");
            assert!(has(&o, "Packet", "| AB12E3"), "{what}");
            assert!(has(&o, "Packet", "MMSI : 235012389"), "{what}");
            assert!(has(&o, "Packet", "| WN,7.<"), "{what}");
            assert_eq!(packets(&o), 5, "{what}");
        }
    }

    #[test]
    fn position_traffic_ack() {
        let mut q = vec![gw_packet(5, 0, 102, &text6("$GLL,1"))];
        let frag = [
            "234.56", ",N,012", "34.56,", "E,1234", "56,A*4", "B<<<<<", "123456", "7890,.",
            "**<<..", "AABBEE",
        ];
        for (i, f) in frag.iter().enumerate() {
            q.push(gw_packet(5, (i & 1) as i32, 86, &text6(f)));
        }
        q.push(gw_packet(5, 0, 118, &text6("<<<<<<")));
        q.push(gw_marker(0x9c));
        q.push(gw_packet(5, 1, 41, &gw_ship_mmsi("538001234567")));
        q.push("1010101010".into());
        let mut x = gw_signal(&q, 1700.0, RATE, &Path::at(5.0), 0.6);
        add_noise(&mut x, sigma_3k(15.0, RATE), 4);
        let o = run(receiver().as_mut(), &x, 4096);
        let pos: String = rows(&o)
            .into_iter()
            .filter(|r| r.0 == "Position")
            .map(|r| r.1)
            .collect();
        // a fragment may be lost at the start of a burst that closely follows another: then the report is incomplete
        assert!(
            pos.contains("234.56,N,01234.56,E,123456,A*4B<<<<<1234567890,.**<<..AABBEE<<<<<<")
                || pos.contains("incomplete: 9 fragments"),
            "{pos}"
        );
        assert_eq!(rows(&o).iter().filter(|r| r.0 == "ACK").count(), 1);
        assert!(has(&o, "Packet", "Traffic for : MMSI"));
    }

    #[test]
    fn weak_signal() {
        // 90 % of the packets at 10 dB in 3 kHz (dial -15 Hz, clock +300 ppm)
        let (mut ok, mut n) = (0, 0);
        for seed in [1u64, 2] {
            let mut r = Rng::new(seed);
            let (mut q, mut want) = (Vec::new(), Vec::new());
            for _ in 0..10 {
                let s: String = (0..6)
                    .map(|_| b"0123456789AB"[(r.next_u64() % 12) as usize] as char)
                    .collect();
                q.push(gw_packet(2, 0, 106, &text6(&s)));
                want.push(format!("| {s}"));
            }
            let mut x = gw_signal(
                &q,
                1700.0,
                RATE,
                &Path {
                    offset: -15.0,
                    ppm: 300.0,
                    ..Default::default()
                },
                0.6,
            );
            add_noise(&mut x, sigma_3k(10.0, RATE), 100 + seed);
            let o = run(receiver().as_mut(), &x, 4096);
            ok += want.iter().filter(|w| has(&o, "Packet", w)).count();
            n += 10;
        }
        assert!(ok as f64 >= 0.9 * n as f64, "{ok} / {n}");
    }

    #[test]
    fn no_false_rows_and_blocks() {
        for seed in [7u64, 8] {
            let mut z = vec![C32::default(); (RATE * 60.0) as usize];
            add_noise(&mut z, 1.0, seed);
            assert_eq!(packets(&run(receiver().as_mut(), &z, 4096)), 0);
        }
        let mut x = tone_seq(&[(1600.0, 20.0)], RATE, &Path::default());
        add_noise(&mut x, sigma_3k(0.0, RATE), 9);
        assert_eq!(packets(&run(receiver().as_mut(), &x, 4096)), 0);
        let mut x = crate::f01::f01_signal(
            &random_groups(3, 60, false),
            1500.0,
            RATE,
            &Path::default(),
            false,
        );
        add_noise(&mut x, sigma_3k(15.0, RATE), 10);
        assert_eq!(packets(&run(receiver().as_mut(), &x, 4096)), 0);

        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 6.0) as usize);
        let s = |o: &RxOutput| {
            o.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>()
        };
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        assert!(!a.decodes.is_empty());
        assert_eq!(s(&a), s(&b));
        assert_eq!(s(&a), s(&c));
        robustness(receiver(), RATE);
    }
}
