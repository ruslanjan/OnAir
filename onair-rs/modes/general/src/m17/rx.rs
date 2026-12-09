// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! M17 receiver (port of `core/src/m17/m17_rx.cpp`): channel filter, FM discriminator, root-raised-cosine filter (the output in Hz,
//! 10 samples per symbol at 48 kHz), sync search (LSF / packet syncs, either polarity), a level and offset fit per frame, soft
//! decoding of LSF, stream, packet and BERT frames, the LSF rebuilt from the LICH (late entry), META text / GNSS / extended
//! callsigns, SMS packets with their CRC, and Codec 2 voice (3200 and 1600) to the speaker.

use super::proto::{self as p, Lsf};
use crate::common::{FmFront, Level, Ring, Up8k, ls_fit, pearson, printable, rrc_taps};
use codec2::{Codec2, Codec2Mode};
use onair_core::{Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus};

pub const ID: ModeId = ModeId("m17");
pub const FS: f64 = 48_000.0;
const SPS: i64 = 10;
const FRAME: i64 = 192 * SPS;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Ft {
    Lsf,
    Stream,
    Packet,
    Bert,
}

fn level(z: f32) -> f32 {
    if z >= 2.0 {
        3.0
    } else if z >= 0.0 {
        1.0
    } else if z >= -2.0 {
        -1.0
    } else {
        -3.0
    }
}

struct Fit {
    z: [f32; 192],
    g: f64,
    d: f64,
    var: f64,
}

#[derive(Default, Clone)]
struct Tx {
    packet: bool,
    src: String,
    dst: String,
    typ: String,
    enc: String,
    can: Option<u16>,
    text: String,
    data: String,
    ext1: String,
    ext2: String,
    gnss: Option<p::Gnss>,
    frames: u32,
    bad_frames: u32,
    last_fn: u32,
    start: i64,
    dur_s: f64,
    voice: bool,
    lsf_from_lich: bool,
    corr: u64,
    bits: u64,
    done: bool,
}

#[derive(Clone, Copy)]
struct Cand {
    s: i64,
    r: f32,
    pair: u8,
}

pub struct M17Rx {
    front: FmFront,
    f: Vec<f32>,
    rrc: Vec<f32>,
    rrc_hist: Vec<f32>,
    rrc_pos: usize,
    y: Ring,
    level: Level,
    syncs: [[i8; 8]; 4],
    eot: [i8; 8],
    cands: Vec<Cand>,
    locked: bool,
    next_s: i64,
    expect: Ft,
    fails: u32,
    polarity: i32,
    last_any: f64,
    // the transmission
    tx_on: bool,
    tx: Tx,
    lsf_known: bool,
    type_known: bool,
    typ: u16,
    lich_buf: [u8; 30],
    lich_mask: u32,
    text_blocks: [[u8; 13]; 4],
    text_got: u32,
    pkt: Vec<u8>,
    pkt_next: i64,
    last_fn_seen: i64,
    c2: Option<(u32, Codec2)>,
    aud8: Vec<f32>,
    up: Up8k,
    can_filter: Option<u16>,
    pending: Vec<Decode>,
    // status
    snr_db: Option<f32>,
    cfo_hz: f32,
    deviation_hz: f32,
    inverted: bool,
    ber: f64,
    decodes: u64,
    voice_frames: u64,
}

impl Default for M17Rx {
    fn default() -> Self {
        M17Rx::new()
    }
}

impl M17Rx {
    pub fn new() -> M17Rx {
        let mut rrc = rrc_taps(SPS as usize, 8, 0.5);
        let s: f32 = rrc.iter().sum();
        rrc.iter_mut().for_each(|v| *v /= s); // unit gain at DC: the output is in Hz
        let n = rrc.len();
        M17Rx {
            front: FmFront::new(FS, 5_500.0, 3_000.0),
            f: Vec::new(),
            rrc,
            rrc_hist: vec![0.0; n],
            rrc_pos: 0,
            y: Ring::new(14),
            level: Level::default(),
            syncs: [
                p::sync_symbols(p::SYNC_LSF),
                p::sync_symbols(p::SYNC_STREAM),
                p::sync_symbols(p::SYNC_PACKET),
                p::sync_symbols(p::SYNC_BERT),
            ],
            eot: p::sync_symbols(p::SYNC_EOT),
            cands: Vec::new(),
            locked: false,
            next_s: 0,
            expect: Ft::Stream,
            fails: 0,
            polarity: 0,
            last_any: -10.0,
            tx_on: false,
            tx: Tx::default(),
            lsf_known: false,
            type_known: false,
            typ: 0,
            lich_buf: [0; 30],
            lich_mask: 0,
            text_blocks: [[b' '; 13]; 4],
            text_got: 0,
            pkt: Vec::new(),
            pkt_next: 0,
            last_fn_seen: -1,
            c2: None,
            aud8: Vec::new(),
            up: Up8k::default(),
            can_filter: None,
            pending: Vec::new(),
            snr_db: None,
            cfo_hz: 0.0,
            deviation_hz: 0.0,
            inverted: false,
            ber: 0.0,
            decodes: 0,
            voice_frames: 0,
        }
    }

    fn sync_of(&self, t: Ft) -> &[i8; 8] {
        &self.syncs[t as usize]
    }

    fn sig_sec(&self) -> f64 {
        self.y.n as f64 / FS
    }

    fn fit(&self, s: i64, sync: &[i8; 8]) -> Fit {
        let mut v = [0f32; 192];
        for i in 0..192 {
            v[i] = self.y.at(s + i as i64 * SPS);
        }
        let mut f = Fit {
            z: [0.0; 192],
            g: 0.0,
            d: 0.0,
            var: 1e30,
        };
        let mut sym = [0f32; 192];
        for i in 0..8 {
            sym[i] = f32::from(sync[i]);
        }
        (f.g, f.d) = ls_fit(&sym[..8], &v[..8]);
        for _ in 0..2 {
            if f.g.abs() < 1e-6 {
                return f;
            }
            for i in 8..192 {
                sym[i] = level(((f64::from(v[i]) - f.d) / f.g) as f32);
            }
            (f.g, f.d) = ls_fit(&sym, &v);
        }
        if f.g.abs() < 1e-6 {
            return f;
        }
        let mut e = 0.0;
        for i in 0..192 {
            let r = f64::from(v[i]) - f.g * f64::from(sym[i]) - f.d;
            e += r * r;
        }
        f.var = e / 192.0;
        for i in 0..192 {
            f.z[i] = ((f64::from(v[i]) - f.d) / f.g) as f32;
        }
        f
    }

    /// Decodes the frame at `s` as type `t`; `acq`: the stricter check of acquisition (no frame expected here).
    fn try_frame(&mut self, s: i64, t: Ft, acq: bool) -> bool {
        let f = self.fit(s, self.sync_of(t));
        let pol = if f.g > 0.0 { 1 } else { -1 };
        if self.polarity != 0 && pol != self.polarity {
            return false;
        }
        let dev = f.g.abs() * 3.0;
        if !(1000.0..=5000.0).contains(&dev) {
            return false; // 2.4 kHz nominal
        }
        let soft = p::soft_bits(&f.z[8..]);
        let snr = (10.0 * (5.0 * f.g * f.g / f.var.max(1e-9)).log10()) as f32;
        if acq && snr < 4.0 {
            return false;
        }
        let (ok, corr) = match t {
            Ft::Lsf => {
                let (lsf, ok, corr) = p::decode_lsf(&soft);
                if ok {
                    self.on_lsf(&lsf, s);
                }
                (ok, corr)
            }
            Ft::Stream => {
                let fr = p::decode_stream(&soft);
                let corr = fr.corrected + fr.golay_errs;
                let ok = if acq {
                    fr.lich_ok && fr.golay_errs <= 6 && corr <= 40
                } else {
                    corr <= 70
                };
                if ok {
                    self.on_stream(&fr, s);
                }
                (ok, corr)
            }
            Ft::Packet => {
                let (ch, eof, cnt, corr) = p::decode_packet(&soft);
                let ok = if acq {
                    corr <= 20 && (!eof || (1..=25).contains(&cnt))
                } else {
                    corr <= 70
                };
                if ok {
                    self.on_packet(&ch, eof, cnt, s);
                }
                (ok, corr)
            }
            Ft::Bert => {
                let corr = p::decode_bert(&soft);
                let ok = if acq {
                    self.polarity != 0 && corr <= 20
                } else {
                    corr <= 70
                };
                if ok {
                    if !self.tx_on {
                        self.begin_tx(false, s);
                    }
                    self.tx.typ = "BERT".into();
                    self.tx.frames += 1;
                }
                (ok, corr)
            }
        };
        if !ok {
            return false;
        }
        self.polarity = pol;
        self.inverted = pol < 0;
        self.cfo_hz = f.d as f32;
        self.deviation_hz = dev as f32;
        self.snr_db = Some(snr);
        self.ber += 0.15 * (f64::from(corr) / 368.0 - self.ber);
        self.tx.corr += u64::from(corr);
        self.tx.bits += 368;
        self.last_any = self.last_any.max(s as f64 / FS);
        true
    }

    fn on_sample(&mut self) {
        let n = self.y.n - 1;
        if self.locked {
            if n < self.next_s + 191 * SPS + 2 {
                return;
            }
            // the end marker where a frame was due
            let mut v = [0f32; 8];
            for i in 0..8 {
                v[i] = self.y.at(self.next_s + i as i64 * SPS);
            }
            let re = pearson(&v, &self.eot)
                * if self.polarity != 0 {
                    self.polarity as f32
                } else {
                    1.0
                };
            if re > 0.85 {
                self.locked = false;
                self.end_tx();
                return;
            }
            // the best timing within +-2 samples
            let mut best = self.next_s;
            let mut bq = 1e30;
            for o in -2..=2 {
                let f = self.fit(self.next_s + o, self.sync_of(self.expect));
                let q = f.var / (f.g * f.g).max(1e-12);
                if q < bq && f.g * f64::from(self.polarity) > 0.0 {
                    bq = q;
                    best = self.next_s + o;
                }
            }
            let expect = self.expect;
            if self.try_frame(best, expect, false) {
                self.fails = 0;
            } else {
                self.fails += 1;
                if self.tx_on {
                    self.tx.bad_frames += 1;
                }
            }
            self.next_s = best + FRAME;
            if self.fails >= 3 {
                self.locked = false;
                self.end_tx();
            }
            return;
        }
        // acquisition: a sync burst whose first symbol is at s
        let s = n - 7 * SPS;
        if s >= 0 {
            let mut v = [0f32; 8];
            for i in 0..8 {
                v[i] = self.y.at(s + i as i64 * SPS);
            }
            let ra = pearson(&v, &self.syncs[0]);
            let rb = pearson(&v, &self.syncs[2]);
            let (r, pair) = if ra.abs() >= rb.abs() {
                (ra, 0)
            } else {
                (rb, 1)
            };
            if r.abs() >= 0.9 {
                match self.cands.last_mut() {
                    Some(c) if s - c.s <= 5 && c.pair == pair => {
                        if r.abs() > c.r.abs() {
                            *c = Cand { s, r, pair };
                        }
                    }
                    _ => {
                        self.cands.push(Cand { s, r, pair });
                        if self.cands.len() > 48 {
                            self.cands.remove(0);
                        }
                    }
                }
            }
        }
        while let Some(&c) = self.cands.first() {
            if n < c.s + 191 * SPS + 2 {
                break;
            }
            self.cands.remove(0);
            // pair 0 is LSF or (upside down) stream, pair 1 packet or BERT
            let (a, b) = if c.pair == 0 {
                (Ft::Lsf, Ft::Stream)
            } else {
                (Ft::Packet, Ft::Bert)
            };
            let first = if (c.r > 0.0) == (self.polarity >= 0) {
                a
            } else {
                b
            };
            let second = if first == a { b } else { a };
            let mut got = first;
            let mut ok = self.try_frame(c.s, first, true);
            if !ok && self.polarity == 0 {
                ok = self.try_frame(c.s, second, true);
                got = second;
            }
            if !ok {
                continue;
            }
            self.cands.clear();
            self.locked = true;
            self.fails = 0;
            self.next_s = c.s + FRAME;
            self.expect = if got == Ft::Lsf {
                if p::type_stream(self.typ) {
                    Ft::Stream
                } else {
                    Ft::Packet
                }
            } else {
                got
            };
            if !self.tx_on {
                self.locked = false; // the frame ended the transmission
            }
            break;
        }
        // a transmission that stopped without its end marker
        if self.y.n % 1200 == 0
            && self.tx_on
            && !self.locked
            && self.sig_sec() - self.last_any > 0.5
        {
            self.end_tx();
        }
    }

    // ------------------------------------------------------------ the transmission

    fn begin_tx(&mut self, packet: bool, s: i64) {
        if self.tx_on {
            self.end_tx();
        }
        self.tx_on = true;
        self.lsf_known = false;
        self.type_known = false;
        self.typ = 0;
        self.lich_mask = 0;
        self.text_blocks = [[b' '; 13]; 4];
        self.text_got = 0;
        self.pkt.clear();
        self.pkt_next = 0;
        self.last_fn_seen = -1;
        self.c2 = None;
        self.tx = Tx {
            packet,
            start: s,
            ..Tx::default()
        };
    }

    fn end_tx(&mut self) {
        if !self.tx_on {
            return;
        }
        self.tx_on = false;
        self.polarity = 0;
        let t = std::mem::take(&mut self.tx);
        if t.done || (t.src.is_empty() && t.frames == 0) {
            return;
        }
        let mut sum = format!(
            "{} -> {}, {}",
            if t.src.is_empty() { "?" } else { &t.src },
            if t.dst.is_empty() { "?" } else { &t.dst },
            if t.packet {
                "packet lost"
            } else if t.typ.is_empty() {
                "stream"
            } else {
                &t.typ
            }
        );
        if let Some(c) = t.can {
            sum += &format!(", CAN {c}");
        }
        if !t.enc.is_empty() {
            sum += &format!(", encrypted ({})", t.enc);
        }
        if !t.text.is_empty() {
            sum += &format!(": {}", t.text);
        }
        let mut d = Decode::new(ID, sum)
            .field("src", &t.src)
            .field("dst", &t.dst)
            .field("type", &t.typ)
            .field("frames", t.frames)
            .field("bad_frames", t.bad_frames)
            .field("duration_s", format!("{:.2}", t.dur_s))
            .field(
                "ber_pct",
                format!(
                    "{:.2}",
                    if t.bits > 0 {
                        100.0 * t.corr as f64 / t.bits as f64
                    } else {
                        0.0
                    }
                ),
            );
        if let Some(c) = t.can {
            d = d.field("can", c);
        }
        if !t.enc.is_empty() {
            d = d.field("encryption", &t.enc);
        }
        if !t.text.is_empty() {
            d = d.field("text", &t.text);
        }
        if !t.data.is_empty() {
            d = d.field("data", &t.data);
        }
        if !t.ext1.is_empty() {
            d = d.field("ext1", &t.ext1);
        }
        if !t.ext2.is_empty() {
            d = d.field("ext2", &t.ext2);
        }
        if t.lsf_from_lich {
            d = d.field("lsf", "from the LICH (late entry)");
        }
        if t.voice {
            d = d.field("voice", "Codec 2");
        }
        if let Some(g) = t.gnss {
            d = d
                .field("station", p::station_text(g.station))
                .at(g.lat, g.lon);
            if g.alt_valid {
                d = d.field("altitude_m", format!("{:.1}", g.alt_m));
            }
            if g.vel_valid {
                d = d
                    .field("speed_kmh", format!("{:.1}", g.speed_kmh))
                    .field("bearing", g.bearing);
            }
        }
        self.pending.push(d);
        self.decodes += 1;
    }

    fn set_type(&mut self, t: u16) {
        self.typ = t;
        self.type_known = true;
        self.tx.typ = p::type_text(t).to_owned();
        self.tx.enc = p::enc_text(t);
        self.tx.can = Some(p::type_can(t));
    }

    fn apply_lsf(&mut self, l: &Lsf, from_lich: bool) {
        let first = !self.lsf_known;
        self.lsf_known = true;
        self.set_type(l.typ);
        self.tx.src = p::decode_callsign(l.src);
        self.tx.dst = p::decode_callsign(l.dst);
        if from_lich && first {
            self.tx.lsf_from_lich = true;
        }
        if !p::type_stream(l.typ) || p::type_enc(l.typ) != 0 {
            return;
        }
        match p::type_enc_sub(l.typ) {
            0 if l.meta[0] != 0 => {
                let need = u32::from(l.meta[0] >> 4);
                let which = u32::from(l.meta[0] & 15);
                for k in 0..4 {
                    if which & (1 << k) != 0 {
                        self.text_blocks[k].copy_from_slice(&l.meta[1..14]);
                        self.text_got |= 1 << k;
                    }
                }
                let mut s = Vec::new();
                for k in 0..4 {
                    if need & (1 << k) != 0 {
                        s.extend_from_slice(if self.text_got & (1 << k) != 0 {
                            &self.text_blocks[k]
                        } else {
                            &[b' '; 13]
                        });
                    }
                }
                self.tx.text = printable(&s).trim_end().to_owned();
            }
            1 => {
                let g = p::gnss_unpack(&l.meta);
                if g.pos_valid {
                    self.tx.gnss = Some(g);
                }
            }
            2 => {
                let (mut a, mut b) = (0u64, 0u64);
                for i in 0..6 {
                    a = (a << 8) | u64::from(l.meta[i]);
                    b = (b << 8) | u64::from(l.meta[6 + i]);
                }
                self.tx.ext1 = p::decode_callsign(a);
                self.tx.ext2 = p::decode_callsign(b);
            }
            _ => {}
        }
    }

    fn on_lsf(&mut self, lsf: &[u8; 30], s: i64) {
        let (l, _) = p::lsf_unpack(lsf);
        self.begin_tx(!p::type_stream(l.typ), s);
        self.apply_lsf(&l, false);
        self.lich_buf = *lsf;
    }

    fn on_stream(&mut self, fr: &p::StreamFrame, s: i64) {
        if !self.tx_on {
            self.begin_tx(false, s);
        }
        self.tx.frames += 1;
        let fn_ = i64::from(fr.fn_ & 0x7FFF);
        self.tx.last_fn = fn_ as u32;
        self.tx.dur_s = (s + FRAME - self.tx.start) as f64 / FS;
        let cnt = (fr.lich[5] >> 5) as usize;
        if fr.lich_ok && cnt <= 5 {
            if cnt == 0 {
                self.lich_mask = 0; // a superframe starts: the META may have changed
            }
            self.lich_buf[5 * cnt..5 * cnt + 5].copy_from_slice(&fr.lich[..5]);
            self.lich_mask |= 1 << cnt;
            if !self.type_known && self.lich_mask & 4 != 0 {
                self.set_type((u16::from(self.lich_buf[12]) << 8) | u16::from(self.lich_buf[13]));
            }
            if cnt == 5 && self.lich_mask == 0x3F {
                let (l, ok) = p::lsf_unpack(&self.lich_buf);
                if ok {
                    self.apply_lsf(&l, true);
                }
                self.lich_mask = 0;
            }
        }
        if self.type_known && p::type_enc(self.typ) == 0 {
            let dt = p::type_data(self.typ);
            if dt == 1 || dt == 3 {
                let part = if dt == 1 {
                    &fr.payload[..]
                } else {
                    &fr.payload[8..]
                };
                self.tx.data += &printable(part);
                if self.tx.data.len() > 240 {
                    let cut = self.tx.data.len() - 240;
                    self.tx.data.drain(..cut);
                }
            }
            let can_ok = self.can_filter.is_none_or(|c| c == p::type_can(self.typ));
            if (dt == 2 || dt == 3) && can_ok {
                self.voice(&fr.payload, if dt == 3 { 1600 } else { 3200 }, fn_);
            }
        }
        self.last_fn_seen = fn_;
        if fr.fn_ & 0x8000 != 0 {
            self.locked = false;
            self.end_tx();
        }
    }

    fn on_packet(&mut self, ch: &[u8; 25], eof: bool, cnt: usize, s: i64) {
        if !self.tx_on {
            self.begin_tx(true, s);
        }
        self.tx.frames += 1;
        self.tx.dur_s = (s + FRAME - self.tx.start) as f64 / FS;
        if !eof {
            if cnt as i64 != self.pkt_next {
                self.pkt_next = -100; // a frame missing: the packet is lost
                return;
            }
            if self.pkt.len() < 33 * 25 {
                self.pkt.extend_from_slice(ch);
            }
            self.pkt_next += 1;
            return;
        }
        if self.pkt_next >= 0 {
            self.pkt.extend_from_slice(&ch[..cnt.clamp(1, 25)]);
        }
        let ok = self.pkt_next >= 0 && self.pkt.len() >= 3 && p::crc16(&self.pkt) == 0;
        if ok {
            let n = self.pkt.len() - 2;
            let (kind, text) = if self.pkt[0] == 0x05 {
                let mut e = 1;
                while e < n && self.pkt[e] != 0 {
                    e += 1;
                }
                (
                    "SMS".to_owned(),
                    String::from_utf8_lossy(&self.pkt[1..e]).into_owned(),
                )
            } else {
                (
                    format!("packet type 0x{:02X}", self.pkt[0]),
                    format!("{} bytes", n),
                )
            };
            let t = &self.tx;
            let d = Decode::new(
                ID,
                format!(
                    "{} -> {}, {kind}: {text}",
                    if t.src.is_empty() { "?" } else { &t.src },
                    if t.dst.is_empty() { "?" } else { &t.dst }
                ),
            )
            .field("src", &t.src)
            .field("dst", &t.dst)
            .field("type", &kind)
            .field("text", &text)
            .field("can", t.can.unwrap_or(0))
            .field("frames", t.frames);
            self.pending.push(d);
            self.decodes += 1;
            self.tx.done = true;
        }
        self.locked = false;
        self.end_tx();
    }

    fn voice(&mut self, pl: &[u8; 16], rate: u32, fn_: i64) {
        if self.c2.as_ref().is_none_or(|(r, _)| *r != rate) {
            let mode = if rate == 1600 {
                Codec2Mode::MODE_1600
            } else {
                Codec2Mode::MODE_3200
            };
            self.c2 = Some((rate, Codec2::new(mode)));
        }
        let Some((_, c2)) = self.c2.as_mut() else {
            return;
        };
        let spf = c2.samples_per_frame();
        if self.last_fn_seen >= 0 {
            // frames missed: as much silence
            let miss = (fn_ - self.last_fn_seen - 1).clamp(0, 5) as usize;
            self.aud8.extend(std::iter::repeat_n(0.0, miss * 320));
        }
        let mut pcm = vec![0i16; spf];
        let per = if rate == 1600 { 1 } else { 2 };
        for k in 0..per {
            c2.decode(&mut pcm, &pl[8 * k..8 * k + 8]);
            self.aud8
                .extend(pcm.iter().map(|&s| f32::from(s) / 32768.0));
            self.voice_frames += 1;
        }
        self.tx.voice = true;
    }
}

impl Receiver for M17Rx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.level.update(iq);
        let mut f = std::mem::take(&mut self.f);
        self.front.process(iq, &mut f);
        let l = self.rrc.len();
        for &x in &f {
            self.rrc_hist[self.rrc_pos] = x;
            self.rrc_pos = (self.rrc_pos + 1) % l;
            let mut y = 0.0;
            for k in 0..l {
                y += self.rrc[k] * self.rrc_hist[(self.rrc_pos + k) % l];
            }
            self.y.push(y);
            self.on_sample();
        }
        self.f = f;
        out.decodes.append(&mut self.pending);
        if !self.aud8.is_empty() {
            let a = std::mem::take(&mut self.aud8);
            self.up.push(&a, out);
            self.aud8 = a;
            self.aud8.clear();
        }
    }

    fn status(&self) -> RxStatus {
        let text = if self.tx_on {
            format!(
                "{} -> {}, {}{}, deviation {:.0} Hz, offset {:.0} Hz{}",
                if self.tx.src.is_empty() {
                    "?"
                } else {
                    &self.tx.src
                },
                if self.tx.dst.is_empty() {
                    "?"
                } else {
                    &self.tx.dst
                },
                if self.tx.typ.is_empty() {
                    "frames"
                } else {
                    &self.tx.typ
                },
                if self.tx.text.is_empty() {
                    String::new()
                } else {
                    format!(" \"{}\"", self.tx.text)
                },
                self.deviation_hz,
                self.cfo_hz,
                if self.inverted { ", inverted" } else { "" }
            )
        } else if self.sig_sec() - self.last_any < 2.0 {
            "M17: between transmissions".into()
        } else {
            "M17: searching".into()
        };
        RxStatus {
            locked: self.tx_on,
            level_db: self.level.db,
            snr_db: if self.tx_on { self.snr_db } else { None },
            text: format!(
                "{text}, BER {:.2} %, {} voice frames",
                100.0 * self.ber,
                self.voice_frames
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let can = self.can_filter;
        *self = M17Rx::new();
        self.can_filter = can;
    }

    fn params(&self) -> Vec<Param> {
        let v = self.can_filter.map_or(-1, i64::from);
        vec![Param::int(
            "can",
            "Voice of channel access number (-1: all)",
            v,
            -1,
            15,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "can" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        self.params()[0].kind.check(value)?;
        let v: i64 = value.trim().parse().unwrap_or(-1);
        self.can_filter = if v < 0 { None } else { Some(v as u16) };
        Ok(())
    }
}
