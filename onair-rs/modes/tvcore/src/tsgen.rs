// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The built-in test multiplex: a valid transport stream with PAT, PMT, SDT, NIT (network name, logical channel
//! numbers), EIT present / following and schedule, TDT, and per service an MPEG layer II tone, a "video" PID that
//! carries CEA-608 captions in H.264 SEI (and real H.264 pictures with the `video` feature), teletext (an index page
//! and a subtitle page) and DVB subtitles. For the tests of this crate and as the payload of the test signals of the
//! TV receivers (the role of `demoTsSource` in the C++ app): pull packets with [`TsGen::next_packet`].

use crate::captions::{cc_sei_nal, cc608_triplets};
use crate::mp2enc::{FRAME_SEC, Mp2ToneEncoder};
use crate::teletext::{encode_unit, header_data, row_data, teletext_pes};
use crate::ts::{NULL_PID, TS_PACKET, finish_section, make_pes, pes_packets, section_packets};
use std::collections::VecDeque;

/// One programme of the test multiplex.
#[derive(Clone, Debug)]
pub struct GenService {
    pub sid: u16,
    pub name: String,
    /// Logical channel number (NIT), 0 none.
    pub lcn: u16,
    /// Tone of the MPEG audio (Hz, 0 .. 700).
    pub tone_hz: f64,
    /// A video PID (H.264 SEI captions; pictures with the `video` feature).
    pub video: bool,
    /// Teletext (page 100 index, page 888 subtitles).
    pub teletext: bool,
    /// DVB subtitles (composition page 1).
    pub dvb_subtitles: bool,
}

/// The multiplex.
#[derive(Clone, Debug)]
pub struct TsGenConfig {
    pub tsid: u16,
    pub onid: u16,
    pub network: String,
    pub provider: String,
    pub services: Vec<GenService>,
    /// Total bit rate with null packets (bit/s); 0 = no null packets.
    pub mux_rate: f64,
    /// UTC (Unix seconds) at the start of the stream (TDT, the guide).
    pub start_utc: i64,
}

impl Default for TsGenConfig {
    fn default() -> Self {
        TsGenConfig {
            tsid: 0x0401,
            onid: 0x2174,
            network: "OnAir test network".into(),
            provider: "OnAir".into(),
            services: vec![
                GenService {
                    sid: 1,
                    name: "OnAir One".into(),
                    lcn: 1,
                    tone_hz: 400.0,
                    video: true,
                    teletext: true,
                    dvb_subtitles: true,
                },
                GenService {
                    sid: 2,
                    name: "OnAir Two".into(),
                    lcn: 2,
                    tone_hz: 250.0,
                    video: false,
                    teletext: false,
                    dvb_subtitles: false,
                },
            ],
            mux_rate: 0.0,
            start_utc: 1_796_688_000, // 2026-12-08 00:00 UTC
        }
    }
}

/// PIDs of a service of the test multiplex.
pub fn service_pids(sid: u16) -> (u16, u16, u16, u16, u16) {
    let base = 0x100 * (sid & 0x1F).max(1);
    (base, base + 1, base + 2, base + 3, base + 4) // PMT, audio, video, teletext, subtitles
}

/// "The test programme N": the EIT titles of the test multiplex.
pub fn event_title(sid: u16, slot: i64) -> String {
    format!("Programme {} of service {sid}", slot.rem_euclid(1000))
}

struct Svc {
    cfg: GenService,
    enc: Mp2ToneEncoder,
    cc: [u8; 5],
    video: VideoGen,
}

/// The generator.
pub struct TsGen {
    cfg: TsGenConfig,
    svcs: Vec<Svc>,
    t: f64,
    tick: u64,
    queue: VecDeque<[u8; TS_PACKET]>,
    cc_pat: u8,
    cc_sdt: u8,
    cc_nit: u8,
    cc_eit: u8,
    cc_tdt: u8,
    null_credit: f64,
    version: u8,
}

impl TsGen {
    pub fn new(cfg: TsGenConfig) -> Self {
        let svcs = cfg
            .services
            .iter()
            .map(|s| Svc {
                cfg: s.clone(),
                enc: Mp2ToneEncoder::new(s.tone_hz, 0.8),
                cc: [0; 5],
                video: VideoGen::new(s.sid),
            })
            .collect();
        TsGen {
            cfg,
            svcs,
            t: 0.0,
            tick: 0,
            queue: VecDeque::new(),
            cc_pat: 0,
            cc_sdt: 0,
            cc_nit: 0,
            cc_eit: 0,
            cc_tdt: 0,
            null_credit: 0.0,
            version: 0,
        }
    }

    pub fn config(&self) -> &TsGenConfig {
        &self.cfg
    }

    /// Stream time of the packets made so far (seconds).
    pub fn time(&self) -> f64 {
        self.t
    }

    /// The next packet.
    pub fn next_packet(&mut self) -> [u8; TS_PACKET] {
        while self.queue.is_empty() {
            self.make_tick();
        }
        self.queue.pop_front().unwrap_or([0; TS_PACKET])
    }

    /// Packets until the stream time has advanced by `seconds`.
    pub fn packets_for(&mut self, seconds: f64) -> Vec<[u8; TS_PACKET]> {
        let end = self.t + seconds;
        let mut v = Vec::new();
        while self.t < end || !self.queue.is_empty() {
            if self.queue.is_empty() {
                self.make_tick();
                if self.t >= end {
                    // the packets of the last tick still belong to this span
                }
            }
            if let Some(p) = self.queue.pop_front() {
                v.push(p);
            }
            if self.queue.is_empty() && self.t >= end {
                break;
            }
        }
        v
    }

    fn utc(&self) -> i64 {
        self.cfg.start_utc + self.t as i64
    }

    fn make_tick(&mut self) {
        let t = self.t;
        let mut out: Vec<[u8; TS_PACKET]> = Vec::new();
        let first = self.tick == 0;
        let every =
            |period: f64| (t / period).floor() != ((t - FRAME_SEC) / period).floor() || first;
        if every(0.1) {
            self.pat(&mut out);
            for i in 0..self.svcs.len() {
                self.pmt(i, &mut out);
            }
        }
        if every(0.5) {
            self.sdt(&mut out);
            self.nit(&mut out);
        }
        if every(1.0) {
            self.eit_pf(&mut out);
            self.tdt(&mut out);
        }
        if every(2.0) {
            self.eit_schedule(&mut out);
        }
        let pts = t + 0.4;
        for i in 0..self.svcs.len() {
            let (_, apid, vpid, tpid, spid) = service_pids(self.svcs[i].cfg.sid);
            let s = &mut self.svcs[i];
            let frame = s.enc.frame();
            let pes = make_pes(0xC0, Some(pts), &frame, false);
            // the audio PID carries the PCR
            let pcr = Some(((t * 90000.0).round() as u64) & ((1 << 33) - 1));
            pes_packets(apid, &pes, &mut s.cc[0], pcr, &mut out);
            if s.cfg.video && (t / 0.2).floor() != ((t - FRAME_SEC) / 0.2).floor() {
                let au = s.video.access_unit(t);
                let pes = make_pes(0xE0, Some(pts), &au, true);
                pes_packets(vpid, &pes, &mut s.cc[1], None, &mut out);
            }
            if s.cfg.teletext && (t / 0.5).floor() != ((t - FRAME_SEC) / 0.5).floor() {
                let n = (t / 2.0).floor() as i64;
                let utc = self.cfg.start_utc + t as i64;
                let clock = format!(
                    "{:02}:{:02}:{:02}",
                    utc / 3600 % 24,
                    utc / 60 % 60,
                    utc % 60
                );
                let mut units = vec![
                    encode_unit(
                        1,
                        0,
                        &header_data(100, 0, false, false, &format!("{:<20}{clock}", s.cfg.name)),
                    ),
                    encode_unit(1, 1, &row_data(b"OnAir test teletext")),
                    encode_unit(1, 2, &row_data(s.cfg.name.as_bytes())),
                ];
                units.push(encode_unit(8, 0, &header_data(888, 0, true, true, "")));
                let mut sub = vec![b' '; 4];
                sub.extend_from_slice(&[0x0B, 0x0B]);
                sub.extend_from_slice(format!("Teletext subtitle {n}").as_bytes());
                sub.extend_from_slice(&[0x0A, 0x0A]);
                units.push(encode_unit(8, 22, &row_data(&sub)));
                let pes = teletext_pes(&units, Some(pts));
                pes_packets(tpid, &pes, &mut s.cc[2], None, &mut out);
            }
            if s.cfg.dvb_subtitles && (t / 2.0).floor() != ((t - FRAME_SEC) / 2.0).floor() {
                let n = (t / 2.0).floor() as u64;
                let bmp: Vec<Vec<u8>> = if n.is_multiple_of(2) {
                    (0..20)
                        .map(|y| {
                            (0..200)
                                .map(|x| (((x / 10) + (y / 10)) % 2 == 0) as u8)
                                .collect()
                        })
                        .collect()
                } else {
                    Vec::new()
                };
                let pes = crate::dvbsub::display_set_pes(1, (n % 16) as u8, pts, 260, 500, &bmp);
                pes_packets(spid, &pes, &mut s.cc[3], None, &mut out);
            }
        }
        if self.cfg.mux_rate > 0.0 {
            self.null_credit +=
                self.cfg.mux_rate * FRAME_SEC / (TS_PACKET as f64 * 8.0) - out.len() as f64;
            self.null_credit = self.null_credit.max(-1000.0);
            while self.null_credit >= 1.0 {
                self.null_credit -= 1.0;
                let mut p = [0xFFu8; TS_PACKET];
                p[0] = 0x47;
                p[1] = (NULL_PID >> 8) as u8;
                p[2] = NULL_PID as u8;
                p[3] = 0x10;
                out.push(p);
            }
        }
        self.queue.extend(out);
        self.t += FRAME_SEC;
        self.tick += 1;
    }

    fn pat(&mut self, out: &mut Vec<[u8; TS_PACKET]>) {
        let mut s = vec![
            0x00,
            0xB0,
            0,
            (self.cfg.tsid >> 8) as u8,
            self.cfg.tsid as u8,
            0xC1 | (self.version << 1),
            0,
            0,
        ];
        s.extend_from_slice(&[0, 0, 0xE0, 0x10]); // network PID
        for sv in &self.svcs {
            let (pmt, ..) = service_pids(sv.cfg.sid);
            s.extend_from_slice(&[
                (sv.cfg.sid >> 8) as u8,
                sv.cfg.sid as u8,
                0xE0 | (pmt >> 8) as u8,
                pmt as u8,
            ]);
        }
        section_packets(0, &finish_section(s), &mut self.cc_pat, out);
    }

    fn pmt(&mut self, i: usize, out: &mut Vec<[u8; TS_PACKET]>) {
        let c = self.svcs[i].cfg.clone();
        let (pmt, apid, vpid, tpid, spid) = service_pids(c.sid);
        let mut s = vec![
            0x02,
            0xB0,
            0,
            (c.sid >> 8) as u8,
            c.sid as u8,
            0xC1,
            0,
            0,
            0xE0 | (apid >> 8) as u8,
            apid as u8,
            0xF0,
            0,
        ];
        let es = |s: &mut Vec<u8>, st: u8, pid: u16, desc: &[u8]| {
            s.extend_from_slice(&[
                st,
                0xE0 | (pid >> 8) as u8,
                pid as u8,
                0xF0 | (desc.len() >> 8) as u8,
                desc.len() as u8,
            ]);
            s.extend_from_slice(desc);
        };
        if c.video {
            es(&mut s, 0x1B, vpid, &[]);
        }
        es(&mut s, 0x03, apid, &[0x0A, 4, b'e', b'n', b'g', 0]);
        if c.teletext {
            // teletext descriptor: page 100 initial (type 1), page 888 subtitles (type 2)
            es(
                &mut s,
                0x06,
                tpid,
                &[
                    0x56,
                    10,
                    b'e',
                    b'n',
                    b'g',
                    (1 << 3) | 1,
                    0x00,
                    b'e',
                    b'n',
                    b'g',
                    (2 << 3),
                    0x88,
                ],
            );
        }
        if c.dvb_subtitles {
            es(
                &mut s,
                0x06,
                spid,
                &[0x59, 8, b'e', b'n', b'g', 0x10, 0, 1, 0, 1],
            );
        }
        let mut cc = self.svcs[i].cc[4];
        section_packets(pmt, &finish_section(s), &mut cc, out);
        self.svcs[i].cc[4] = cc;
    }

    fn sdt(&mut self, out: &mut Vec<[u8; TS_PACKET]>) {
        let (ts, on) = (self.cfg.tsid, self.cfg.onid);
        let mut s = vec![
            0x42,
            0xF0,
            0,
            (ts >> 8) as u8,
            ts as u8,
            0xC1,
            0,
            0,
            (on >> 8) as u8,
            on as u8,
            0xFF,
        ];
        for sv in &self.svcs {
            let p = self.cfg.provider.as_bytes();
            let n = sv.cfg.name.as_bytes();
            let mut d = vec![
                0x48,
                (3 + p.len() + n.len()) as u8,
                if sv.cfg.video { 0x01 } else { 0x02 },
                p.len() as u8,
            ];
            d.extend_from_slice(p);
            d.push(n.len() as u8);
            d.extend_from_slice(n);
            // EIT schedule and present/following flags, running, free
            s.extend_from_slice(&[
                (sv.cfg.sid >> 8) as u8,
                sv.cfg.sid as u8,
                0xFF,
                0x80 | (d.len() >> 8) as u8,
                d.len() as u8,
            ]);
            s.extend_from_slice(&d);
        }
        section_packets(0x11, &finish_section(s), &mut self.cc_sdt, out);
    }

    fn nit(&mut self, out: &mut Vec<[u8; TS_PACKET]>) {
        let net = self.cfg.network.as_bytes();
        let nid = self.cfg.onid;
        let mut s = vec![
            0x40,
            0xF0,
            0,
            (nid >> 8) as u8,
            nid as u8,
            0xC1,
            0,
            0,
            0xF0 | ((net.len() + 2) >> 8) as u8,
            (net.len() + 2) as u8,
            0x40,
            net.len() as u8,
        ];
        s.extend_from_slice(net);
        let mut lcn = vec![0x83, (4 * self.svcs.len()) as u8];
        for sv in &self.svcs {
            lcn.extend_from_slice(&[
                (sv.cfg.sid >> 8) as u8,
                sv.cfg.sid as u8,
                0xFC | (sv.cfg.lcn >> 8) as u8 & 3,
                sv.cfg.lcn as u8,
            ]);
        }
        let tsl = 6 + lcn.len();
        s.extend_from_slice(&[0xF0 | (tsl >> 8) as u8, tsl as u8]);
        let (ts, on) = (self.cfg.tsid, self.cfg.onid);
        s.extend_from_slice(&[
            (ts >> 8) as u8,
            ts as u8,
            (on >> 8) as u8,
            on as u8,
            0xF0 | (lcn.len() >> 8) as u8,
            lcn.len() as u8,
        ]);
        s.extend_from_slice(&lcn);
        section_packets(0x10, &finish_section(s), &mut self.cc_nit, out);
    }

    fn event(sid: u16, id: u16, start: i64, dur: u32, running: u8) -> Vec<u8> {
        let title = event_title(sid, start / 1800);
        let text = format!("Test programme at {}", crate::epg::format_utc(start));
        let mut d = vec![
            0x4D,
            (5 + title.len() + text.len()) as u8,
            b'e',
            b'n',
            b'g',
            title.len() as u8,
        ];
        d.extend_from_slice(title.as_bytes());
        d.push(text.len() as u8);
        d.extend_from_slice(text.as_bytes());
        d.extend_from_slice(&[0x54, 2, 0x20, 0]); // content: news
        let mut e = vec![(id >> 8) as u8, id as u8];
        e.extend_from_slice(&dvb_time(start));
        e.extend_from_slice(&[bcd(dur / 3600), bcd(dur / 60 % 60), bcd(dur % 60)]);
        e.extend_from_slice(&[(running << 5) | (d.len() >> 8) as u8, d.len() as u8]);
        e.extend_from_slice(&d);
        e
    }

    fn eit_section(&self, tid: u8, sid: u16, sec: u8, last: u8, events: &[Vec<u8>]) -> Vec<u8> {
        let (ts, on) = (self.cfg.tsid, self.cfg.onid);
        let mut s = vec![
            tid,
            0xF0,
            0,
            (sid >> 8) as u8,
            sid as u8,
            0xC1,
            sec,
            last,
            (ts >> 8) as u8,
            ts as u8,
            (on >> 8) as u8,
            on as u8,
            last,
            tid,
        ];
        for e in events {
            s.extend_from_slice(e);
        }
        finish_section(s)
    }

    fn eit_pf(&mut self, out: &mut Vec<[u8; TS_PACKET]>) {
        let slot = self.utc().div_euclid(1800);
        for i in 0..self.svcs.len() {
            let sid = self.svcs[i].cfg.sid;
            for sec in 0..2u8 {
                let start = (slot + sec as i64) * 1800;
                let ev = Self::event(
                    sid,
                    (start / 1800) as u16,
                    start,
                    1800,
                    if sec == 0 { 4 } else { 1 },
                );
                let s = self.eit_section(0x4E, sid, sec, 1, &[ev]);
                section_packets(0x12, &s, &mut self.cc_eit, out);
            }
        }
    }

    fn eit_schedule(&mut self, out: &mut Vec<[u8; TS_PACKET]>) {
        let slot = self.utc().div_euclid(1800);
        for i in 0..self.svcs.len() {
            let sid = self.svcs[i].cfg.sid;
            let evs: Vec<Vec<u8>> = (0..8)
                .map(|k| {
                    let start = (slot + k) * 1800;
                    Self::event(sid, (start / 1800) as u16, start, 1800, 0)
                })
                .collect();
            let s = self.eit_section(0x50, sid, 0, 0, &evs);
            section_packets(0x12, &s, &mut self.cc_eit, out);
        }
    }

    fn tdt(&mut self, out: &mut Vec<[u8; TS_PACKET]>) {
        let mut s = vec![0x70, 0x70, 5];
        s.extend_from_slice(&dvb_time(self.utc()));
        section_packets(0x14, &s, &mut self.cc_tdt, out);
    }
}

fn bcd(v: u32) -> u8 {
    (((v / 10) % 10) << 4 | (v % 10)) as u8
}

/// MJD + BCD UTC (EN 300 468 Annex C), 5 bytes.
pub fn dvb_time(t: i64) -> [u8; 5] {
    let mjd = (t.div_euclid(86400) + 40587) as u16;
    let s = t.rem_euclid(86400) as u32;
    [
        (mjd >> 8) as u8,
        mjd as u8,
        bcd(s / 3600),
        bcd(s / 60 % 60),
        bcd(s % 60),
    ]
}

/// The H.264 access units of the video PID: captions in SEI, and pictures with the `video` feature.
struct VideoGen {
    sid: u16,
    n: u64,
    #[cfg(feature = "video")]
    enc: Option<openh264::encoder::Encoder>,
}

impl VideoGen {
    fn new(sid: u16) -> Self {
        VideoGen {
            sid,
            n: 0,
            #[cfg(feature = "video")]
            enc: openh264::encoder::Encoder::new().ok(),
        }
    }

    fn access_unit(&mut self, t: f64) -> Vec<u8> {
        let mut au = vec![0, 0, 0, 1, 0x09, 0xF0]; // access unit delimiter
        // a CEA-608 pop-on caption every 2 s (sent with the first picture of each 2 s span)
        let k = (t / 2.0).floor() as u64;
        if (t - k as f64 * 2.0) < 0.2 {
            let text = format!("CAPTION {k}");
            let mut pairs = vec![
                (0x14, 0x20),
                (0x14, 0x20),
                (0x14, 0x2E),
                (0x14, 0x2E),
                (0x14, 0x70),
                (0x14, 0x70),
            ];
            let b = text.as_bytes();
            for c in b.chunks(2) {
                pairs.push((c[0], *c.get(1).unwrap_or(&0)));
            }
            pairs.push((0x14, 0x2F));
            pairs.push((0x14, 0x2F));
            au.extend_from_slice(&cc_sei_nal(&cc608_triplets(&pairs)));
        }
        #[cfg(feature = "video")]
        if let Some(enc) = self.enc.as_mut() {
            let (w, h) = (320usize, 240usize);
            let mut rgb = vec![0u8; w * h * 3];
            let bars: [[u8; 3]; 8] = [
                [255, 255, 255],
                [255, 255, 0],
                [0, 255, 255],
                [0, 255, 0],
                [255, 0, 255],
                [255, 0, 0],
                [0, 0, 255],
                [0, 0, 0],
            ];
            let shift = (self.n as usize * 4 + self.sid as usize * 40) % w;
            for y in 0..h {
                for x in 0..w {
                    let c = bars[((x + shift) % w) * 8 / w];
                    rgb[(y * w + x) * 3..(y * w + x) * 3 + 3].copy_from_slice(&c);
                }
            }
            let yuv = openh264::formats::YUVBuffer::from_rgb8_source(
                openh264::formats::RgbSliceU8::new(&rgb, (w, h)),
            );
            if let Ok(bs) = enc.encode(&yuv) {
                au.extend_from_slice(&bs.to_vec());
            }
        }
        let _ = self.sid;
        self.n += 1;
        au
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::demux::{StreamKind, TsDemux};
    use crate::ts::TsSink;

    #[test]
    fn multiplex_parses() {
        let mut g = TsGen::new(TsGenConfig::default());
        let mut d = TsDemux::new();
        let pk = g.packets_for(3.0);
        for p in &pk {
            assert_eq!(p[0], 0x47);
            d.push_packet(p);
        }
        let sn = d.snapshot();
        assert_eq!(sn.cc_errors, 0);
        assert_eq!(sn.services.len(), 2);
        let s1 = &sn.services[0];
        assert_eq!(
            (s1.id, s1.name.as_str(), s1.provider.as_str(), s1.lcn),
            (1, "OnAir One", "OnAir", 1)
        );
        assert!(
            s1.have_pmt
                && s1
                    .streams
                    .iter()
                    .any(|s| s.kind == StreamKind::Teletext && s.subs.len() == 2)
        );
        assert!(
            s1.streams
                .iter()
                .any(|s| s.kind == StreamKind::Subtitles && s.subs[0].page == 1)
        );
        assert_eq!(sn.network_name, "OnAir test network");
        assert!(sn.utc.starts_with("2026-12-08 00:00:0"), "{}", sn.utc);
        let utc = g.config().start_utc;
        assert_eq!(s1.now, event_title(1, utc / 1800));
        assert_eq!(s1.next, event_title(1, utc / 1800 + 1));
        assert!(d.epg_of(2).len() >= 8);
        assert_eq!(sn.services[1].type_name(), "radio");
    }
}
