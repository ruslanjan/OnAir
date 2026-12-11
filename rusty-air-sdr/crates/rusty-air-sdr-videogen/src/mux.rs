// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The transport stream of the generator (ISO/IEC 13818-1): one programme with a video stream and 0 to 4 audio
//! streams at a constant mux rate. PAT and PMT go out 10 times a second, the SDT twice, the PCR (on the video PID)
//! every 40 ms; null packets fill the rest. The time of the stream is the number of packets sent, so the PCR is
//! exact whatever the speed of the computer.
use rusty_air_sdr_mode_tvcore::ts::{TS_PACKET, finish_section, make_pes, pes_packets, section_packets};
use std::collections::VecDeque;

/// The PCR runs this far ahead of the presentation times (seconds): room for a large I-picture.
pub const MUX_DELAY: f64 = 0.7;
const PCR_PERIOD: f64 = 0.04;
const PAT_PERIOD: f64 = 0.1;
const SDT_PERIOD: f64 = 0.5;

#[derive(Clone, Debug, PartialEq)]
pub struct MuxConfig {
    /// The total rate, bit/s.
    pub mux_bps: f64,
    pub service_id: u16,
    pub pmt_pid: u16,
    pub video_pid: u16,
    /// One PID per audio track.
    pub audio_pids: Vec<u16>,
    pub service_name: String,
    pub provider: String,
}

/// DVB text: plain for ASCII, else UTF-8 with its marker (EN 300 468 annex A); at most 60 bytes.
fn dvb_text(s: &str) -> Vec<u8> {
    let mut end = s.len().min(60);
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    let s = &s[..end];
    let mut v = Vec::with_capacity(s.len() + 1);
    if !s.is_ascii() {
        v.push(0x15);
    }
    v.extend_from_slice(s.as_bytes());
    v
}

pub struct Mux {
    cfg: MuxConfig,
    /// Packets sent.
    count: u64,
    /// Video PES packets and how far each is sent.
    video: VecDeque<(Vec<u8>, usize)>,
    audio: VecDeque<[u8; TS_PACKET]>,
    psi: VecDeque<[u8; TS_PACKET]>,
    cc_video: u8,
    cc_audio: Vec<u8>,
    cc_pat: u8,
    cc_pmt: u8,
    cc_sdt: u8,
    next_pcr: f64,
    next_pat: f64,
    next_sdt: f64,
    /// Null packets sent (for the tests and the status line).
    pub nulls: u64,
}

impl Mux {
    pub fn new(cfg: MuxConfig) -> Self {
        Mux {
            cc_audio: vec![0; cfg.audio_pids.len()],
            cfg,
            count: 0,
            video: VecDeque::new(),
            audio: VecDeque::new(),
            psi: VecDeque::new(),
            cc_video: 0,
            cc_pat: 0,
            cc_pmt: 0,
            cc_sdt: 0,
            next_pcr: 0.0,
            next_pat: 0.0,
            next_sdt: 0.0,
            nulls: 0,
        }
    }

    /// The time of the stream in seconds: what the packets sent so far take at the mux rate.
    pub fn time(&self) -> f64 {
        self.count as f64 * (TS_PACKET * 8) as f64 / self.cfg.mux_bps
    }

    /// Bytes of video that wait to be sent.
    pub fn video_waiting(&self) -> usize {
        self.video.iter().map(|(d, pos)| d.len() - pos).sum()
    }

    /// A coded picture to show at `t` seconds of the stream.
    pub fn push_video(&mut self, es: &[u8], t: f64) {
        self.video
            .push_back((make_pes(0xE0, Some(t + MUX_DELAY), es, true), 0));
    }

    /// Whole audio frames of track `track`; the first one is heard at `t` seconds of the stream.
    pub fn push_audio(&mut self, track: usize, frames: &[u8], t: f64) {
        let Some(pid) = self.cfg.audio_pids.get(track).copied() else {
            return;
        };
        let pes = make_pes(0xC0 + track as u8, Some(t + MUX_DELAY), frames, false);
        let mut out = Vec::new();
        pes_packets(pid, &pes, &mut self.cc_audio[track], None, &mut out);
        self.audio.extend(out);
    }

    fn tables(&mut self, sdt: bool) {
        let c = &self.cfg;
        let sid = [(c.service_id >> 8) as u8, c.service_id as u8];
        let mut out = Vec::new();
        // PAT: transport stream 1, one programme
        let mut s = vec![0x00, 0xB0, 0, 0, 1, 0xC1, 0, 0, sid[0], sid[1]];
        s.extend_from_slice(&[0xE0 | (c.pmt_pid >> 8) as u8, c.pmt_pid as u8]);
        section_packets(0, &finish_section(s), &mut self.cc_pat, &mut out);
        // PMT: the PCR is on the video PID; MPEG-2 video (0x02) and MPEG-1 audio (0x03)
        let pid = |p: u16| [0xE0 | (p >> 8) as u8, p as u8];
        let mut s = vec![0x02, 0xB0, 0, sid[0], sid[1], 0xC1, 0, 0];
        s.extend_from_slice(&pid(c.video_pid));
        s.extend_from_slice(&[0xF0, 0]);
        s.push(0x02);
        s.extend_from_slice(&pid(c.video_pid));
        s.extend_from_slice(&[0xF0, 0]);
        for a in &c.audio_pids {
            s.push(0x03);
            s.extend_from_slice(&pid(*a));
            s.extend_from_slice(&[0xF0, 0]);
        }
        section_packets(c.pmt_pid, &finish_section(s), &mut self.cc_pmt, &mut out);
        if sdt {
            // SDT of this transport stream: a digital television service that is running
            let (p, n) = (dvb_text(&c.provider), dvb_text(&c.service_name));
            let mut d = vec![0x48, (3 + p.len() + n.len()) as u8, 0x01, p.len() as u8];
            d.extend_from_slice(&p);
            d.push(n.len() as u8);
            d.extend_from_slice(&n);
            let mut s = vec![
                0x42, 0xF0, 0, 0, 1, 0xC1, 0, 0, 0, 1, 0xFF, sid[0], sid[1], 0xFC,
            ];
            s.extend_from_slice(&[0x80 | (d.len() >> 8) as u8, d.len() as u8]);
            s.extend_from_slice(&d);
            section_packets(0x11, &finish_section(s), &mut self.cc_sdt, &mut out);
        }
        self.psi.extend(out);
    }

    /// The next video packet, with the PCR when `pcr` is given. Without video data a PCR goes out alone.
    fn video_packet(&mut self, pcr: Option<f64>) -> Option<[u8; TS_PACKET]> {
        let mut p = [0xFFu8; TS_PACKET];
        let pid = self.cfg.video_pid;
        p[0] = 0x47;
        p[1] = (pid >> 8) as u8 & 0x1F;
        p[2] = pid as u8;
        let mut af: Vec<u8> = Vec::new(); // the adaptation field after its length byte
        if let Some(t) = pcr {
            let ticks = (t * 27e6).round() as u64;
            let (base, ext) = ((ticks / 300) & ((1 << 33) - 1), ticks % 300);
            af.extend_from_slice(&[
                0x10,
                (base >> 25) as u8,
                (base >> 17) as u8,
                (base >> 9) as u8,
                (base >> 1) as u8,
                ((base & 1) << 7) as u8 | 0x7E | (ext >> 8) as u8,
                ext as u8,
            ]);
        }
        let Some((data, pos)) = self.video.front_mut() else {
            pcr?;
            p[3] = 0x20 | (self.cc_video.wrapping_sub(1) & 15); // adaptation field only: the counter stays
            p[4] = 183;
            p[5..5 + af.len()].copy_from_slice(&af);
            return Some(p);
        };
        if *pos == 0 {
            p[1] |= 0x40;
        }
        let left = data.len() - *pos;
        let room = if af.is_empty() {
            184
        } else {
            184 - 1 - af.len()
        };
        let n = left.min(room);
        if n == 184 {
            p[3] = 0x10 | self.cc_video;
        } else {
            // an adaptation field of 184 - n bytes with its length byte; stuffing is 0xFF
            p[3] = 0x30 | self.cc_video;
            let total = 184 - n;
            p[4] = (total - 1) as u8;
            if total > 1 {
                if af.is_empty() {
                    p[5] = 0;
                } else {
                    p[5..5 + af.len()].copy_from_slice(&af);
                }
            }
        }
        p[TS_PACKET - n..].copy_from_slice(&data[*pos..*pos + n]);
        *pos += n;
        self.cc_video = (self.cc_video + 1) & 15;
        if *pos >= data.len() {
            self.video.pop_front();
        }
        Some(p)
    }

    fn one(&mut self, out: &mut Vec<u8>) {
        let t = self.time();
        if t >= self.next_pat {
            let sdt = t >= self.next_sdt;
            self.tables(sdt);
            self.next_pat += PAT_PERIOD;
            if sdt {
                self.next_sdt += SDT_PERIOD;
            }
        }
        let p = if let Some(p) = self.psi.pop_front() {
            p
        } else if t >= self.next_pcr {
            self.next_pcr = (self.next_pcr + PCR_PERIOD).max(t + PCR_PERIOD / 2.0);
            self.video_packet(Some(t)).unwrap_or([0xFF; TS_PACKET])
        } else if let Some(p) = self.audio.pop_front() {
            p
        } else if let Some(p) = self.video_packet(None) {
            p
        } else {
            self.nulls += 1;
            let mut p = [0xFFu8; TS_PACKET];
            p[..4].copy_from_slice(&[0x47, 0x1F, 0xFF, 0x10]);
            p
        };
        out.extend_from_slice(&p);
        self.count += 1;
    }

    /// Appends the packets of the stream up to `t` seconds.
    pub fn run_until(&mut self, t: f64, out: &mut Vec<u8>) {
        while self.time() < t {
            self.one(out);
        }
    }

    /// Appends packets until everything that waits is sent (at most `max_seconds` more).
    pub fn flush(&mut self, max_seconds: f64, out: &mut Vec<u8>) {
        let end = self.time() + max_seconds;
        while (!self.video.is_empty() || !self.audio.is_empty()) && self.time() < end {
            self.one(out);
        }
    }
}
