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
            network: "RustyAirSDR test network".into(),
            provider: "RustyAirSDR".into(),
            services: vec![
                GenService {
                    sid: 1,
                    name: "RustyAirSDR One".into(),
                    lcn: 1,
                    tone_hz: 400.0,
                    video: true,
                    teletext: true,
                    dvb_subtitles: true,
                },
                GenService {
                    sid: 2,
                    name: "RustyAirSDR Two".into(),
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

mod ts_gen;

#[cfg(test)]
mod tests;
