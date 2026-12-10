// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal: one ATSC 3.0 station at 6.912 Msamples/s (bootstrap, 8K frames of about 100 ms, one PLP of
//! QPSK 8/15 with 64800-bit codes) that carries the LLS (an SLT of one audio service), the service's SLS (USBD,
//! S-TSID, MPD in a MIME package) and its sound, an MPEG-1 layer II tone in fragmented MP4, delivered by ROUTE over
//! UDP/IPv4/ALP. Optional channel: white noise at a stated SNR, a carrier offset and a sample clock offset. The C++
//! generator (`atsc3_synth*.cpp`) encoded HEVC and AAC with libav at 6.144 Msamples/s; this one makes its own MPEG
//! audio and runs at the US rate.

use crate::alp::{AlpPacket, alp_single};
use crate::bb::make_bb_packet;
use crate::bicm::bicm_for;
use crate::bootstrap::{BOOTSTRAP_RATE, Bootstrap, generate_bootstrap};
use crate::frame::{FramePlp, FrameSetup, build_frame, frame_layout, plp_bicm};
use crate::ip::{LLS_ADDRESS, LLS_PORT, gzip_stored, ip_from_string, make_lls, make_udp_packets};
use crate::receiver::{ATSC3, RATE};
use crate::remux::{mp4_audio_init, mp4_media_segment};
use crate::route::{LctPacket, MimePart, make_multipart, make_route_packet};
use crate::subframe::total_cells;
use crate::sync::resample_exact_rot;
use crate::util::{C32, Noise, c32, expj};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_mode_tvcore::mp2enc::{FRAME_SAMPLES, Mp2ToneEncoder};
use std::collections::VecDeque;

pub const SERVICE_ID: u32 = 1001;
pub const SLS_IP: &str = "239.255.10.1";
pub const SLS_PORT: u16 = 5000;
pub const SRC_IP: &str = "172.16.200.1";
pub const AUDIO_TSI: u32 = 100;
pub const INIT_TOI: u32 = 0xFFFF_FF00;
/// MPEG audio frames per media segment (0.24 s).
pub const SEG_FRAMES: usize = 10;

/// The channel after the transmitter.
#[derive(Clone, Copy, Debug, Default)]
pub struct Channel {
    /// Signal to noise ratio over the whole signal (dB); None: no noise.
    pub snr_db: Option<f64>,
    /// Carrier frequency offset, Hz.
    pub cfo_hz: f64,
    /// Sample clock offset of the receiver, ppm (positive: the receiver's clock is fast).
    pub sro_ppm: f64,
    pub seed: u64,
    /// Silence before the first frame, seconds.
    pub lead_in: f64,
}

pub fn slt_xml() -> String {
    format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<SLT xmlns="tag:atsc.org,2016:XMLSchemas/ATSC3/Delivery/SLT/1.0/" bsid="4660">
  <Service serviceId="{SERVICE_ID}" globalServiceID="urn:onair:test:{SERVICE_ID}" sltSvcSeqNum="0" protected="false" majorChannelNo="5" minorChannelNo="1" serviceCategory="2" shortServiceName="RustyAirSDR 3">
    <BroadcastSvcSignaling slsProtocol="1" slsMajorProtocolVersion="1" slsMinorProtocolVersion="0" slsDestinationIpAddress="{SLS_IP}" slsDestinationUdpPort="{SLS_PORT}" slsSourceIpAddress="{SRC_IP}"/>
  </Service>
</SLT>"#
    )
}

pub fn sls_package() -> Vec<u8> {
    let usbd = format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<BundleDescriptionROUTE xmlns="tag:atsc.org,2016:XMLSchemas/ATSC3/Delivery/ROUTEUSD/1.0/"><UserServiceDescription serviceId="{SERVICE_ID}"><Name lang="en">RustyAirSDR 3</Name><DeliveryMethod><BroadcastAppService><BasePattern>a-</BasePattern></BroadcastAppService></DeliveryMethod></UserServiceDescription></BundleDescriptionROUTE>"#
    );
    let stsid = format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<S-TSID xmlns="tag:atsc.org,2016:XMLSchemas/ATSC3/Delivery/S-TSID/1.0/"><RS dIpAddr="{SLS_IP}" dPort="{SLS_PORT}" sIpAddr="{SRC_IP}"><LS tsi="{AUDIO_TSI}"><SrcFlow rt="true"><ContentInfo><MediaInfo repId="a0" contentType="audio" lang="en"/></ContentInfo><Payload codePoint="8" formatId="1" frag="0" order="true"/></SrcFlow></LS></RS></S-TSID>"#
    );
    let mpd = r#"<?xml version="1.0" encoding="UTF-8"?>
<MPD xmlns="urn:mpeg:dash:schema:mpd:2011" type="dynamic" profiles="urn:mpeg:dash:profile:isoff-live:2011" minBufferTime="PT1S"><Period id="1" start="PT0S"><AdaptationSet contentType="audio" mimeType="audio/mp4" lang="en"><Representation id="a0" codecs="mp4a.6B" bandwidth="128000" audioSamplingRate="48000"><SegmentTemplate timescale="48000" media="a-$Number$.m4s" initialization="a-init.mp4" duration="11520" startNumber="1"/></Representation></AdaptationSet></Period></MPD>"#;
    let part = |ct: &str, loc: &str, body: &str| {
        let mut p = MimePart::default();
        p.headers.insert("content-type".into(), ct.into());
        p.headers.insert("content-location".into(), loc.into());
        p.body = body.as_bytes().to_vec();
        p
    };
    make_multipart(
        &[
            part("application/route-usd+xml", "usbd.xml", &usbd),
            part("application/route-s-tsid+xml", "stsid.xml", &stsid),
            part("application/dash+xml", "mpd.xml", mpd),
        ],
        "rusty-air-sdr-sls",
    )
}

/// The frame of the test signal.
pub fn frame_setup() -> FrameSetup {
    FrameSetup {
        bs: Bootstrap {
            minor_version: 0,
            min_time_to_next: 1,
            bsr_coefficient: 2,
            preamble_structure: 10,
            ..Default::default()
        },
        l1_detail_mode: 2,
        guard_code: 5,
        sp_pattern: 4,
        num_symbols: 72,
        sbs_null_cells: 16,
        ..Default::default()
    }
}

pub fn plp() -> FramePlp {
    FramePlp {
        id: 0,
        fec_type: 1,
        modulation: 0,
        cod: 6,
        bb_packets: Vec::new(),
    }
}

/// What the station sends: the ALP byte stream (with the offsets where packets start), frame by frame.
pub struct Station {
    enc: Mp2ToneEncoder,
    audio: Vec<Vec<u8>>,
    audio_base: u64,
    seq: u32,
    ip_id: u16,
    t: f64,
    stream: VecDeque<u8>,
    stream_base: u64,
    starts: VecDeque<u64>,
    /// The objects sent: (TSI, TOI, data).
    pub sent: Vec<(u32, u32, Vec<u8>)>,
    pub keep_sent: bool,
}

impl Default for Station {
    fn default() -> Self {
        Self::new()
    }
}

impl Station {
    pub fn new() -> Self {
        Station {
            enc: Mp2ToneEncoder::new(440.0, 0.3),
            audio: Vec::new(),
            audio_base: 0,
            seq: 1,
            ip_id: 1,
            t: 0.0,
            stream: VecDeque::new(),
            stream_base: 0,
            starts: VecDeque::new(),
            sent: Vec::new(),
            keep_sent: false,
        }
    }

    fn alp(&mut self, a: &[u8]) {
        if self.stream.len() > 4 << 20 {
            return;
        }
        self.starts
            .push_back(self.stream_base + self.stream.len() as u64);
        self.stream.extend(a.iter().copied());
    }

    fn udp(&mut self, dst: u32, port: u16, payload: &[u8]) {
        let src = ip_from_string(SRC_IP).unwrap_or(0);
        for p in make_udp_packets(src, dst, 50000, port, payload, self.ip_id, 0) {
            let a = alp_single(&AlpPacket {
                ptype: crate::alp::ALP_IPV4,
                data: p,
                ..Default::default()
            });
            self.alp(&a);
        }
        self.ip_id = self.ip_id.wrapping_add(1);
    }

    fn object(&mut self, tsi: u32, toi: u32, cp: u8, data: &[u8]) {
        let dst = ip_from_string(SLS_IP).unwrap_or(0);
        if self.keep_sent && self.sent.len() < 10_000 {
            self.sent.push((tsi, toi, data.to_vec()));
        }
        for (i, c) in data.chunks(1400).enumerate() {
            let p = LctPacket {
                version: 1,
                psi: 2,
                tsi,
                toi,
                code_point: cp,
                start_offset: (i * 1400) as u32,
                transfer_length: Some(data.len() as u64),
                payload: c.to_vec(),
                ..Default::default()
            };
            self.udp(dst, SLS_PORT, &make_route_packet(&p));
        }
    }

    /// The content of `dt` seconds.
    pub fn advance(&mut self, dt: f64) {
        self.udp(LLS_ADDRESS, LLS_PORT, &make_lls(1, 0, 1, &slt_xml()));
        self.object(0, 1, 0, &gzip_stored(&sls_package()));
        self.object(AUDIO_TSI, INIT_TOI, 5, &mp4_audio_init(1, 48000, "eng"));
        self.t += dt;
        while (self.audio_base + self.audio.len() as u64 + 1) as f64 * FRAME_SAMPLES as f64
            / 48000.0
            <= self.t
        {
            self.audio.push(self.enc.frame());
            if self.audio.len() == SEG_FRAMES {
                let samples: Vec<(u32, Vec<u8>)> = self
                    .audio
                    .drain(..)
                    .map(|f| (FRAME_SAMPLES as u32, f))
                    .collect();
                let seg = mp4_media_segment(
                    1,
                    self.seq,
                    self.audio_base * FRAME_SAMPLES as u64,
                    &samples,
                );
                self.object(AUDIO_TSI, self.seq, 8, &seg);
                self.seq += 1;
                self.audio_base += SEG_FRAMES as u64;
            }
        }
    }

    /// Baseband packets of `bytes` bytes, at least one and at most `max`, taken from the stream.
    pub fn bb_packets(&mut self, bytes: usize, max: usize) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        while out.len() < max.max(1) {
            if !out.is_empty() && self.stream.is_empty() {
                break;
            }
            let room = bytes.saturating_sub(2);
            let ptr = self
                .starts
                .iter()
                .find(|&&s| s >= self.stream_base && s < self.stream_base + room as u64)
                .map(|s| (s - self.stream_base) as usize);
            self.stream.make_contiguous();
            let (pk, used) = make_bb_packet(bytes, self.stream.as_slices().0, ptr);
            self.stream.drain(..used);
            self.stream_base += used as u64;
            while self.starts.front().is_some_and(|&s| s < self.stream_base) {
                self.starts.pop_front();
            }
            out.push(pk);
        }
        out
    }
}

/// Converts the rate of a stream by a fixed ratio (the sample clock offset of the channel).
struct StreamResampler {
    ratio: f64,
    buf: Vec<C32>,
    base: f64,
    pos: f64,
}

impl StreamResampler {
    fn push(&mut self, x: &[C32], out: &mut Vec<C32>) {
        self.buf.extend_from_slice(x);
        let half = 20.0;
        let end = self.base + self.buf.len() as f64 - half;
        if self.pos >= end {
            return;
        }
        let i0 = ((self.pos - self.base - half).floor()).max(0.0);
        let slice = &self.buf[i0 as usize..];
        let step = 1.0 / self.ratio;
        let n = ((end - self.pos) / step).floor() as usize;
        let y = resample_exact_rot(slice, 1.0, self.ratio, 0.0, 0.0, self.pos - self.base - i0);
        out.extend_from_slice(&y[..n.min(y.len())]);
        self.pos += n as f64 * step;
        let keep_from = ((self.pos - self.base - 2.0 * half).floor()).max(0.0) as usize;
        self.buf.drain(..keep_from.min(self.buf.len()));
        self.base += keep_from as f64;
    }
}

/// The generator.
pub struct Atsc3Gen {
    pub station: Station,
    ch: Channel,
    noise: Noise,
    queue: VecDeque<C32>,
    bs_samples: Vec<C32>,
    resampler: Option<StreamResampler>,
    n_out: u64,
    sigma: Option<f32>,
    frames: u64,
}

impl Atsc3Gen {
    pub fn new(ch: Channel) -> Self {
        let fs = frame_setup();
        let bs = generate_bootstrap(&fs.bs);
        let mut bs_samples = resample_exact_rot(&bs, BOOTSTRAP_RATE, RATE, 0.0, 0.0, 0.0);
        bs_samples.resize(
            (bs.len() as f64 * RATE / BOOTSTRAP_RATE).round() as usize,
            c32(0.0, 0.0),
        );
        let mut g = Atsc3Gen {
            station: Station::new(),
            ch,
            noise: Noise::new(ch.seed ^ 0x5DEECE66D),
            queue: VecDeque::new(),
            bs_samples,
            resampler: (ch.sro_ppm != 0.0).then(|| StreamResampler {
                ratio: 1.0 + ch.sro_ppm * 1e-6,
                buf: Vec::new(),
                base: 0.0,
                pos: 0.0,
            }),
            n_out: 0,
            sigma: None,
            frames: 0,
        };
        let lead = (ch.lead_in.max(0.0) * RATE) as usize;
        g.channel(vec![c32(0.0, 0.0); lead]);
        g
    }

    /// One frame of samples (before the channel).
    pub fn frame_samples(&mut self) -> Vec<C32> {
        let fs = frame_setup();
        let mut p = plp();
        let Some(bicm) = plp_bicm(&p).and_then(bicm_for) else {
            return Vec::new();
        };
        let cap = frame_layout(&fs, std::slice::from_ref(&p))
            .map(|(_, _, sp, prefix)| (total_cells(&sp, prefix) - prefix) / bicm.cells())
            .unwrap_or(1);
        let len = self.bs_samples.len()
            + crate::frame::frame_length_samples(
                &fs.bs,
                &frame_layout(&fs, std::slice::from_ref(&p))
                    .map(|x| x.0)
                    .unwrap_or_default(),
                &frame_layout(&fs, std::slice::from_ref(&p))
                    .map(|x| x.1)
                    .unwrap_or_default(),
            );
        self.station.advance(len as f64 / RATE);
        p.bb_packets = self.station.bb_packets(bicm.k_payload() / 8, cap);
        let Some((x, _)) = build_frame(&fs, std::slice::from_ref(&p)) else {
            return Vec::new();
        };
        let mut out = self.bs_samples.clone();
        out.extend(x);
        self.frames += 1;
        out
    }

    fn channel(&mut self, x: Vec<C32>) {
        let x = match &mut self.resampler {
            Some(r) => {
                let mut y = Vec::with_capacity(x.len() + 64);
                r.push(&x, &mut y);
                y
            }
            None => x,
        };
        let w = 2.0 * std::f64::consts::PI * self.ch.cfo_hz / RATE;
        for v in x {
            let mut s = v;
            if self.ch.cfo_hz != 0.0 {
                s *= expj((w * self.n_out as f64).rem_euclid(2.0 * std::f64::consts::PI));
            }
            if let Some(sg) = self.sigma {
                s += c32(self.noise.gauss() * sg, self.noise.gauss() * sg);
            }
            self.n_out += 1;
            self.queue.push_back(s);
        }
    }

    fn more(&mut self) {
        let x = self.frame_samples();
        if x.is_empty() {
            self.channel(vec![c32(0.0, 0.0); 100_000]);
            return;
        }
        if self.sigma.is_none()
            && let Some(snr) = self.ch.snr_db
        {
            let p = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / x.len() as f64;
            self.sigma = Some((p / 10f64.powf(snr / 10.0) / 2.0).sqrt() as f32);
        }
        self.channel(x);
    }

    pub fn frames(&self) -> u64 {
        self.frames
    }
}

impl Generator for Atsc3Gen {
    fn mode(&self) -> ModeId {
        ATSC3
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            while self.queue.is_empty() {
                self.more();
            }
            *o = self.queue.pop_front().unwrap_or_default();
        }
    }
}
