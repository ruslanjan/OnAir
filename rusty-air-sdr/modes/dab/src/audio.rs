// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The audio of the selected sub-channel (port of `DabAudio` in `core/src/dab/dab_audio.cpp`): DAB+ superframes (TS 102 563: five logical frames,
//! Reed-Solomon (120, 110) over the byte-interleaved code words, the Fire code, the access unit table and the CRC of each access unit) decoded with
//! `rusty_aac` (AAC-LC with the 960 sample transform, SBR and PS); DAB MPEG-1 / MPEG-2 layer II frames decoded with `symphonia`. Out: 48 kHz stereo.
//! The PAD of both goes to the `PadDecoder`.

use crate::fec::{crc16, fire_code, rs_decode};
use crate::pad::PadDecoder;
use rusty_air_sdr_dsp::AudioResampler;
use std::collections::VecDeque;
use symphonia::core::audio::{Channels, Position};
use symphonia::core::codecs::audio::well_known::CODEC_ID_MP2;
use symphonia::core::codecs::audio::{
    AudioCodecParameters, AudioDecoder as SymDecoder, AudioDecoderOptions,
};
use symphonia::core::packet::Packet;
use symphonia::core::units::{Duration, Timestamp};
use symphonia::default::codecs::MpaDecoder;

pub const OUT_RATE: u32 = 48_000;

/// What the DAB+ superframe header says (TS 102 563 clause 5.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AacParams {
    pub dac48: bool,
    pub sbr: bool,
    pub stereo: bool,
    pub ps: bool,
}

impl AacParams {
    pub fn from_header(h: u8) -> Self {
        AacParams {
            dac48: h & 0x40 != 0,
            sbr: h & 0x20 != 0,
            stereo: h & 0x10 != 0,
            ps: h & 0x08 != 0,
        }
    }

    pub fn profile(&self) -> &'static str {
        match (self.sbr, self.ps) {
            (true, true) => "HE-AAC v2",
            (true, false) => "HE-AAC",
            _ => "AAC-LC",
        }
    }

    /// Access units per superframe.
    pub fn units(&self) -> usize {
        match (self.dac48, self.sbr) {
            (true, true) => 3,
            (true, false) => 6,
            (false, true) => 2,
            (false, false) => 4,
        }
    }

    /// The AudioSpecificConfig (ISO/IEC 14496-3) with the 960 sample frame flag, explicit hierarchical SBR / PS signalling.
    pub fn asc(&self) -> Vec<u8> {
        let out_rate = if self.dac48 { 48_000 } else { 32_000 };
        let core = if self.sbr { out_rate / 2 } else { out_rate };
        let idx = |hz: u32| -> u32 {
            match hz {
                48_000 => 3,
                32_000 => 5,
                24_000 => 6,
                _ => 8,
            }
        };
        let chan = if self.stereo && !self.ps { 2 } else { 1 };
        let mut v = 0u64;
        let mut bits = 0;
        let mut put = |x: u32, n: u32| {
            v = (v << n) | (x as u64 & ((1 << n) - 1));
            bits += n;
        };
        if !self.sbr {
            put(2, 5);
            put(idx(core), 4);
            put(chan, 4);
        } else {
            put(if self.ps { 29 } else { 5 }, 5);
            put(idx(core), 4);
            put(chan, 4);
            put(idx(core * 2), 4);
            put(2, 5);
        }
        put(1, 1); // frameLengthFlag: 960
        put(0, 1); // dependsOnCoreCoder
        put(0, 1); // extensionFlag
        let nbytes = bits.div_ceil(8) as usize;
        v <<= nbytes as u32 * 8 - bits;
        (0..nbytes)
            .map(|i| (v >> (8 * (nbytes - 1 - i))) as u8)
            .collect()
    }
}

#[derive(Clone, Debug, Default)]
pub struct AudioStats {
    pub superframes_ok: u64,
    pub superframes_bad: u64,
    pub au_ok: u64,
    pub au_bad: u64,
    pub rs_corrected: u64,
    pub mp2_frames: u64,
    pub decode_errors: u64,
    pub codec: String,
}

pub struct AudioDecoder {
    dab_plus: bool,
    frames: VecDeque<Vec<u8>>,
    synced: bool,
    since: u32,
    consec_bad: u32,
    aac: Option<(u8, rusty_aac::AacDecoder)>,
    mp2: Option<(u32, Box<dyn SymDecoder>)>,
    mp2buf: Vec<u8>,
    scratch: Vec<f32>,
    rs_rate: u32,
    rs: Vec<AudioResampler>,
    planes: [Vec<f32>; 2],
    res: [Vec<f32>; 2],
    pub pad: PadDecoder,
    /// Decoded 48 kHz stereo, interleaved.
    pub out: Vec<f32>,
    pub stats: AudioStats,
    /// The header of the last good superframe.
    pub params: Option<AacParams>,
}

impl AudioDecoder {
    pub fn new(dab_plus: bool) -> Self {
        AudioDecoder {
            dab_plus,
            frames: VecDeque::new(),
            synced: false,
            since: 0,
            consec_bad: 0,
            aac: None,
            mp2: None,
            mp2buf: Vec::new(),
            scratch: Vec::new(),
            rs_rate: 0,
            rs: Vec::new(),
            planes: [Vec::new(), Vec::new()],
            res: [Vec::new(), Vec::new()],
            pad: PadDecoder::new(),
            out: Vec::new(),
            stats: AudioStats {
                codec: if dab_plus {
                    "DAB+".into()
                } else {
                    "MP2".into()
                },
                ..Default::default()
            },
            params: None,
        }
    }

    /// The decoder lost the stream (a gap longer than the de-interleaver bridges).
    pub fn flush(&mut self) {
        self.frames.clear();
        self.synced = false;
        self.since = 0;
        self.mp2buf.clear();
    }

    /// One 24 ms logical frame of the sub-channel (`erased`: most of it was lost).
    pub fn push(&mut self, frame: &[u8], erased: bool) {
        if self.dab_plus {
            self.push_plus(frame, erased);
        } else {
            self.push_mp2(frame, erased);
        }
        // bounded: the caller takes `out` after every block
        if self.out.len() > 48_000 * 2 * 4 {
            let cut = self.out.len() - 48_000 * 2 * 4;
            self.out.drain(..cut);
        }
    }

    fn push_plus(&mut self, frame: &[u8], erased: bool) {
        self.frames.push_back(if erased {
            vec![0; frame.len()]
        } else {
            frame.to_vec()
        });
        if self.frames.len() > 5 {
            self.frames.pop_front();
        }
        if self.frames.len() < 5 {
            return;
        }
        if self.synced {
            self.since += 1;
            if self.since < 5 {
                return;
            }
        }
        let ok = self.superframe();
        if ok {
            self.stats.superframes_ok += 1;
            self.synced = true;
            self.since = 0;
            self.consec_bad = 0;
        } else if self.synced {
            self.stats.superframes_bad += 1;
            self.since = 0;
            self.consec_bad += 1;
            if self.consec_bad >= 8 {
                self.synced = false;
                self.consec_bad = 0;
            }
        }
    }

    fn superframe(&mut self) -> bool {
        let fb = self.frames[0].len();
        if self.frames.iter().any(|f| f.len() != fb) {
            return false;
        }
        let total = fb * 5;
        let n = total / 120;
        if !total.is_multiple_of(120) || !(1..=24).contains(&n) {
            return false;
        }
        let sf: Vec<u8> = self.frames.iter().flatten().copied().collect();
        let mut payload = vec![0u8; n * 110];
        let mut corrected = 0;
        for i in 0..n {
            let mut cw = [0u8; 120];
            for (j, c) in cw.iter_mut().enumerate() {
                *c = sf[j * n + i];
            }
            if let Some(c) = rs_decode(&mut cw) {
                corrected += c;
            }
            for j in 0..110 {
                payload[j * n + i] = cw[j];
            }
        }
        if fire_code(&payload[2..11]) != u16::from_be_bytes([payload[0], payload[1]]) {
            return false;
        }
        let hdr = payload[2];
        let p = AacParams::from_header(hdr);
        if p.ps && !p.sbr {
            return false;
        }
        let nau = p.units();
        const FIRST: [usize; 7] = [0, 0, 5, 6, 8, 0, 11];
        let mut starts = vec![FIRST[nau]];
        for k in 0..nau - 1 {
            let bit = 12 * k;
            let byte = 3 + bit / 8;
            let v = if bit % 8 == 0 {
                ((payload[byte] as usize) << 4) | (payload[byte + 1] as usize >> 4)
            } else {
                (((payload[byte] & 0x0F) as usize) << 8) | payload[byte + 1] as usize
            };
            starts.push(v);
        }
        starts.push(payload.len());
        if starts.windows(2).any(|w| w[1] <= w[0]) || starts[nau] > payload.len() {
            return false;
        }
        self.stats.rs_corrected += corrected as u64;
        self.params = Some(p);
        let key = hdr & 0x7F;
        if self.aac.as_ref().map(|a| a.0) != Some(key) {
            self.aac = rusty_aac::AacDecoder::with_config_bytes(&p.asc())
                .ok()
                .map(|d| (key, d));
            self.stats.codec = format!("DAB+ {}", p.profile());
        }
        for k in 0..nau {
            let au = &payload[starts[k]..starts[k + 1]];
            if au.len() >= 3
                && crc16(&au[..au.len() - 2])
                    == u16::from_be_bytes([au[au.len() - 2], au[au.len() - 1]])
            {
                self.stats.au_ok += 1;
                let au = &au[..au.len() - 2];
                self.pad.access_unit(au);
                let dec = self.aac.as_mut().map(|a| a.1.decode(au, None));
                match dec {
                    Some(Ok(pcm)) => {
                        let (rate, ch) = (pcm.sample_rate, pcm.channels as usize);
                        self.scratch = pcm.samples;
                        self.emit(rate, ch);
                    }
                    _ => self.stats.decode_errors += 1,
                }
            } else {
                self.stats.au_bad += 1;
            }
        }
        true
    }

    /// Frame length of an MPEG audio layer II header (0 when it is none).
    fn mp2_len(p: &[u8]) -> usize {
        if p.len() < 4 || p[0] != 0xFF || (p[1] & 0xE0) != 0xE0 {
            return 0;
        }
        let (ver, layer, bi, si, pad) = (
            (p[1] >> 3) & 3,
            (p[1] >> 1) & 3,
            p[2] >> 4,
            (p[2] >> 2) & 3,
            (p[2] >> 1) & 1,
        );
        if layer != 2 || ver == 1 || bi == 0 || bi == 15 || si == 3 {
            return 0;
        }
        const BR1: [usize; 15] = [
            0, 32, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 384,
        ];
        const BR2: [usize; 15] = [0, 8, 16, 24, 32, 40, 48, 56, 64, 80, 96, 112, 128, 144, 160];
        const SR: [usize; 3] = [44100, 48000, 32000];
        let sr = SR[si as usize]
            / if ver == 3 {
                1
            } else if ver == 2 {
                2
            } else {
                4
            };
        let br = if ver == 3 {
            BR1[bi as usize]
        } else {
            BR2[bi as usize]
        };
        144 * br * 1000 / sr + pad as usize
    }

    fn push_mp2(&mut self, frame: &[u8], erased: bool) {
        if erased {
            self.mp2buf.clear();
            return;
        }
        if !self.mp2buf.is_empty() {
            // the second half of a 24 kHz frame (48 ms)
            let mut f = std::mem::take(&mut self.mp2buf);
            f.extend_from_slice(frame);
            self.decode_mp2(&f);
            return;
        }
        let l = Self::mp2_len(frame);
        if l == 2 * frame.len() {
            self.mp2buf = frame.to_vec();
            return;
        }
        if l == 0 {
            self.stats.decode_errors += 1;
            return;
        }
        self.decode_mp2(frame);
    }

    fn decode_mp2(&mut self, f: &[u8]) {
        let l = Self::mp2_len(f);
        if l == 0 || l > f.len() {
            self.stats.decode_errors += 1;
            return;
        }
        let f = &f[..l];
        self.pad.mp2_frame(f);
        let ver = (f[1] >> 3) & 3;
        let rate = if ver == 3 { 48_000 } else { 24_000 };
        let mono = (f[3] >> 6) == 3;
        let key = rate + mono as u32;
        if self.mp2.as_ref().map(|m| m.0) != Some(key) {
            let mut p = AudioCodecParameters::new();
            p.codec = CODEC_ID_MP2;
            p.sample_rate = Some(rate);
            p.channels = Some(if mono {
                Channels::Positioned(Position::FRONT_CENTER)
            } else {
                Channels::Positioned(Position::FRONT_LEFT | Position::FRONT_RIGHT)
            });
            self.mp2 = MpaDecoder::try_new(&p, &AudioDecoderOptions::default())
                .ok()
                .map(|d| (key, Box::new(d) as Box<dyn SymDecoder>));
            self.stats.codec = "DAB MP2".into();
        }
        let Some((_, dec)) = self.mp2.as_mut() else {
            return;
        };
        let pkt = Packet::new(0, Timestamp::new(0), Duration::new(0), f.to_vec());
        let (rate, ch) = match dec.decode(&pkt) {
            Ok(buf) => {
                let rate = buf.spec().rate();
                let ch = buf.spec().channels().count();
                buf.copy_to_vec_interleaved::<f32>(&mut self.scratch);
                (rate, ch)
            }
            Err(_) => {
                self.stats.decode_errors += 1;
                return;
            }
        };
        self.stats.mp2_frames += 1;
        self.emit(rate, ch);
    }

    /// `scratch` (interleaved, `ch` channels at `rate`) to 48 kHz stereo in `out`.
    fn emit(&mut self, rate: u32, ch: usize) {
        if ch == 0 || !(8_000..=96_000).contains(&rate) {
            return;
        }
        for p in self.planes.iter_mut() {
            p.clear();
        }
        let clean = |v: f32| {
            if v.is_finite() {
                v.clamp(-1.0, 1.0)
            } else {
                0.0
            }
        };
        for f in self.scratch.chunks_exact(ch) {
            self.planes[0].push(clean(f[0]));
            self.planes[1].push(clean(f[if ch > 1 { 1 } else { 0 }]));
        }
        if rate == OUT_RATE {
            for i in 0..self.planes[0].len() {
                self.out.push(self.planes[0][i]);
                self.out.push(self.planes[1][i]);
            }
            return;
        }
        if self.rs_rate != rate {
            self.rs_rate = rate;
            self.rs = (0..2)
                .map(|_| AudioResampler::new(rate as f64, OUT_RATE as f64))
                .collect();
        }
        for c in 0..2 {
            self.rs[c].process(&self.planes[c], &mut self.res[c]);
        }
        let n = self.res[0].len().min(self.res[1].len());
        for i in 0..n {
            self.out.push(self.res[0][i]);
            self.out.push(self.res[1][i]);
        }
    }
}
