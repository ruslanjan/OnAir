// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DRM test signal: a DRM30 transmitter (robustness modes A to D) and a DRM+ one (mode E, 100 kHz) as complex baseband at 192 kHz, with
//! the FAC, an SDC (multiplex, audio, label, language and country, time, application information), an audio stream of pattern frames in AAC
//! super frames with a text message, and (modes A to D) a packet mode MOT slide show. Noise, a carrier offset and a sample clock offset can be
//! added. Nothing is transmitted: the samples only exist in memory.
use crate::audio::XhePacker;
use crate::defs::*;
use crate::fec::{MlcCode, MlcParams, interleave_perm, qam_norm, scramble};
use crate::msg::*;
use num_complex::Complex32;
use rusty_air_sdr_core::{Generator, ModeId};
use rusty_air_sdr_drm::fac::FacInfo;
use rusty_air_sdr_drm::sdc::{SdcAudio, SdcMux, SdcTime};
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

/// The output rate of the generator (and the input rate of the receiver).
pub const RATE: f64 = 192_000.0;
/// Samples per T (1/12000 s) at 192 kHz.
pub const SPT: usize = 16;

/// What the transmitter sends.
#[derive(Clone, Debug)]
pub struct TxConfig {
    pub mode: usize,
    pub occupancy: i32,
    /// 16 or 64; mode E 4 or 16.
    pub msc_qam: i32,
    pub prot_b: i32,
    pub long_interleave: bool,
    pub sdc_mode: i32,
    pub label: String,
    pub service_id: u32,
    pub language: i32,
    pub language3: String,
    pub country2: String,
    pub programme_type: i32,
    /// 0 AAC (pattern frames), 3 xHE-AAC (pattern access units).
    pub audio_coding: i32,
    pub audio_rate_hz: i32,
    pub text: Option<String>,
    pub year: i32,
    pub month: i32,
    pub day: i32,
    pub hour: i32,
    pub minute: i32,
    pub seed: u32,
    /// A MOT slide show in packet mode next to the audio (modes A to D).
    pub slideshow: bool,
    pub data_packets: usize,
    pub data_packet_len: usize,
    pub data_label: String,
}

impl Default for TxConfig {
    fn default() -> Self {
        TxConfig {
            mode: MODE_B,
            occupancy: 3,
            msc_qam: 64,
            prot_b: 1,
            long_interleave: true,
            sdc_mode: 0,
            label: "RustyAirSDR DRM".into(),
            service_id: 0xE12345,
            language: 5,
            language3: "eng".into(),
            country2: "ae".into(),
            programme_type: 10,
            audio_coding: 0,
            audio_rate_hz: 24000,
            text: Some("RustyAirSDR DRM test signal".into()),
            year: 2026,
            month: 10,
            day: 6,
            hour: 12,
            minute: 0,
            seed: 1,
            slideshow: true,
            data_packets: 8,
            data_packet_len: 45,
            data_label: "RustyAirSDR Slides".into(),
        }
    }
}

impl TxConfig {
    /// The DRM+ test signal.
    pub fn drm_plus() -> Self {
        TxConfig {
            mode: MODE_E,
            occupancy: 0,
            msc_qam: 16,
            prot_b: 2,
            label: "RustyAirSDR DRM+".into(),
            slideshow: false,
            ..TxConfig::default()
        }
    }
}

/// A small deterministic PRNG (xorshift64*).
#[derive(Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// A complex Gaussian sample of variance `var` (both parts together).
    pub fn gauss(&mut self, var: f64) -> Complex32 {
        let u1 = self.uniform().max(1e-300);
        let u2 = self.uniform();
        let r = (-var * u1.ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * u2;
        Complex32::new((r * a.cos()) as f32, (r * a.sin()) as f32)
    }
}

/// The pattern frames of audio super frame `index`: frames of a known pseudo random content whose first 4 bytes carry the super frame number,
/// the frame number and 0xA5, and a CRC byte over those 4 bytes.
pub fn pattern_frames(seed: u32, index: u64, n: usize, payload: usize) -> (Vec<Vec<u8>>, Vec<u8>) {
    let mut rng = Rng::new((seed as u64) << 32 ^ index.wrapping_mul(40503) ^ 17);
    let base = payload / n;
    let extra = payload - base * n;
    let mut frames = Vec::with_capacity(n);
    let mut crc = Vec::with_capacity(n);
    for f in 0..n {
        let len = base + (f < extra) as usize;
        let mut fr: Vec<u8> = (0..len).map(|_| rng.next_u64() as u8).collect();
        if len >= 4 {
            fr[0] = (index >> 8) as u8;
            fr[1] = index as u8;
            fr[2] = f as u8;
            fr[3] = 0xA5;
        }
        crc.push(crc8_bytes(&fr[..len.min(4)]));
        frames.push(fr);
    }
    (frames, crc)
}

/// The test picture of the slide show: w x h RGB, a white border and colour ramps.
pub fn test_picture(w: u32, h: u32, seed: u32) -> Vec<u8> {
    let mut rgba = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h {
        for x in 0..w {
            if x == 0 || y == 0 || x == w - 1 || y == h - 1 {
                rgba.extend_from_slice(&[255, 255, 255, 255]);
            } else {
                rgba.extend_from_slice(&[
                    ((x * 255 / (w - 1).max(1) + seed * 40) & 255) as u8,
                    (y * 255 / (h - 1).max(1)) as u8,
                    ((seed * 83 + (x + y) * 3) & 255) as u8,
                    255,
                ]);
            }
        }
    }
    rgba
}

/// The test picture as a PNG file.
pub fn test_png(w: u32, h: u32, seed: u32) -> Vec<u8> {
    let rgba = test_picture(w, h, seed);
    let rgb: Vec<u8> = rgba
        .chunks_exact(4)
        .flat_map(|c| [c[0], c[1], c[2]])
        .collect();
    let mut out = Vec::new();
    {
        let mut e = png::Encoder::new(&mut out, w, h);
        e.set_color(png::ColorType::Rgb);
        e.set_depth(png::BitDepth::Eight);
        if let Ok(mut wr) = e.write_header() {
            let _ = wr.write_image_data(&rgb);
        }
    }
    out
}

fn put_param(h: &mut Vec<u8>, id: u8, d: &[u8]) {
    h.push(0xC0 | id);
    if d.len() < 128 {
        h.push(d.len() as u8);
    } else {
        h.push(0x80 | (d.len() >> 8) as u8);
        h.push(d.len() as u8);
    }
    h.extend_from_slice(d);
}

/// A MOT header (core and extension): ContentName, optional ContentDescription, CategoryID / SlideID.
pub fn mot_header(
    name: &str,
    caption: &str,
    content_type: u8,
    subtype: u16,
    body_len: usize,
    slide: Option<(u8, u8)>,
) -> Vec<u8> {
    let mut ext = Vec::new();
    let with_cs = |s: &str| -> Vec<u8> {
        let mut v = vec![0xF0];
        v.extend_from_slice(s.as_bytes());
        v
    };
    put_param(&mut ext, 0x0C, &with_cs(name));
    if !caption.is_empty() {
        put_param(&mut ext, 0x17, &with_cs(caption));
    }
    if let Some((c, s)) = slide {
        put_param(&mut ext, 0x25, &[c, s]);
    }
    let hs = 7 + ext.len();
    let bs = body_len;
    let mut h = vec![
        (bs >> 20) as u8,
        (bs >> 12) as u8,
        (bs >> 4) as u8,
        (((bs & 15) << 4) | (hs >> 9)) as u8,
        (hs >> 1) as u8,
        (((hs & 1) << 7) as u8) | ((content_type & 0x3F) << 1) | ((subtype >> 8) & 1) as u8,
        subtype as u8,
    ];
    h.extend_from_slice(&ext);
    h
}

/// An MSC data group of a MOT segment (type 3 header, 4 body, 6 directory) with its CRC.
pub fn mot_group(typ: u8, tid: u16, seg_no: usize, last: bool, cont: u8, seg: &[u8]) -> Vec<u8> {
    let mut g = vec![0x40 | 0x20 | 0x10 | typ, (cont & 15) << 4];
    g.push((if last { 0x80 } else { 0 }) | ((seg_no >> 8) & 0x7F) as u8);
    g.push(seg_no as u8);
    g.extend_from_slice(&[0x12, (tid >> 8) as u8, tid as u8]);
    g.push(((seg.len() >> 8) & 0x1F) as u8);
    g.push(seg.len() as u8);
    g.extend_from_slice(seg);
    let c = crc16_bytes(&g);
    g.extend_from_slice(&c.to_be_bytes());
    g
}

/// The slide show carousel: data groups (header and body segments) of a few pictures, in turn, for ever.
pub struct SlideCarousel {
    units: Vec<Vec<u8>>,
    pos: usize,
}

impl SlideCarousel {
    pub fn new(seed: u32) -> Self {
        let mut units = Vec::new();
        let mut cont = 0u8;
        for i in 0..2u32 {
            let body = test_png(48, 32, seed + i);
            let name = format!("slide{}.png", i + 1);
            let h = mot_header(
                &name,
                &format!("Test picture {}", i + 1),
                2,
                3,
                body.len(),
                Some((1, i as u8)),
            );
            let tid = 100 + i as u16;
            units.push(mot_group(3, tid, 0, true, cont, &h));
            cont = cont.wrapping_add(1);
            let segs: Vec<&[u8]> = body.chunks(200).collect();
            for (k, s) in segs.iter().enumerate() {
                units.push(mot_group(4, tid, k, k + 1 == segs.len(), cont, s));
                cont = cont.wrapping_add(1);
            }
        }
        SlideCarousel { units, pos: 0 }
    }
    fn next_unit(&mut self) -> Vec<u8> {
        let u = self.units[self.pos].clone();
        self.pos = (self.pos + 1) % self.units.len();
        u
    }
}

/// The transmitter: one transmission super frame of baseband at a time (192 kHz, the reference carrier at 0 Hz).
pub struct Transmitter {
    cfg: TxConfig,
    l: Arc<Layout>,
    n: usize,
    g: usize,
    msc: MlcCode,
    sdc: MlcCode,
    fac: MlcCode,
    levels: usize,
    len_a: usize,
    len_b: usize,
    text_bytes: usize,
    n_audio: usize,
    payload: usize,
    half_bytes: usize,
    second_half: Vec<u8>,
    mux_made: u64,
    sdc_field_bytes: usize,
    depth: usize,
    hist: Vec<Vec<Complex32>>,
    text: TextEncoder,
    audio_index: u64,
    entity_rotation: usize,
    fft: Arc<dyn Fft<f32>>,
    scale: f32,
    data_len: usize,
    data_q: Vec<u8>,
    data_pos: usize,
    data_ci: u8,
    carousel: Option<SlideCarousel>,
    xhe: Option<XhePacker>,
    xhe_rng: Rng,
    elapsed: f64,
}

/// Channel impairments of the test signal.
#[derive(Clone, Copy, Debug)]
pub struct Impair {
    /// Carrier to noise ratio in the nominal channel width, dB (>= 100: no noise).
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub noise_seed: u64,
}

impl Default for Impair {
    fn default() -> Self {
        Impair {
            snr_db: 30.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            noise_seed: 7,
        }
    }
}

/// The test signal generator (192 kHz): the transmitter with its occupied carriers centred on 0 Hz, noise, carrier and clock offsets.
pub struct DrmGen {
    tx: Option<Transmitter>,
    imp: Impair,
    noise_var: f64,
    centre: f64,
    cphase: f64,
    fphase: f64,
    rng: Rng,
    buf: Vec<Complex32>,
    pos: f64,
    step: f64,
}

impl DrmGen {
    pub fn new(cfg: TxConfig, imp: Impair) -> Self {
        let tx = Transmitter::new(cfg).or_else(|| Transmitter::new(TxConfig::default()));
        let (centre, bw) = tx
            .as_ref()
            .map(|t| (t.centre_offset_hz(), t.bandwidth_hz()))
            .unwrap_or((0.0, 10_000.0));
        let noise_var = if imp.snr_db >= 100.0 {
            0.0
        } else {
            (RATE / bw) / 10f64.powf(imp.snr_db / 10.0)
        };
        DrmGen {
            tx,
            imp,
            noise_var,
            centre,
            cphase: 0.0,
            fphase: 0.0,
            rng: Rng::new(imp.noise_seed),
            buf: vec![Complex32::default(); 2],
            pos: 1.0,
            step: 1.0 / (1.0 + imp.sro_ppm * 1e-6),
        }
    }

    pub fn transmitter(&self) -> Option<&Transmitter> {
        self.tx.as_ref()
    }

    fn refill(&mut self) {
        let mut s = Vec::new();
        if let Some(t) = &mut self.tx {
            t.super_frame(&mut s);
        }
        if s.is_empty() {
            s.resize(9600, Complex32::default());
        }
        let wc = -2.0 * std::f64::consts::PI * self.centre / RATE;
        let wf = 2.0 * std::f64::consts::PI * self.imp.cfo_hz / RATE;
        let amp = (0.2 / (1.0 + self.noise_var).sqrt()) as f32;
        let nv = self.noise_var;
        for v in s.iter_mut() {
            let r = Complex32::from_polar(1.0, self.cphase as f32);
            self.cphase = (self.cphase + wc) % (2.0 * std::f64::consts::PI);
            let mut x = *v * r;
            if nv > 0.0 {
                x += self.rng.gauss(nv);
            }
            let f = Complex32::from_polar(1.0, self.fphase as f32);
            self.fphase = (self.fphase + wf) % (2.0 * std::f64::consts::PI);
            *v = x * f * amp;
        }
        self.buf.extend_from_slice(&s);
    }
}

impl Generator for DrmGen {
    fn mode(&self) -> ModeId {
        crate::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            while self.pos as usize + 3 >= self.buf.len() {
                self.refill();
            }
            let i0 = self.pos as usize;
            let t = (self.pos - i0 as f64) as f32;
            let (p0, p1, p2, p3) = (
                self.buf[i0 - 1],
                self.buf[i0],
                self.buf[i0 + 1],
                self.buf[i0 + 2],
            );
            *o = p1
                + (p2 - p0
                    + ((p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3)
                        + (p1 * 3.0 - p2 * 3.0 + p3 - p0) * t)
                        * t)
                    * (0.5 * t);
            self.pos += self.step;
        }
        let keep = self.pos as usize - 1;
        if keep > 200_000 {
            self.buf.drain(..keep);
            self.pos -= keep as f64;
        }
    }
}

/// The generator of the mode table: mode B, 10 kHz, 64-QAM, with a text message and a slide show, 30 dB SNR.
pub fn generator() -> Box<dyn Generator> {
    Box::new(DrmGen::new(TxConfig::default(), Impair::default()))
}

mod new;
mod super_frame;
