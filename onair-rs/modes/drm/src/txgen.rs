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
use onair_core::{Generator, ModeId};
use onair_drm::fac::FacInfo;
use onair_drm::sdc::{SdcAudio, SdcMux, SdcTime};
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
            label: "OnAir DRM".into(),
            service_id: 0xE12345,
            language: 5,
            language3: "eng".into(),
            country2: "ae".into(),
            programme_type: 10,
            audio_coding: 0,
            audio_rate_hz: 24000,
            text: Some("OnAir DRM test signal".into()),
            year: 2026,
            month: 10,
            day: 6,
            hour: 12,
            minute: 0,
            seed: 1,
            slideshow: true,
            data_packets: 8,
            data_packet_len: 45,
            data_label: "OnAir Slides".into(),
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
            label: "OnAir DRM+".into(),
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

impl Transmitter {
    /// `None` for a configuration with no room for the audio.
    pub fn new(cfg: TxConfig) -> Option<Transmitter> {
        let mut cfg = cfg;
        let mode = cfg.mode;
        let e = mode == MODE_E;
        if e {
            cfg.occupancy = 0;
            cfg.slideshow = false;
        }
        let l = layout(mode, cfg.occupancy)?;
        let mp = mode_params(mode);
        let (n, g) = (mp.tu12 * SPT, mp.tg12 * SPT);
        let qb = match cfg.msc_qam {
            64 if !e => 6,
            16 => 4,
            4 if e => 2,
            _ => return None,
        };
        let levels = (qb / 2) as usize;
        if cfg.prot_b < 0 || msc_prot_levels(mode, qb) <= cfg.prot_b {
            return None;
        }
        let xhe = cfg.audio_coding == 3;
        let n_audio = if xhe {
            0
        } else {
            onair_drm::aac::num_frames(e, cfg.audio_rate_hz) as usize
        };
        if !xhe && n_audio == 0 {
            return None;
        }
        let hdr = if xhe {
            0
        } else {
            onair_drm::aac::header_bytes(n_audio as i32) as usize
        };
        let text_bytes = if cfg.text.is_some() { 4 } else { 0 };
        let mut p = MlcParams {
            levels,
            ..Default::default()
        };
        for lv in 0..levels {
            let b = msc_rate(mode, qb, cfg.prot_b, lv);
            p.rx_b[lv] = b.rx;
            p.ry_b[lv] = b.ry;
            p.rx_a[lv] = b.rx;
            p.ry_a[lv] = b.ry;
        }
        p.n2 = l.n_mux;
        let msc = MlcCode::new(p)?;
        let capacity = msc.info_bits() / 8;
        let mut len_b = capacity;
        let data_len = if cfg.slideshow && !e {
            cfg.data_packets * (cfg.data_packet_len + 3)
        } else {
            0
        };
        len_b = len_b.checked_sub(data_len)?;
        if len_b > 4095 || len_b < 40 + text_bytes {
            return None;
        }
        let half_bytes = len_b - text_bytes;
        let payload = (if e { 2 * half_bytes } else { half_bytes }).checked_sub(hdr + n_audio)?;
        if payload < n_audio.max(1) * 8 || (xhe && payload >= 0xFFE) {
            return None;
        }
        let mut s = MlcParams {
            n2: l.n_sdc,
            ..Default::default()
        };
        if e {
            s.ry_b[0] = if cfg.sdc_mode == 0 { 2 } else { 4 };
        } else if cfg.sdc_mode == 0 {
            s.levels = 2;
            s.rx_b = [1, 2, 1];
            s.ry_b = [3, 3, 2];
        }
        let sdc = MlcCode::new(s)?;
        let f = MlcParams {
            levels: 1,
            n2: l.n_fac,
            fac: true,
            rx_b: [if e { 1 } else { 3 }; 3],
            ry_b: [if e { 4 } else { 5 }; 3],
            ..Default::default()
        };
        let fac = MlcCode::new(f)?;
        let mut text = TextEncoder::default();
        if let Some(t) = &cfg.text {
            text.set(t);
        }
        let mut pw = 0.0f64;
        for ps in &l.pilots {
            pw += ps.iter().map(|p| p.r.norm_sqr() as f64).sum::<f64>();
        }
        pw += (l.n_fac * l.frames + l.n_sdc + l.n_sfa) as f64;
        pw /= l.symbols() as f64;
        // the IFFT at 192 kHz: unit cell power gives a sample power of cells / n^2 per bin
        let scale = (n as f64 / pw.sqrt()) as f32;
        let fft = FftPlanner::new().plan_fft_inverse(n);
        let depth = if cfg.long_interleave { mp.depth } else { 1 };
        let carousel = (data_len > 0).then(|| SlideCarousel::new(cfg.seed));
        let mut t = Transmitter {
            sdc_field_bytes: sdc_data_bytes(mode, cfg.occupancy, cfg.sdc_mode),
            xhe_rng: Rng::new(cfg.seed as u64 + 99),
            cfg,
            l,
            n,
            g,
            msc,
            sdc,
            fac,
            levels,
            len_a: 0,
            len_b,
            text_bytes,
            n_audio,
            payload,
            half_bytes,
            second_half: Vec::new(),
            mux_made: 0,
            depth,
            hist: Vec::new(),
            text,
            audio_index: 0,
            entity_rotation: 0,
            fft,
            scale,
            data_len,
            data_q: Vec::new(),
            data_pos: 0,
            data_ci: 0,
            carousel,
            xhe: xhe.then(XhePacker::default),
            elapsed: 0.0,
        };
        for _ in 0..depth.saturating_sub(1) {
            let z = t.mux_cells();
            t.hist.insert(0, z);
        }
        Some(t)
    }

    pub fn config(&self) -> &TxConfig {
        &self.cfg
    }
    /// Bytes of the audio stream's logical frame (text message included).
    pub fn stream_bytes(&self) -> usize {
        self.len_a + self.len_b
    }
    pub fn audio_payload(&self) -> usize {
        self.payload
    }
    pub fn audio_frames(&self) -> usize {
        self.n_audio
    }
    /// Carrier offset of the centre of the occupied carriers from the reference frequency, Hz.
    pub fn centre_offset_hz(&self) -> f64 {
        0.5 * (self.l.kmin + self.l.kmax) as f64 * mode_params(self.cfg.mode).spacing_hz()
    }
    pub fn bandwidth_hz(&self) -> f64 {
        occupancy_khz(self.cfg.mode, self.cfg.occupancy) * 1000.0
    }

    fn data_packet(&mut self) -> Vec<u8> {
        let pl = self.cfg.data_packet_len;
        if self.data_pos >= self.data_q.len() {
            self.data_q = self
                .carousel
                .as_mut()
                .map(|c| c.next_unit())
                .unwrap_or_default();
            self.data_pos = 0;
        }
        let empty = self.data_q.is_empty();
        let remaining = self.data_q.len() - self.data_pos;
        let first = empty || self.data_pos == 0;
        let ppi = empty || remaining < pl;
        let take = if empty {
            0
        } else {
            remaining.min(pl - ppi as usize)
        };
        let last = empty || take == remaining;
        let mut pk = vec![0u8; pl + 3];
        pk[0] = (if first { 0x80 } else { 0 })
            | (if last { 0x40 } else { 0 })
            | (1 << 4)
            | (if ppi { 0x08 } else { 0 })
            | (self.data_ci & 7);
        let mut at = 1;
        if ppi {
            pk[1] = take as u8;
            at = 2;
        }
        pk[at..at + take].copy_from_slice(&self.data_q[self.data_pos..self.data_pos + take]);
        self.data_pos += take;
        let c = crc16_bytes(&pk[..pl + 1]);
        pk[pl + 1..].copy_from_slice(&c.to_be_bytes());
        self.data_ci = (self.data_ci + 1) & 7;
        pk
    }

    fn audio_super_frame(&mut self, total: usize) -> Vec<u8> {
        if let Some(px) = &mut self.xhe {
            while px.queued() < total {
                let n = 40 + (self.xhe_rng.next_u64() % 200) as usize;
                let mut au: Vec<u8> = (0..n).map(|_| self.xhe_rng.next_u64() as u8).collect();
                au[0] = if self.audio_index.is_multiple_of(8) {
                    au[0] | 0x80
                } else {
                    au[0] & 0x7F
                };
                self.audio_index += 1;
                px.push(&au);
            }
            return px.pack(total).unwrap_or_else(|| vec![0; total]);
        }
        let (frames, crc) =
            pattern_frames(self.cfg.seed, self.audio_index, self.n_audio, self.payload);
        self.audio_index += 1;
        aac_super_frame_build(&frames, &crc, 0, total).unwrap_or_else(|| vec![0; total])
    }

    /// The cells (before the time interleaver) of the next multiplex frame.
    fn mux_cells(&mut self) -> Vec<Complex32> {
        let e = self.cfg.mode == MODE_E;
        let frames = self.l.frames as i64;
        let pos = (self.mux_made as i64 - (self.depth as i64 - 1)).rem_euclid(frames);
        self.mux_made += 1;
        let mut lf = if !e || pos % 2 == 0 || self.second_half.is_empty() {
            let total = if e {
                2 * self.half_bytes
            } else {
                self.half_bytes
            };
            let mut sf = self.audio_super_frame(total);
            if e {
                self.second_half = sf.split_off(self.half_bytes);
                if pos % 2 == 1 {
                    sf = std::mem::take(&mut self.second_half);
                }
            }
            sf
        } else {
            std::mem::take(&mut self.second_half)
        };
        if self.text_bytes > 0 {
            lf.extend_from_slice(&self.text.next_unit());
        }
        if self.data_len > 0 {
            for _ in 0..self.cfg.data_packets {
                let p = self.data_packet();
                lf.extend_from_slice(&p);
            }
        }
        let nb = self.msc.info_bits();
        let mut u = vec![0u8; nb];
        for (i, &b) in lf.iter().enumerate() {
            for j in 0..8 {
                if i * 8 + j < nb {
                    u[i * 8 + j] = (b >> (7 - j)) & 1;
                }
            }
        }
        scramble(&mut u);
        let mut z = Vec::new();
        self.msc.encode(&u, &mut z);
        z
    }

    fn mux_frame(&mut self) -> Vec<Complex32> {
        let z = self.mux_cells();
        let m = z.len();
        let pi = interleave_perm(m, 5);
        let mut out = vec![Complex32::default(); m];
        for i in 0..m {
            let g = if self.depth > 1 { i % self.depth } else { 0 };
            out[i] = if g == 0 {
                z[pi[i]]
            } else {
                self.hist[g - 1][pi[i]]
            };
        }
        if self.depth > 1 {
            self.hist.insert(0, z);
            self.hist.truncate(self.depth - 1);
        }
        out
    }

    fn sdc_field(&mut self) -> Vec<u8> {
        let mut mx = SdcMux {
            present: 1,
            n_streams: 1 + (self.data_len > 0) as i32,
            prot_a: 0,
            prot_b: self.cfg.prot_b,
            ..Default::default()
        };
        mx.stream[0].len_a = self.len_a as i32;
        mx.stream[0].len_b = self.len_b as i32;
        mx.stream[1].len_b = self.data_len as i32;
        let xhe = self.cfg.audio_coding == 3;
        let mut a = SdcAudio {
            short_id: 0,
            stream_id: 0,
            coding: self.cfg.audio_coding,
            text: self.text_bytes.min(1) as u8,
            ..Default::default()
        };
        a.rate_code = if xhe {
            [16000, 19200, 24000, 32000, 38400, 48000]
                .iter()
                .position(|&r| r == self.cfg.audio_rate_hz)
                .map(|p| p as i32 + 2)
                .unwrap_or(4)
        } else {
            match self.cfg.audio_rate_hz {
                12000 => 1,
                48000 => 5,
                _ => 3,
            }
        };
        if xhe {
            a.n_config = 1;
        }
        let mut field = Vec::new();
        sdc_put_entity(&mut field, 0, 0, &sdc_entity_mux(&mx));
        sdc_put_entity(&mut field, 9, 0, &sdc_entity_audio(&a));
        if self.data_len > 0 {
            sdc_put_entity(
                &mut field,
                5,
                0,
                &sdc_entity_app_packet(1, 1, true, 1, self.cfg.data_packet_len as u8, 0, &[0, 2]),
            );
        }
        let mut opt: Vec<Vec<u8>> = Vec::new();
        let mut ent = |typ: u8, body: Vec<u8>| {
            let mut e = Vec::new();
            sdc_put_entity(&mut e, typ, 0, &body);
            opt.push(e);
        };
        ent(
            1,
            sdc_entity_label(0, &self.cfg.label.chars().take(16).collect::<String>()),
        );
        if self.data_len > 0 {
            ent(
                1,
                sdc_entity_label(1, &self.cfg.data_label.chars().take(16).collect::<String>()),
            );
        }
        ent(
            12,
            sdc_entity_lang(0, &self.cfg.language3, &self.cfg.country2),
        );
        let minutes = (self.cfg.hour * 60 + self.cfg.minute) as i64 + (self.elapsed / 60.0) as i64;
        let mjd0 = onair_drm::data::date_to_mjd(self.cfg.year, self.cfg.month, self.cfg.day) as i64;
        let t = SdcTime {
            present: 1,
            mjd: (mjd0 + minutes / 1440) as i32,
            hour: ((minutes % 1440) / 60) as i32,
            minute: (minutes % 60) as i32,
            ..Default::default()
        };
        ent(8, sdc_entity_time(&t));
        for i in 0..opt.len() {
            let e = &opt[(self.entity_rotation + i) % opt.len()];
            if field.len() + e.len() <= self.sdc_field_bytes {
                field.extend_from_slice(e);
            }
        }
        self.entity_rotation += 1;
        field
    }

    /// Append one transmission super frame to `out`.
    pub fn super_frame(&mut self, out: &mut Vec<Complex32>) {
        let mode = self.cfg.mode;
        let e = mode == MODE_E;
        let mp = mode_params(mode);
        let l = self.l.clone();
        let w = l.width();
        let nsym = l.symbols();
        let mut grid = vec![Complex32::default(); nsym * w];
        for (s, ps) in l.pilots.iter().enumerate() {
            for p in ps {
                grid[s * w + (p.k - l.kmin) as usize] = p.r;
            }
        }
        for f in 0..l.frames {
            let mut fi = FacInfo {
                identity: if e { f as i32 } else { f.min(2) as i32 },
                mode_e: e as u8,
                occupancy: self.cfg.occupancy,
                interleaver: (!self.cfg.long_interleave) as i32,
                msc_mode: if (e && self.cfg.msc_qam == 16) || (!e && self.cfg.msc_qam == 64) {
                    0
                } else {
                    3
                },
                sdc_mode: self.cfg.sdc_mode,
                num_services_code: if self.data_len > 0 { 5 } else { 4 },
                ..Default::default()
            };
            fi.svc[0].id = self.cfg.service_id;
            fi.svc[0].language = self.cfg.language;
            fi.svc[0].descriptor = self.cfg.programme_type;
            fi.svc[1] = fi.svc[0];
            if self.data_len > 0 && f % 2 == 1 {
                fi.svc[0].id = self.cfg.service_id + 1;
                fi.svc[0].short_id = 1;
                fi.svc[0].data = 1;
                fi.svc[0].descriptor = 0;
                fi.svc[0].language = 0;
            }
            let mut bits = fac_build(&fi);
            scramble(&mut bits);
            let mut cells = Vec::new();
            self.fac.encode(&bits, &mut cells);
            for (i, &(s, k)) in l.fac_cells.iter().enumerate() {
                grid[(f * mp.ns + s) * w + (k - l.kmin) as usize] = cells[i];
            }
        }
        {
            let field = self.sdc_field();
            let mut bits = sdc_build_bits(0, &field, self.sdc_field_bytes);
            bits.resize(self.sdc.info_bits(), 0);
            scramble(&mut bits);
            let mut cells = Vec::new();
            self.sdc.encode(&bits, &mut cells);
            for (i, &(s, k)) in l.sdc_cells.iter().enumerate() {
                grid[s * w + (k - l.kmin) as usize] = cells[i];
            }
        }
        {
            let mut seq = Vec::with_capacity(l.n_sfa);
            for _ in 0..l.frames {
                let z = self.mux_frame();
                seq.extend_from_slice(&z);
            }
            let a = qam_norm(self.levels);
            if seq.len() < l.n_sfa {
                seq.push(Complex32::new(a, a));
            }
            if seq.len() < l.n_sfa {
                seq.push(Complex32::new(a, -a));
            }
            seq.resize(l.n_sfa, Complex32::default());
            for (i, &(s, k)) in l.msc_cells.iter().enumerate() {
                grid[s * w + (k - l.kmin) as usize] = seq[i];
            }
        }
        let (n, g) = (self.n, self.g);
        let mut bins = vec![Complex32::default(); n];
        out.reserve(nsym * (n + g));
        for s in 0..nsym {
            bins.iter_mut().for_each(|b| *b = Complex32::default());
            for k in l.kmin..=l.kmax {
                bins[k.rem_euclid(n as i32) as usize] = grid[s * w + (k - l.kmin) as usize];
            }
            self.fft.process(&mut bins);
            let sc = self.scale / n as f32;
            out.extend(bins[n - g..].iter().map(|v| v * sc));
            out.extend(bins.iter().map(|v| v * sc));
        }
        self.elapsed += l.frames as f64 * mp.frame_secs();
    }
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
