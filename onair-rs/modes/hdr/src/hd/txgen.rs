// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HD Radio test signal. Port of `core/src/hdr/hdr_gen.cpp`.
//!
//! A hybrid station with its digital sidebands, carrying station information (SIS: call sign WONR, name "OnAir HD", long name,
//! slogan, location, station message), two audio programs HD1 and HD2, program service data (title, artist, album, genre) for both,
//! the station information guide, and one large object: a small PNG logo that HD1's program data names as its album art. The audio
//! packets are filler bytes (there is no HDC encoder). Output at 744187.5 Hz with the station in the middle.
//!
//! Waveforms: FM hybrid MP1 (analog FM with a 1 kHz tone), AM hybrid MA1 (analog AM with a 1 kHz tone, P1, P3 and PIDS), FM extended
//! hybrid MP3 (MP1 plus two extended partitions per sideband carrying P3, with a third program HD3), AM all-digital MA3.
//! SNR: FM, the SNR of each digital subcarrier (the sidebands' power against the noise in their bandwidth); AM, the same for the
//! primary subcarriers (the secondary, tertiary and PIDS subcarriers are 7 to 14 dB weaker, as on the air).

use super::fec::*;
use super::l2::*;
use super::l2enc::*;
use super::phy::{AmLevels, AmTx, FmTx};
use crate::util::Noise;
use onair_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

type C = Complex32;

/// The waveform of the test signal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Waveform {
    FmMp1,
    AmMa1,
    FmMp3,
    AmMa3,
}

#[derive(Debug, Clone)]
pub struct GenConfig {
    pub waveform: Waveform,
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// The analog host's level in dB against nominal.
    pub host_db: f64,
    /// An emergency alert in the SIS.
    pub alert: Option<String>,
    pub seed: u64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            waveform: Waveform::FmMp1,
            snr_db: 20.0,
            cfo_hz: 0.0,
            host_db: 0.0,
            alert: None,
            seed: 23,
        }
    }
}

pub struct TestProg {
    pub number: i32,
    pub ptype: u32,
    pub sig_name: &'static str,
    pub title: &'static str,
    pub artist: &'static str,
    pub album: &'static str,
    pub genre: &'static str,
}

/// What the test signal carries, for the tests.
pub struct TestContent {
    pub call_sign: &'static str,
    pub name: &'static str,
    pub long_name: &'static str,
    pub slogan: &'static str,
    pub message: &'static str,
    pub country: &'static str,
    pub facility_id: u32,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: i32,
    pub programs: [TestProg; 2],
    pub extended: TestProg,
    pub art_port: i32,
    pub art_lot: i32,
    pub art_name: &'static str,
    pub traffic_port: i32,
    pub traffic_name: &'static str,
}

pub const CONTENT: TestContent = TestContent {
    call_sign: "WONR",
    name: "OnAir HD",
    long_name: "ONAIR HD RADIO TEST STATION",
    slogan: "Station data you can see, sound you cannot hear",
    message: "This is a test signal made by OnAir. HD Radio sound uses the HDC codec, which OnAir does not decode.",
    country: "US",
    facility_id: 54321,
    lat: 40.75,
    lon: -73.99,
    alt_m: 96,
    programs: [
        TestProg {
            number: 0,
            ptype: 5,
            sig_name: "OnAir HD",
            title: "Test Pattern",
            artist: "The OnAir Band",
            album: "Signals Vol. 1",
            genre: "Rock",
        },
        TestProg {
            number: 1,
            ptype: 14,
            sig_name: "OnAir HD2",
            title: "Second Program",
            artist: "OnAir Quartet",
            album: "Data Only",
            genre: "Jazz",
        },
    ],
    extended: TestProg {
        number: 2,
        ptype: 9,
        sig_name: "OnAir HD3",
        title: "Third Program",
        artist: "OnAir Trio",
        album: "Extended Partitions",
        genre: "Pop",
    },
    art_port: 0x1000,
    art_lot: 1,
    art_name: "onair_logo.png",
    traffic_port: 0x1100,
    traffic_name: "OnAir Traffic",
};

fn prog_info(n: usize) -> &'static TestProg {
    if n < 2 {
        &CONTENT.programs[n]
    } else {
        &CONTENT.extended
    }
}

// ---------------------------------------------------------------- the logo: a 64 x 64 PNG with a 4-colour palette, stored

fn crc32(p: &[u8]) -> u32 {
    let mut c = 0xFFFF_FFFFu32;
    for &b in p {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

fn chunk(out: &mut Vec<u8>, ty: &[u8; 4], data: &[u8]) {
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    let mut td = ty.to_vec();
    td.extend_from_slice(data);
    out.extend_from_slice(&td);
    out.extend_from_slice(&crc32(&td).to_be_bytes());
}

/// The LOT image (a 64 x 64 palette PNG).
pub fn test_logo_png() -> Vec<u8> {
    const W: usize = 64;
    const H: usize = 64;
    let mut raw = Vec::new();
    for y in 0..H {
        raw.push(0); // no filter
        for x in (0..W).step_by(4) {
            let mut b = 0u8;
            for k in 0..4 {
                let dx = (x + k) as f64 - 31.5;
                let dy = y as f64 - 31.5;
                let r = (dx * dx + dy * dy).sqrt();
                let c = if r < 8.0 {
                    3
                } else if r > 13.0 && r < 17.0 {
                    2
                } else if r > 22.0 && r < 27.0 {
                    1
                } else if (27.0..29.0).contains(&r) && dx > 0.0 {
                    2
                } else {
                    0
                };
                b |= c << (6 - 2 * k);
            }
            raw.push(b);
        }
    }
    let n = raw.len() as u16;
    let mut z = vec![0x78, 0x01, 0x01];
    z.extend_from_slice(&n.to_le_bytes());
    z.extend_from_slice(&(!n).to_le_bytes());
    z.extend_from_slice(&raw);
    let (mut a, mut b) = (1u32, 0u32);
    for &c in &raw {
        a = (a + c as u32) % 65521;
        b = (b + a) % 65521;
    }
    z.extend_from_slice(&((b << 16) | a).to_be_bytes());
    let mut png = vec![0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];
    let mut ihdr = Vec::new();
    ihdr.extend_from_slice(&(W as u32).to_be_bytes());
    ihdr.extend_from_slice(&(H as u32).to_be_bytes());
    ihdr.extend_from_slice(&[2, 3, 0, 0, 0]);
    chunk(&mut png, b"IHDR", &ihdr);
    chunk(
        &mut png,
        b"PLTE",
        &[16, 28, 48, 40, 150, 200, 240, 244, 250, 250, 160, 40],
    );
    chunk(&mut png, b"IDAT", &z);
    chunk(&mut png, b"IEND", &[]);
    png
}

// ---------------------------------------------------------------- the station's Layer 2 content

fn sis_config(mp3: bool, alert: Option<String>) -> SisConfig {
    let c = &CONTENT;
    let mut audio: Vec<(u32, u32, u32, u32)> = c
        .programs
        .iter()
        .map(|p| (p.number as u32, p.ptype, 0, 0))
        .collect();
    if mp3 {
        audio.push((c.extended.number as u32, c.extended.ptype, 0, 0));
    }
    SisConfig {
        call_sign: c.call_sign.into(),
        fm_suffix: false,
        name: c.name.into(),
        long_name: c.long_name.into(),
        slogan: c.slogan.into(),
        message: c.message.into(),
        country: c.country.into(),
        facility_id: c.facility_id,
        location: Some((c.lat, c.lon, c.alt_m)),
        audio,
        data: vec![(65, 0, 0)],
        alert,
    }
}

struct Content {
    sis: SisEncoder,
    psd: [Vec<u8>; 3],
    psd_seq: [u16; 3],
    fixed_hdlc: Vec<u8>,
    fixed_sub: Vec<u8>,
    sig_seq: u16,
    lot_seq: u16,
    sig: Vec<u8>,
    frags: Vec<Vec<u8>>,
    pdu_seq: i32,
    pkt_seq: [i32; 3],
    p3_seq: i32,
}

fn comp(audio: bool, id: i32, port: i32, ctype: i32, mime: u32, sd_type: i32) -> SigComp {
    SigComp {
        audio,
        id,
        port,
        ctype,
        mime,
        sd_type,
    }
}

impl Content {
    fn new(mp3: bool, alert: Option<String>) -> Self {
        let c = &CONTENT;
        let mut sv = vec![
            SigService {
                audio: true,
                number: 1,
                name: c.programs[0].sig_name.into(),
                comps: vec![
                    comp(true, 0, 0, 0, MIME_HDC, -1),
                    comp(false, 1, c.art_port, 3, MIME_PRIMARY_IMAGE, 0),
                ],
            },
            SigService {
                audio: true,
                number: 2,
                name: c.programs[1].sig_name.into(),
                comps: vec![comp(true, 0, 1, 0, MIME_HDC, -1)],
            },
        ];
        if mp3 {
            sv.push(SigService {
                audio: true,
                number: 3,
                name: c.extended.sig_name.into(),
                comps: vec![comp(true, 0, 2, 0, MIME_HDC, -1)],
            });
        }
        sv.push(SigService {
            audio: false,
            number: 0x4001,
            name: c.traffic_name.into(),
            comps: vec![comp(false, 0, c.traffic_port, 3, MIME_TTN_TRAFFIC, 65)],
        });
        let f = LotFile {
            lot: c.art_lot,
            name: c.art_name.into(),
            mime: MIME_PNG,
            bytes: test_logo_png(),
        };
        Content {
            sis: SisEncoder::new(&sis_config(mp3, alert)),
            psd: [vec![0x7E], vec![0x7E], vec![0x7E]],
            psd_seq: [0; 3],
            fixed_hdlc: vec![0x7E],
            fixed_sub: Vec::new(),
            sig_seq: 0,
            lot_seq: 0,
            sig: sig_table(&sv),
            frags: lot_fragments(&f, 0),
            pdu_seq: 0,
            pkt_seq: [0; 3],
            p3_seq: 0,
        }
    }

    fn top_psd(&mut self, prog: usize) {
        if self.psd[prog].len() > 300 {
            return;
        }
        let p = prog_info(prog);
        let tag = id3_tag(
            p.title,
            p.artist,
            p.album,
            p.genre,
            if prog == 0 { CONTENT.art_lot } else { -1 },
            MIME_PRIMARY_IMAGE,
        );
        let port = if prog == 0 {
            0x5100
        } else {
            0x5200 + prog as u16
        };
        let fr = aas_frame(port, self.psd_seq[prog], &tag);
        self.psd_seq[prog] = self.psd_seq[prog].wrapping_add(1);
        hdlc_append(&mut self.psd[prog], &fr);
    }

    fn top_fixed(&mut self, need: usize) {
        while self.fixed_sub.len() < need {
            if self.fixed_hdlc.len() < 255 {
                // the carousel: the guide, then the logo
                let f = aas_frame(0x20, self.sig_seq, &self.sig);
                self.sig_seq = self.sig_seq.wrapping_add(1);
                hdlc_append(&mut self.fixed_hdlc, &f);
                for i in 0..self.frags.len() {
                    let f = aas_frame(CONTENT.art_port as u16, self.lot_seq, &self.frags[i]);
                    self.lot_seq = self.lot_seq.wrapping_add(1);
                    hdlc_append(&mut self.fixed_hdlc, &f);
                }
            }
            fixed_block(&mut self.fixed_hdlc, &mut self.fixed_sub);
        }
    }

    fn program(
        &mut self,
        prog: usize,
        codec: i32,
        npk: usize,
        pkt_bytes: usize,
        psd_room: Option<usize>,
    ) -> Vec<u8> {
        let mut s = AudioPduSpec {
            codec_mode: codec,
            stream_id: 0,
            program: prog as i32,
            prog_type: prog_info(prog).ptype as i32,
            pdu_seq: self.pdu_seq,
            seq: self.pkt_seq[prog],
            packet_bytes: vec![pkt_bytes; npk],
            ..Default::default()
        };
        s.psd_room = psd_room.unwrap_or_else(|| 256 - audio_pdu_header_bytes(&s));
        self.top_psd(prog);
        self.pkt_seq[prog] = (self.pkt_seq[prog] + npk as i32) % 64;
        audio_pdu(&s, &mut self.psd[prog])
    }

    fn with_fixed(&mut self, mut o: Vec<u8>, sub_len: usize, len: usize) -> Vec<u8> {
        self.top_fixed(sub_len);
        let mut tail = Vec::new();
        fixed_region(sub_len, 10, &mut self.fixed_sub, &mut tail);
        let total = pdu_bytes(len);
        o.resize(total.saturating_sub(tail.len()), 0);
        o.extend_from_slice(&tail);
        self.pdu_seq = (self.pdu_seq + 1) % 8;
        o
    }

    /// FM P1: HD1 and HD2 with 32 packets each, the fixed data subchannel at the end.
    fn pdu_fm(&mut self) -> Vec<u8> {
        let mut o = self.program(0, 0, 32, 160, None);
        o.extend(self.program(1, 0, 32, 80, None));
        self.with_fixed(o, 7 * 259, P1_LEN_FM)
    }

    /// AM P1 (one of the 8 blocks of a frame): the core streams with 4 packets each.
    fn pdu_am_p1(&mut self) -> Vec<u8> {
        let mut o = self.program(0, 1, 4, 24, Some(40));
        o.extend(self.program(1, 1, 4, 12, Some(30)));
        self.with_fixed(o, 160, P1_LEN_AM)
    }

    /// FM P3 (MP3, one per two blocks): HD3 with 4 packets.
    fn pdu_fm_p3(&mut self) -> Vec<u8> {
        let mut o = self.program(2, 0, 4, 100, Some(100));
        o.resize(pdu_bytes(P3_LEN_MP3), 0);
        o
    }

    /// AM P3: HD1's enhanced stream.
    fn pdu_am_p3(&mut self, len: usize) -> Vec<u8> {
        let s = AudioPduSpec {
            codec_mode: 1,
            stream_id: 1,
            program: 0,
            prog_type: CONTENT.programs[0].ptype as i32,
            seq: self.p3_seq,
            packet_bytes: vec![80; 32],
            psd_room: 0,
            ..Default::default()
        };
        self.p3_seq = (self.p3_seq + 32) % 64;
        let mut o = audio_pdu(&s, &mut Vec::new());
        o.resize(pdu_bytes(len), 0);
        o
    }

    /// The PIDS frame in L1 order (the bytes go least significant bit first), scrambled.
    fn pids_l1(&mut self, out: &mut [u8; 80]) {
        let mut f = [0u8; 80];
        self.sis.next(&mut f);
        for (i, &v) in f.iter().enumerate() {
            out[((i >> 3) << 3) + 7 - (i & 7)] = v;
        }
        scramble(out);
    }
}

fn encode_punct(code: &ConvCode, bits: &[u8], punct: &[u8], out: &mut Vec<u8>) {
    let mut enc = vec![0u8; bits.len() * 3];
    conv_encode(code, bits, &mut enc);
    out.extend(
        enc.iter()
            .enumerate()
            .filter(|(i, _)| punct[i % punct.len()] != 0)
            .map(|(_, &v)| v),
    );
}

fn transfer_bits(pdu: &[u8], pci: u32, len: usize) -> Vec<u8> {
    let mut bits = vec![0u8; len];
    pack_transfer(pdu, pci, len, &mut bits);
    scramble(&mut bits);
    bits
}

/// The HD Radio test signal generator.
pub struct HdrGen {
    am: bool,
    ma3: bool,
    mp3: bool,
    cfo_hz: f64,
    amp_a: f32,
    amp: f32,
    lv: AmLevels,
    sigma: f32,
    c: Content,
    tx: FmTx,
    am_tx: AmTx,
    pm: Vec<u8>,
    px: Vec<u8>,
    pxi: PxInterleaver,
    pl: Vec<u8>,
    pu: Vec<u8>,
    s: Vec<u8>,
    t: Vec<u8>,
    pids_w: Vec<u8>,
    groups: VecDeque<Vec<u8>>,
    groups3: VecDeque<Vec<u8>>,
    blk: usize,
    pend: Vec<C>,
    pos: usize,
    ph: f64,
    aph: f64,
    tone: f64,
    noise: Noise,
}

impl Default for HdrGen {
    fn default() -> Self {
        Self::new()
    }
}

impl HdrGen {
    pub fn new() -> Self {
        Self::with_config(GenConfig::default())
    }

    pub fn with_config(cfg: GenConfig) -> Self {
        let am = matches!(cfg.waveform, Waveform::AmMa1 | Waveform::AmMa3);
        let ma3 = cfg.waveform == Waveform::AmMa3;
        let mp3 = cfg.waveform == Waveform::FmMp3;
        let rate = RATE_FM;
        let snr = 10f64.powf(cfg.snr_db.clamp(-30.0, 100.0) / 10.0);
        let mut amp_a = 0.25f32;
        let mut amp = 0.0f32;
        let mut lv = AmLevels::default();
        let sigma2 = if !am {
            amp = amp_a * (0.01f32 / (382.0 * 2.0)).sqrt(); // the digital sidebands 20 dB below the analog FM
            let psc = 2.0 * (amp as f64).powi(2);
            psc * rate / ((RATE_FM / FFT_FM as f64) * snr)
        } else {
            let a2 = amp_a * amp_a;
            if ma3 {
                // MA3: the unmodulated carrier and the digital subcarriers nearer to it than in MA1
                lv.pri = (a2 * 10f32.powf(-1.5) / 10.5).sqrt();
                lv.sec = (a2 * 10f32.powf(-2.1) / 10.5).sqrt();
                lv.ter = lv.sec;
                lv.pids = (a2 * 10f32.powf(-2.2) / 2.5).sqrt();
                lv.reference = (a2 * 10f32.powf(-1.1) / 0.25).sqrt();
            } else {
                // dBc per subcarrier: primary -30, secondary -43, tertiary -44, PIDS -37, reference -26
                lv.pri = (a2 * 1e-3 / 10.5).sqrt();
                lv.sec = (a2 * 10f32.powf(-4.3) / 2.5).sqrt();
                lv.ter = (a2 * 10f32.powf(-4.4) / 0.5).sqrt();
                lv.pids = (a2 * 10f32.powf(-3.7) / 2.5).sqrt();
                lv.reference = (a2 * 10f32.powf(-2.6) / 0.25).sqrt();
            }
            let psc = 10.5 * (lv.pri as f64).powi(2);
            psc * rate / ((RATE_FM / 4096.0) * snr)
        };
        amp_a *= 10f32.powf(cfg.host_db.clamp(-60.0, 40.0) as f32 / 20.0);
        let mut pxi = PxInterleaver::default();
        pxi.reset(P3_LEN_MP3);
        HdrGen {
            am,
            ma3,
            mp3,
            cfo_hz: if cfg.cfo_hz.is_finite() {
                cfg.cfo_hz
            } else {
                0.0
            },
            amp_a,
            amp,
            lv,
            sigma: (sigma2 / 2.0).sqrt() as f32,
            c: Content::new(mp3, cfg.alert),
            tx: FmTx::new(),
            am_tx: AmTx::new(),
            pm: Vec::new(),
            px: Vec::new(),
            pxi,
            pl: Vec::new(),
            pu: Vec::new(),
            s: Vec::new(),
            t: Vec::new(),
            pids_w: Vec::new(),
            groups: VecDeque::new(),
            groups3: VecDeque::new(),
            blk: 0,
            pend: Vec::new(),
            pos: 0,
            ph: 0.0,
            aph: 0.0,
            tone: 0.0,
            noise: Noise::new(cfg.seed),
        }
    }

    fn produce_block(&mut self) {
        self.pend.clear();
        self.pos = 0;
        let mut base = std::mem::take(&mut self.pend);
        if !self.am {
            if self.blk == 0 {
                self.fm_frame();
            }
            let b = self.blk;
            let px = if self.mp3 {
                Some(&self.px[b * P3_LEN_MP3..(b + 1) * P3_LEN_MP3])
            } else {
                None
            };
            let psmi = if self.mp3 { 3 } else { 1 };
            self.tx.block(
                &self.pm[b * PM_BLOCK..(b + 1) * PM_BLOCK],
                px,
                b,
                psmi,
                self.amp,
                &mut base,
            );
            for v in base.iter_mut() {
                // analog FM, a 1 kHz tone at 50 kHz deviation
                *v += C::new(self.aph.cos() as f32, self.aph.sin() as f32) * self.amp_a;
                self.aph += 2.0 * PI * 50_000.0 * self.tone.sin() / RATE_FM;
                self.tone += 2.0 * PI * 1000.0 / RATE_FM;
                if self.tone > 2.0 * PI {
                    self.tone -= 2.0 * PI;
                }
                if self.aph > PI {
                    self.aph -= 2.0 * PI;
                } else if self.aph < -PI {
                    self.aph += 2.0 * PI;
                }
            }
            self.blk = (self.blk + 1) % 16;
        } else {
            if self.blk == 0 {
                self.am_frame();
            }
            let b = self.blk;
            let e = b * 32 * AM_COLS;
            let n = 32 * AM_COLS;
            self.am_tx.block(
                &self.pl[e..e + n],
                &self.pu[e..e + n],
                &self.s[e..e + n],
                &self.t[e..e + n],
                &self.pids_w[b * 64..b * 64 + 64],
                b,
                &self.lv,
                &mut base,
                self.ma3,
            );
            let m = if self.ma3 { 0.0 } else { 0.3f32 }; // MA3: the carrier without audio
            for v in base.iter_mut() {
                // analog AM, a 1 kHz tone at 30 % modulation
                *v += C::new(self.amp_a * (1.0 + m * self.tone.sin() as f32), 0.0);
                self.tone += 2.0 * PI * 1000.0 / RATE_FM;
                if self.tone > 2.0 * PI {
                    self.tone -= 2.0 * PI;
                }
            }
            self.blk = (self.blk + 1) % 8;
        }
        self.pend = base;
    }

    fn fm_frame(&mut self) {
        let pdu = self.c.pdu_fm();
        let bits = transfer_bits(&pdu, PCI_AUDIO_FIXED, P1_LEN_FM);
        let mut kept = Vec::with_capacity(P1_ENC_FM);
        encode_punct(&CODE_FM, &bits, &PUNCT_25, &mut kept);
        self.pm.clear();
        self.pm.resize(16 * PM_BLOCK, 0);
        let pos = fm_p1_pos();
        for (k, &v) in kept.iter().enumerate() {
            if let Some(&p) = pos.get(k) {
                self.pm[p as usize] = v;
            }
        }
        let pp = fm_pids_pos();
        for bc in 0..16 {
            let mut pb = [0u8; 80];
            self.c.pids_l1(&mut pb);
            let mut pe = Vec::with_capacity(200);
            encode_punct(&CODE_FM, &pb, &PUNCT_25, &mut pe);
            for (k, &v) in pe.iter().enumerate() {
                if let Some(&p) = pp.get(k) {
                    self.pm[bc * PM_BLOCK + p as usize] = v;
                }
            }
        }
        if self.mp3 {
            // P3 on the extended partitions: a code word per two blocks, through the convolutional interleaver
            self.px.clear();
            self.px.resize(16 * P3_LEN_MP3, 0);
            for c in 0..8 {
                while self.pxi.wants_frame() {
                    let pdu = self.c.pdu_fm_p3();
                    let b3 = transfer_bits(&pdu, PCI_AUDIO, P3_LEN_MP3);
                    let mut kept = Vec::new();
                    encode_punct(&CODE_FM, &b3, &PUNCT_P3, &mut kept);
                    self.pxi.add_frame(&kept);
                }
                self.pxi
                    .call(&mut self.px[c * 2 * P3_LEN_MP3..(c + 1) * 2 * P3_LEN_MP3]);
            }
        }
    }

    fn am_group(&mut self) -> Vec<u8> {
        let mut g = Vec::with_capacity(72_000);
        for _ in 0..8 {
            let pdu = self.c.pdu_am_p1();
            let bits = transfer_bits(&pdu, PCI_AUDIO_FIXED, P1_LEN_AM);
            encode_punct(&CODE_E1, &bits, &PUNCT_E1, &mut g);
        }
        g
    }

    fn am_frame(&mut self) {
        let m = am_maps();
        while self.groups.len() < 4 {
            let g = self.am_group();
            self.groups.push_back(g);
        }
        let words = 8 * 32 * AM_COLS;
        for v in [&mut self.pl, &mut self.pu, &mut self.s, &mut self.t] {
            v.clear();
            v.resize(words, 0);
        }
        fn set(m: &mut [u8], b: AmBit, v: u8) {
            if v != 0 {
                m[b.elem as usize] |= 1 << b.bit;
            }
        }
        {
            let gb = &self.groups[0];
            let gm = &self.groups[3];
            for n in 0..18000 {
                let i = (n / 3) * 12;
                set(&mut self.pl, m.bl[n], gb[i + BL_DELAY[n % 3]]);
                set(&mut self.pl, m.ml[n], gm[i + ML_DELAY[n % 3]]);
                set(&mut self.pu, m.bu[n], gb[i + BU_DELAY[n % 3]]);
                set(&mut self.pu, m.mu[n], gm[i + MU_DELAY[n % 3]]);
            }
        }
        if self.ma3 {
            // P3 (MA3): code E1 like P1, on T (lower) and S (upper) as 64-QAM, the M bits three frames ahead of the B bits
            while self.groups3.len() < 4 {
                let pdu = self.c.pdu_am_p3(P3_LEN_MA3);
                let bits = transfer_bits(&pdu, PCI_AUDIO, P3_LEN_MA3);
                let mut g = Vec::new();
                encode_punct(&CODE_E1, &bits, &PUNCT_E1, &mut g);
                self.groups3.push_back(g);
            }
            let hb = &self.groups3[0];
            let hm = &self.groups3[3];
            for n in 0..18000 {
                let i = (n / 3) * 12;
                let ml = m.ml[n];
                let mu = m.mu[n];
                set(
                    &mut self.t,
                    AmBit {
                        elem: ml.elem,
                        bit: ml.bit - 3,
                    },
                    hb[i + BL_DELAY[n % 3]],
                );
                set(&mut self.t, ml, hm[i + ML_DELAY[n % 3]]);
                set(
                    &mut self.s,
                    AmBit {
                        elem: mu.elem,
                        bit: mu.bit - 3,
                    },
                    hb[i + BU_DELAY[n % 3]],
                );
                set(&mut self.s, mu, hm[i + MU_DELAY[n % 3]]);
            }
            self.groups3.pop_front();
        } else {
            let pdu = self.c.pdu_am_p3(P3_LEN_MA1);
            let bits = transfer_bits(&pdu, PCI_AUDIO, P3_LEN_MA1);
            let mut p3 = Vec::new();
            encode_punct(&CODE_E2, &bits, &PUNCT_E2, &mut p3);
            for n in 0..12000 {
                set(&mut self.t, m.el[n], p3[(n / 2) * 6 + EL_DELAY[n % 2]]);
            }
            for n in 0..24000 {
                set(&mut self.s, m.eu[n], p3[(n / 4) * 6 + EU_DELAY[n % 4]]);
            }
        }
        for b in 0..8 {
            for col in 0..AM_COLS {
                for &row in &m.train_row[col] {
                    let e = (b * 32 + row) * AM_COLS + col;
                    self.pl[e] = 0x25;
                    self.pu[e] = 0x25;
                    if self.ma3 {
                        self.s[e] = 0x25;
                        self.t[e] = 0x25;
                    } else {
                        self.s[e] = 0x9;
                        self.t[e] = 0x2;
                    }
                }
            }
        }
        self.pids_w.clear();
        self.pids_w.resize(8 * 64, 0);
        for b in 0..8 {
            let mut pb = [0u8; 80];
            self.c.pids_l1(&mut pb);
            let mut pe = [0u8; 240];
            conv_encode(&CODE_E2, &pb, &mut pe);
            let w = &mut self.pids_w[b * 64..b * 64 + 64];
            for n in 0..120 {
                let (i, j) = (n / 12, n % 12);
                if pe[i * 24 + PIDS_IL_DELAY[j]] != 0 {
                    w[m.pids_row_l[n] * 2] |= 1 << m.pids_bit_l[n];
                }
                if pe[i * 24 + PIDS_IU_DELAY[j]] != 0 {
                    w[m.pids_row_u[n] * 2 + 1] |= 1 << m.pids_bit_u[n];
                }
            }
            for row in [8, 24] {
                w[row * 2] = 0x9;
                w[row * 2 + 1] = 0x9;
            }
        }
        self.groups.pop_front();
    }
}

impl Generator for HdrGen {
    fn mode(&self) -> ModeId {
        super::ID
    }

    fn generate(&mut self, out: &mut [C]) {
        let w = 2.0 * PI * self.cfo_hz / RATE_FM;
        let mut done = 0;
        while done < out.len() {
            if self.pos >= self.pend.len() {
                self.produce_block();
                continue;
            }
            let k = (out.len() - done).min(self.pend.len() - self.pos);
            for i in 0..k {
                out[done + i] =
                    self.pend[self.pos + i] * C::new(self.ph.cos() as f32, self.ph.sin() as f32);
                self.ph += w;
                if self.ph > PI {
                    self.ph -= 2.0 * PI;
                } else if self.ph < -PI {
                    self.ph += 2.0 * PI;
                }
            }
            self.noise.add(&mut out[done..done + k], self.sigma);
            done += k;
            self.pos += k;
        }
    }
}
