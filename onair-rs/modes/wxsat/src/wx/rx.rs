// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Receiver of the wxsat links (port of core/src/wxsat/wxsat_rx.cpp): one receiver, one profile per mode.
//! PM with a residual carrier and Manchester chips (NOAA HRPT, DSB, Meteor HRPT), BPSK (NOAA GAC,
//! RDAS with NRZ-M), QPSK with the CCSDS convolutional code and Reed-Solomon interleave 5 (AWS, MSG raw).

use super::proto::*;
use super::{Profile, ProfileInfo};
use crate::apt::parse_bool;
use crate::ccsds::{self, Deframer, Packet, PacketDemux, Viterbi, xform};
use crate::demod::Demod;
use crate::util::{Picture, sat8};
use onair_core::{
    Complex32, Decode, Error, ImageOut, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};

const PUB_SEC: f64 = 1.0;

pub struct WxReceiver {
    p: Profile,
    info: &'static ProfileInfo,
    rate: f64,
    dem: Demod,
    // Manchester
    prev_chip: f32,
    chip_n: u64,
    def: [Deframer; 2],
    def_use: Option<usize>,
    nrz_prev: u8,
    // QPSK + Viterbi
    pairs: Vec<i8>,
    pairs_since: usize,
    search_lock: bool,
    xt: usize,
    vit: Viterbi,
    def_ccsds: Deframer,
    msu: Deframer,
    vis_def: [Deframer; 3],
    ir_def: Deframer,
    demux: Vec<PacketDemux>,
    mwr: MwrDecoder,
    mwr_lo: [f32; MWR_CHANNELS],
    mwr_hi: [f32; MWR_CHANNELS],
    mwr_init: bool,
    hirs: HirsDecoder,
    // pictures
    pics: Vec<Picture>,
    views: [String; 2],
    line_count: usize,
    last_ms: Option<u32>,
    last_idx: usize,
    msg_last: Option<usize>,
    discs: u64,
    // counters
    frames_ok: u64,
    frames_bad: u64,
    rs_corrected: u64,
    packets: u64,
    scid: Option<u32>,
    sat: &'static str,
    n_in: u64,
    next_pub: u64,
    last_good: u64,
    last_acq: u64,
    pending: Vec<Decode>,
    final_images: Vec<ImageOut>,
}

impl WxReceiver {
    pub fn new(p: Profile) -> Self {
        Self::with_rate(p, p.info().rate)
    }

    /// At another input rate (the tests use a lower one).
    pub fn with_rate(p: Profile, rate: f64) -> Self {
        let info = p.info();
        let mut dem = Demod::new(rate, info.sym_rate, info.md, info.alpha);
        dem.line_gate = matches!(p, Profile::ElektroRdas | Profile::ArktikaRdas);
        let def = match p {
            Profile::NoaaHrpt => Deframer::new(noaa_sync60(), 60, NOAA_WORDS * 10, 8, 14, true),
            Profile::NoaaDsb => Deframer::new(DSB_SYNC, 16, DSB_BYTES * 8, 0, 4, true),
            Profile::MeteorHrpt => Deframer::new(ccsds::ASM as u64, 32, CADU * 8, 3, 10, true),
            Profile::NoaaGac => Deframer::new(GAC_SYNC, 32, GAC_BITS, 3, 10, true),
            Profile::ElektroRdas | Profile::ArktikaRdas => {
                Deframer::new(ccsds::ASM as u64, 32, CADU * 8, 2, 8, true)
            }
            _ => Deframer::new(ccsds::ASM as u64, 32, CADU * 8, 3, 10, true),
        };
        let pics = match p {
            Profile::NoaaHrpt => vec![
                Picture::new("avhrr", "AVHRR", HRPT_WIDTH, HRPT_CHANNELS, 4000),
                Picture::new("hirs", "HIRS", HIRS_WIDTH, HIRS_CHANNELS, 2000),
            ],
            Profile::NoaaGac => vec![
                Picture::new("avhrr_gac", "AVHRR GAC", GAC_WIDTH, HRPT_CHANNELS, 12000),
                Picture::new("hirs", "HIRS", HIRS_WIDTH, HIRS_CHANNELS, 4000),
            ],
            Profile::NoaaDsb => vec![Picture::new(
                "hirs",
                "HIRS",
                HIRS_WIDTH,
                HIRS_CHANNELS,
                4000,
            )],
            Profile::MeteorHrpt => vec![Picture::new(
                "msumr",
                "MSU-MR",
                MSU_MR_WIDTH,
                MSU_MR_CHANNELS,
                5000,
            )],
            Profile::ElektroRdas | Profile::ArktikaRdas => vec![
                Picture::new(
                    "msugs_ir",
                    "MSU-GS IR (2:1)",
                    MSU_GS_IR_WIDTH / 2,
                    MSU_GS_IR_CHANNELS,
                    MSU_GS_IR_LINES / 2,
                ),
                Picture::new(
                    "msugs_vis",
                    "MSU-GS visible (4:1)",
                    MSU_GS_VIS_WIDTH,
                    3,
                    MSU_GS_VIS_LINES / MSU_GS_VIS_DECIM,
                ),
            ],
            Profile::Aws => vec![Picture::new("mwr", "MWR", MWR_WIDTH, MWR_CHANNELS, 20000)],
            Profile::MsgRaw => vec![
                Picture::new(
                    "seviri",
                    "SEVIRI (2:1)",
                    SEVIRI_NRM_OUT_W,
                    SEVIRI_NRM_CHANNELS,
                    SEVIRI_NRM_OUT_H,
                ),
                Picture::new(
                    "seviri_hrv",
                    "SEVIRI HRV (3:1)",
                    SEVIRI_HRV_OUT_W,
                    1,
                    SEVIRI_HRV_OUT_H,
                ),
            ],
        };
        let msu_def = |len: usize| Deframer::new(MSU_SYNC, 64, len * 8, 10, 14, true);
        WxReceiver {
            p,
            info,
            rate,
            dem,
            prev_chip: 0.0,
            chip_n: 0,
            def: [def.clone(), def],
            def_use: None,
            nrz_prev: 0,
            pairs: Vec::new(),
            pairs_since: 0,
            search_lock: false,
            xt: 0,
            vit: Viterbi::new(),
            def_ccsds: Deframer::new(ccsds::ASM as u64, 32, AWS_CADU * 8, 3, 10, true),
            msu: msu_def(MSU_MR_FRAME),
            vis_def: [
                msu_def(MSU_GS_VIS_FRAME),
                msu_def(MSU_GS_VIS_FRAME),
                msu_def(MSU_GS_VIS_FRAME),
            ],
            ir_def: msu_def(MSU_GS_IR_FRAME),
            demux: vec![PacketDemux::default(); 64],
            mwr: MwrDecoder::default(),
            mwr_lo: [65535.0; MWR_CHANNELS],
            mwr_hi: [0.0; MWR_CHANNELS],
            mwr_init: false,
            hirs: HirsDecoder::default(),
            pics,
            views: ["colour".into(), "colour".into()],
            line_count: 0,
            last_ms: None,
            last_idx: 0,
            msg_last: None,
            discs: 0,
            frames_ok: 0,
            frames_bad: 0,
            rs_corrected: 0,
            packets: 0,
            scid: None,
            sat: "",
            n_in: 0,
            next_pub: 0,
            last_good: 0,
            last_acq: 0,
            pending: Vec::new(),
            final_images: Vec::new(),
        }
    }

    pub fn pictures(&self) -> &[Picture] {
        &self.pics
    }
    pub fn frames_ok(&self) -> u64 {
        self.frames_ok
    }
    pub fn frames_bad(&self) -> u64 {
        self.frames_bad
    }
    pub fn scid(&self) -> Option<u32> {
        self.scid
    }
    pub fn demod(&self) -> &Demod {
        &self.dem
    }

    fn sec(&self, s: f64) -> u64 {
        (s * self.rate) as u64
    }

    // ---- bits
    fn bit(&mut self, mut b: u8) {
        if matches!(self.p, Profile::ElektroRdas | Profile::ArktikaRdas) {
            let d = b ^ self.nrz_prev;
            self.nrz_prev = b;
            b = d;
        }
        let k = self.def_use.unwrap_or(0);
        if let Some(f) = self.def[k].push(b) {
            let f = f.to_vec();
            self.frame(&f);
        }
    }

    fn chip(&mut self, c: f32) {
        self.chip_n += 1;
        let pair = (self.chip_n & 1) as usize;
        let b = (self.prev_chip - c > 0.0) as u8;
        match self.def_use {
            None => {
                let f = self.def[pair].push(b).map(|f| f.to_vec());
                if self.def[pair].locked() {
                    self.def_use = Some(pair);
                }
                if let Some(f) = f {
                    self.frame(&f);
                }
            }
            Some(u) if u == pair => {
                let f = self.def[u].push(b).map(|f| f.to_vec());
                if !self.def[u].locked() {
                    self.def_use = None;
                }
                if let Some(f) = f {
                    self.frame(&f);
                }
            }
            _ => {}
        }
        self.prev_chip = c;
    }

    fn symbol(&mut self, i: f32, q: f32) {
        match self.p {
            Profile::NoaaHrpt | Profile::NoaaDsb | Profile::MeteorHrpt => self.chip(i),
            Profile::NoaaGac | Profile::ElektroRdas | Profile::ArktikaRdas => {
                self.bit((i > 0.0) as u8)
            }
            Profile::Aws | Profile::MsgRaw => self.qpsk_pair(sat8(i * 40.0), sat8(q * 40.0)),
        }
    }

    fn qpsk_pair(&mut self, a: i8, b: i8) {
        if self.search_lock {
            let (oa, ob) = xform(self.xt, a as i32, b as i32);
            self.vit_push(oa, ob);
            return;
        }
        self.pairs.push(a);
        self.pairs.push(b);
        self.pairs_since += 1;
        let frame_syms = AWS_CADU * 8;
        let need = 2 * frame_syms + 64;
        if self.pairs.len() / 2 > 3 * need {
            let cut = self.pairs.len() - need * 2;
            self.pairs.drain(..cut);
        }
        if self.pairs_since >= frame_syms / 2 && self.pairs.len() / 2 >= frame_syms + 64 {
            self.pairs_since = 0;
            self.search(frame_syms);
        }
    }

    fn search(&mut self, frame_syms: usize) {
        let pat = ccsds::encoded_asm();
        let mask = (1u64 << 52) - 1;
        let np = self.pairs.len() / 2;
        for t in 0..8 {
            let mut w = 0u64;
            let mut hits = Vec::new();
            for i in 0..np {
                let (oa, ob) = xform(t, self.pairs[i * 2] as i32, self.pairs[i * 2 + 1] as i32);
                w = w << 2 | ((oa > 0) as u64) << 1 | (ob > 0) as u64;
                if i >= 31 && ((w ^ pat) & mask).count_ones() <= 7 {
                    hits.push(i);
                }
            }
            let mut at = None;
            'o: for x in 0..hits.len() {
                for y in x + 1..hits.len() {
                    if hits[y] - hits[x] == frame_syms {
                        at = Some(hits[y]);
                        break 'o;
                    }
                }
            }
            let Some(at) = at else { continue };
            self.search_lock = true;
            self.xt = t;
            self.vit.reset();
            self.def_ccsds.reset();
            let from = at.saturating_sub(31 + frame_syms + 40);
            let pairs = std::mem::take(&mut self.pairs);
            for i in from..np {
                let (oa, ob) = xform(t, pairs[i * 2] as i32, pairs[i * 2 + 1] as i32);
                self.vit_push(oa, ob);
            }
            return;
        }
    }

    fn vit_push(&mut self, a: i32, b: i32) {
        self.vit.push(a, b);
        let out = std::mem::take(self.vit.out());
        for &bit in &out {
            if let Some(f) = self.def_ccsds.push(bit) {
                let f = f.to_vec();
                self.frame(&f);
            }
        }
        let mut out = out;
        out.clear();
        *self.vit.out() = out;
    }

    // ---- frames
    fn good(&mut self) {
        self.frames_ok += 1;
        self.last_good = self.n_in;
    }

    fn frame(&mut self, f: &[u8]) {
        match self.p {
            Profile::NoaaHrpt => self.noaa_hrpt(f),
            Profile::NoaaGac => self.gac(f),
            Profile::NoaaDsb => {
                self.good();
                self.set_sat((f[2] & 15) as u32);
                let mut t = [0u8; DSB_BYTES];
                t.copy_from_slice(&f[..DSB_BYTES]);
                self.tip(&t);
            }
            Profile::MeteorHrpt => {
                self.good();
                let pl = meteor_payload(f);
                for i in 0..METEOR_PAYLOAD * 8 {
                    if let Some(fr) = self.msu.push(pl[i >> 3] >> (7 - (i & 7)) & 1) {
                        let fr = fr.to_vec();
                        self.packets += 1;
                        let px = msu_mr_decode_frame(&fr);
                        let idx = self.line_count;
                        self.line_count += 1;
                        self.pics[0].set_line16(idx, &px, 2);
                    }
                }
            }
            Profile::ElektroRdas | Profile::ArktikaRdas => self.rdas(f),
            Profile::Aws | Profile::MsgRaw => self.aws_cadu(f),
        }
    }

    fn set_sat(&mut self, id: u32) {
        self.scid = Some(id);
        self.sat = noaa_sat_name(id);
    }

    fn noaa_hrpt(&mut self, f: &[u8]) {
        let w = unpack10(f, NOAA_WORDS);
        let Some(l) = decode_noaa_frame(&w) else {
            self.frames_bad += 1;
            return;
        };
        self.good();
        self.set_sat(noaa_scid(&w));
        let idx = match self.last_ms {
            Some(last) => {
                let mut d = l.ms as f64 - last as f64;
                if d < -43_200_000.0 {
                    d += 86_400_000.0;
                }
                let n = (d / LINE_MS).round() as i64;
                if n <= 0 || n > 20000 {
                    self.last_idx + 1
                } else {
                    self.last_idx + n as usize
                }
            }
            None => 0,
        };
        self.last_ms = Some(l.ms);
        self.last_idx = idx;
        self.pics[0].set_line16(idx, &l.px, 2);
        for t in noaa_tip_blocks(&w, false) {
            self.tip(&t);
        }
    }

    fn gac(&mut self, f: &[u8]) {
        let mut b = f[..GAC_BYTES].to_vec();
        gac_scramble(&mut b);
        let w = unpack10(&b, GAC_WORDS);
        self.good();
        self.set_sat(noaa_scid(&w));
        let px = gac_decode_line(&w);
        let idx = self.line_count;
        self.line_count += 1;
        self.pics[0].set_line16(idx, &px, 2);
        for t in noaa_tip_blocks(&w, true) {
            self.tip(&t);
        }
    }

    fn tip(&mut self, t: &[u8; DSB_BYTES]) {
        if let Some((idx, ln)) = self.hirs.push(t) {
            let k = self.pics.len() - 1;
            self.pics[k].set_line16(idx, &ln, 5);
        }
    }

    fn rdas(&mut self, f: &[u8]) {
        let mut c = f[..CADU].to_vec();
        ccsds::pn_xor(&mut c[4..]);
        self.good();
        let vc = rdas_vcid(&c);
        self.scid = Some(((c[4] as u32) << 2 | (c[5] >> 6) as u32) & 0xFF);
        let payload = c[24..24 + RDAS_PAYLOAD].to_vec();
        let target = match vc {
            2 => Some(0),
            5 => Some(1),
            3 => Some(2),
            4 => Some(3),
            _ => None,
        };
        let Some(target) = target else { return };
        for i in 0..RDAS_PAYLOAD * 8 {
            let bit = payload[i >> 3] >> (7 - (i & 7)) & 1;
            let fr = if target == 3 {
                self.ir_def.push(bit).map(|f| f.to_vec())
            } else {
                self.vis_def[target].push(bit).map(|f| f.to_vec())
            };
            if let Some(fr) = fr {
                self.packets += 1;
                if target == 3 {
                    self.ir(&fr);
                } else {
                    self.vis(target, &fr);
                }
            }
        }
    }

    fn ir(&mut self, f: &[u8]) {
        let Some(o) = msu_gs_ir_decode(f) else { return };
        if o.counter % 2 != 0 {
            return;
        }
        let w = MSU_GS_IR_WIDTH / 2;
        let seg = o.segment / 2;
        let Some(ln) = self.pics[0].line_mut(o.counter / 2) else {
            return;
        };
        for c in 0..MSU_GS_IR_CHANNELS {
            for x in 0..183 {
                let src = seg * 183 + x;
                if src % 2 == 0 && src / 2 < w {
                    ln[c * w + src / 2] = (o.seg[c * 183 + x] >> 2).min(255) as u8;
                }
            }
        }
    }

    fn vis(&mut self, v: usize, f: &[u8]) {
        let Some((counter, a, _)) = msu_gs_vis_decode(f) else {
            return;
        };
        if counter % MSU_GS_VIS_DECIM != 0 {
            return;
        }
        let Some(ln) = self.pics[1].line_mut(counter / MSU_GS_VIS_DECIM) else {
            return;
        };
        for x in 0..MSU_GS_VIS_WIDTH {
            ln[v * MSU_GS_VIS_WIDTH + x] = (a[x * MSU_GS_VIS_DECIM] >> 2).min(255) as u8;
        }
    }

    fn aws_cadu(&mut self, f: &[u8]) {
        let Some((e, v)) = aws_vcdu_from_cadu(&f[4..]) else {
            self.frames_bad += 1;
            return;
        };
        self.good();
        self.rs_corrected += e as u64;
        let (_, vcid, counter, fhp, zone) = aws_vcdu(&v);
        let scid = msg_scid(&v);
        self.scid = Some(scid as u32);
        let mut pk = Vec::new();
        self.demux[vcid].push(counter, 1 << 24, fhp, zone, &mut pk);
        for p in pk {
            self.packets += 1;
            if self.p == Profile::MsgRaw {
                if vcid == 0 {
                    self.msg_packet(scid, &p);
                }
            } else if vcid == 3 {
                self.mwr_packet(&p);
            }
        }
    }

    fn mwr_packet(&mut self, p: &Packet) {
        let Some(px) = self.mwr.push(p) else { return };
        if !self.mwr_init {
            self.mwr_lo = [65535.0; MWR_CHANNELS];
            self.mwr_hi = [0.0; MWR_CHANNELS];
            self.mwr_init = true;
        }
        let mut out = vec![0u8; px.len()];
        for c in 0..MWR_CHANNELS {
            let row = &px[c * MWR_WIDTH..(c + 1) * MWR_WIDTH];
            let lo = row.iter().copied().min().unwrap_or(0) as f32;
            let hi = row.iter().copied().max().unwrap_or(0) as f32;
            self.mwr_lo[c] = (self.mwr_lo[c] * 0.98 + lo * 0.02).min(lo);
            self.mwr_hi[c] = (self.mwr_hi[c] * 0.98 + hi * 0.02).max(hi);
            let r = (self.mwr_hi[c] - self.mwr_lo[c]).max(1.0);
            for x in 0..MWR_WIDTH {
                out[c * MWR_WIDTH + x] = ((row[x] as f32 - self.mwr_lo[c]) / r * 255.0)
                    .round()
                    .clamp(0.0, 255.0) as u8;
            }
        }
        let idx = self.line_count;
        self.line_count += 1;
        self.pics[0].set_line(idx, &out);
    }

    fn msg_packet(&mut self, scid: u16, p: &Packet) {
        let Some(s) = seviri_decode(scid, p) else {
            return;
        };
        self.sat = seviri_sat_name(scid);
        if s.chunk == 0 {
            if let Some(last) = self.msg_last {
                if s.line + 1000 < last {
                    self.disc_done();
                }
            }
            self.msg_last = Some(s.line);
        }
        if s.chunk < 11 {
            for k in 0..3 {
                let row = s.line + k;
                if row & 1 != 0 || row >= SEVIRI_NRM_LINES {
                    continue;
                }
                let y = SEVIRI_NRM_OUT_H - 1 - row / 2;
                let c = if seviri_channel_swapped(s.chunk) {
                    2 - k
                } else {
                    k
                };
                let chunk = s.chunk;
                if let Some(ln) = self.pics[0].line_mut(y) {
                    let o = &mut ln[chunk * SEVIRI_NRM_OUT_W..(chunk + 1) * SEVIRI_NRM_OUT_W];
                    for x in 0..SEVIRI_NRM_OUT_W {
                        o[SEVIRI_NRM_OUT_W - 1 - x] =
                            (s.px[c * SEVIRI_NRM_WIDTH + x * 2] >> 2).min(255) as u8;
                    }
                }
            }
        } else {
            let n = if s.chunk < 15 { 2 } else { 1 };
            for k in 0..n {
                let row = s.line + k;
                if row % 3 != 0 || row >= SEVIRI_HRV_LINES {
                    continue;
                }
                let y = SEVIRI_HRV_OUT_H - 1 - row / 3;
                if let Some(ln) = self.pics[1].line_mut(y) {
                    for x in 0..SEVIRI_HRV_OUT_W {
                        ln[SEVIRI_HRV_OUT_W - 1 - x] =
                            (s.px[k * SEVIRI_HRV_WIDTH + x * 3] >> 2).min(255) as u8;
                    }
                }
            }
        }
    }

    fn disc_done(&mut self) {
        self.discs += 1;
        for k in 0..self.pics.len() {
            let mut im = self.view_image(k);
            im.partial = false;
            im.key = format!("{}_disc", im.key);
            self.final_images.push(im);
            self.pics[k].clear();
        }
        self.pending.push(
            Decode::new(
                self.info.id,
                format!("{} SEVIRI disc {} finished", self.sat, self.discs),
            )
            .field("satellite", self.sat)
            .field("disc", self.discs),
        );
    }

    // ---- output
    fn view_image(&self, k: usize) -> ImageOut {
        let pic = &self.pics[k];
        let v = &self.views[k.min(1)];
        if v == "colour" && pic.channels >= 3 {
            let c0 = 1.min(pic.channels - 1);
            let c2 = 3.min(pic.channels - 1);
            return pic.composite(
                [c0, 0, c2],
                [false, false, true],
                "colour (2, 1, 4)",
                "colour",
            );
        }
        let c = v
            .parse::<usize>()
            .unwrap_or(1)
            .clamp(1, pic.channels.max(1));
        pic.channel_image(c - 1, &format!("channel {c}"))
    }

    fn publish(&mut self, out: &mut RxOutput, force: bool) {
        out.images.append(&mut self.final_images);
        out.decodes.append(&mut self.pending);
        for k in 0..self.pics.len() {
            if self.pics[k].dirty || force {
                self.pics[k].dirty = false;
                if self.pics[k].height() > 0 {
                    let im = self.view_image(k);
                    out.images.push(im);
                }
            }
        }
    }

    /// Everything received so far into `out` (tests, end of a recording).
    pub fn flush(&mut self, out: &mut RxOutput) {
        self.publish(out, false);
    }

    fn supervise(&mut self) {
        let fl = self.def.iter().any(|d| d.locked()) || self.def_ccsds.locked();
        let since = self.n_in.saturating_sub(self.last_good);
        if !fl && self.n_in.saturating_sub(self.last_acq) > self.sec(2.5) && since > self.sec(2.5) {
            self.dem.reacquire();
            self.search_lock = false;
            self.pairs.clear();
            self.last_acq = self.n_in;
        }
    }
}

impl Receiver for WxReceiver {
    fn mode(&self) -> ModeId {
        self.info.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut syms: Vec<(f32, f32)> = Vec::new();
        // the demodulator hands symbols over in chunks so the frame layers can borrow self
        for chunk in iq.chunks(8192) {
            syms.clear();
            self.dem.feed(chunk, &mut |i, q| syms.push((i, q)));
            for &(i, q) in &syms {
                self.symbol(i, q);
            }
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + self.sec(PUB_SEC).max(1);
                self.supervise();
                self.publish(out, false);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let fl = self.def.iter().any(|d| d.locked()) || self.def_ccsds.locked();
        let lines = self.pics.first().map(|p| p.height()).unwrap_or(0);
        let mut text = format!(
            "{}{}: {} frames ({} bad), {} lines, carrier {:+.0} Hz",
            if self.sat.is_empty() { "" } else { self.sat },
            if self.sat.is_empty() {
                self.info.product
            } else {
                ""
            },
            self.frames_ok,
            self.frames_bad,
            lines,
            self.dem.current_cfo()
        );
        if self.rs_corrected > 0 {
            text.push_str(&format!(", RS corrected {}", self.rs_corrected));
        }
        RxStatus {
            locked: fl,
            level_db: 20.0 * self.dem.agc.max(1e-6).log10(),
            snr_db: Some(self.dem.snr_db()),
            text,
            decodes: self.frames_ok,
        }
    }
    fn reset(&mut self) {
        let views = self.views.clone();
        *self = WxReceiver::with_rate(self.p, self.rate);
        self.views = views;
    }
    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        for (k, pic) in self.pics.iter().enumerate() {
            let mut opts: Vec<String> = Vec::new();
            if pic.channels >= 3 {
                opts.push("colour".into());
            }
            for c in 1..=pic.channels {
                opts.push(c.to_string());
            }
            let cur = if opts.contains(&self.views[k.min(1)]) {
                self.views[k.min(1)].clone()
            } else {
                opts[0].clone()
            };
            let refs: Vec<&str> = opts.iter().map(|s| s.as_str()).collect();
            v.push(Param::choice(
                if k == 0 { "view" } else { "view2" },
                &format!("{} view", pic.name),
                &cur,
                &refs,
            ));
        }
        v
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let k = match key {
            "view" => 0,
            "view2" if self.pics.len() > 1 => 1,
            "clear" => {
                if parse_bool(value)? {
                    for p in &mut self.pics {
                        p.clear();
                    }
                    self.line_count = 0;
                    self.last_ms = None;
                }
                return Ok(());
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        };
        let p = &self.params()[k];
        p.kind.check(value)?;
        self.views[k] = value.to_string();
        self.pics[k].dirty = true;
        Ok(())
    }
}
