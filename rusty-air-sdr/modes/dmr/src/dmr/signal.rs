// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DMR test signal (after core/src/dmr/dmr_gen.cpp): a base station on both time slots, or a direct mode handset on slot 1.
//! Slot 1: a group voice call with a talker alias, then an encrypted unit to unit call. Slot 2: a text message (short data,
//! ISO 8859-1, rate 1/2), an LRRP position (rate 3/4) and a CSBK. Idle bursts in between, the CACH with its short LC
//! (activity update) in front of every burst. The voice bits are random: there is no AMBE encoder.

use super::lrrp;
use crate::common::{Fsk4Mod, RATE48, Rng, rrc_tx_taps};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_dmr::burst::{bits_to_symbols, make_data_burst, make_voice_burst, sync_of};
use rusty_air_sdr_dmr::codes::crc32_msg;
use rusty_air_sdr_dmr::data::{
    DPF_SHORT_DEFINED, DPF_UNCONFIRMED, DT_RATE12, DT_RATE34, DataHeader, data_block_bytes,
    data_block_encode, pack_data_header,
};
use rusty_air_sdr_dmr::lc::{
    Csbk, FLCO_GROUP_VOICE, FLCO_TA_HEADER, FLCO_UNIT_VOICE, FullLc, crc_block_info, csbk_info,
    lc_burst_info, pack_full_lc, put_be24,
};
use rusty_air_sdr_dmr::product::{bptc196_encode, cach_encode, emb_lc_encode, short_lc_encode};
use rusty_air_sdr_dmr::text::{DD_ISO8859_1, alias_pieces};
use std::collections::VecDeque;

pub const DT_PI: i32 = 0;
pub const DT_VLC: i32 = 1;
pub const DT_TLC: i32 = 2;
pub const DT_CSBK: i32 = 3;
pub const DT_DATA_HEADER: i32 = 6;
pub const DT_IDLE: i32 = 9;
pub const MASK_DATA_HEADER: u16 = 0xCCCC;
pub const IDLE_INFO: [u8; 12] = [
    0xFF, 0x83, 0xDF, 0x17, 0x32, 0x09, 0x4E, 0xD1, 0xE7, 0xCD, 0x8A, 0x91,
];

/// What the test signal sends (the tests compare the decodes with it).
pub const CC: i32 = 1;
pub const CALL1: (u32, u32) = (2_145_007, 9);
pub const ALIAS1: &str = "OnAir Test";
pub const CALL2: (u32, u32) = (2_145_016, 2_623_266);
pub const SMS: (u32, u32, &str) = (2_308_155, 91, "OnAir DMR test message");
pub const LRRP: (u32, u32, f64, f64) = (204, 1, 54.6872, 25.2797);
pub const CSBK_IDS: (u32, u32) = (250_997, 2_504_105);

/// Options of the generator.
#[derive(Clone, Debug)]
pub struct GenOptions {
    /// Direct mode (one handset on slot 1, no CACH) instead of a base station.
    pub direct: bool,
    pub amp: f32,
    pub ppm: f64,
    pub offset_hz: f64,
    pub seed: u64,
}

impl Default for GenOptions {
    fn default() -> Self {
        GenOptions {
            direct: false,
            amp: 0.5,
            ppm: 0.0,
            offset_hz: 0.0,
            seed: 1,
        }
    }
}

type Burst = [u8; 264];

struct Slot {
    q: VecDeque<(Burst, i32)>, // burst, activity code for the short LC
    step: usize,
}

pub struct DmrGen {
    opt: GenOptions,
    modu: Fsk4Mod,
    rng: Rng,
    slots: [Slot; 2],
    frame: u64,
    slc: [[u8; 17]; 4],
    act: [i32; 2],
}

fn bptc_burst(cc: i32, dt: i32, info: &[u8; 96], sync: i32) -> Burst {
    let pay = bptc196_encode(info);
    let mut b = [0u8; 264];
    make_data_burst(cc, dt, &pay, sync, &mut b);
    b
}

fn info_of(bytes: &[u8; 12]) -> [u8; 96] {
    let mut info = [0u8; 96];
    for (i, o) in info.iter_mut().enumerate() {
        *o = (bytes[i / 8] >> (7 - i % 8)) & 1;
    }
    info
}

/// The talker alias header and blocks of `alias` (ISO 8859-1, format 1), and how many of them are needed.
fn alias_lcs(alias: &str) -> ([[u8; 9]; 4], usize) {
    let mut bytes: Vec<u8> = alias.bytes().collect();
    let len = bytes.len().min(27);
    bytes.resize(28, 0);
    let mut out = [[0u8; 9]; 4];
    out[0][0] = FLCO_TA_HEADER as u8;
    out[0][2] = ((1 << 6) | (len << 1)) as u8;
    out[0][3..9].copy_from_slice(&bytes[..6]);
    for b in 1..4 {
        out[b][0] = (FLCO_TA_HEADER + b as i32) as u8;
        out[b][2..9].copy_from_slice(&bytes[6 + 7 * (b - 1)..13 + 7 * (b - 1)]);
    }
    (out, alias_pieces(1, len as i32).clamp(1, 4) as usize)
}

impl DmrGen {
    pub fn new(opt: GenOptions) -> DmrGen {
        let mut modu = Fsk4Mod::new(rrc_tx_taps(10, 8, 0.2), 648.0, opt.amp);
        modu.set_errors(opt.ppm, opt.offset_hz);
        let rng = Rng::new(opt.seed);
        DmrGen {
            opt,
            modu,
            rng,
            slots: [
                Slot {
                    q: VecDeque::new(),
                    step: 0,
                },
                Slot {
                    q: VecDeque::new(),
                    step: 0,
                },
            ],
            frame: 0,
            slc: [[0; 17]; 4],
            act: [0, 0],
        }
    }

    fn family(&self, s: usize) -> i32 {
        if self.opt.direct { 2 + s as i32 } else { 0 }
    }

    fn idle(&mut self, s: usize, n: usize) {
        let info = info_of(&IDLE_INFO);
        let sync = sync_of(self.family(s), false);
        for _ in 0..n {
            let b = bptc_burst(CC, DT_IDLE, &info, sync);
            self.slots[s].q.push_back((b, 0));
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn voice_call(
        &mut self,
        s: usize,
        kind: i32,
        src: u32,
        dst: u32,
        svc: u8,
        supers: usize,
        alias: Option<&str>,
    ) {
        let lc = FullLc {
            flco: if kind == 1 {
                FLCO_UNIT_VOICE
            } else {
                FLCO_GROUP_VOICE
            },
            svc,
            src,
            dst,
            ..FullLc::default()
        };
        let raw = pack_full_lc(&lc);
        let act = if kind == 1 { 9 } else { 8 };
        let vsync = sync_of(self.family(s), true);
        let dsync = sync_of(self.family(s), false);
        let mut info = [0u8; 96];
        lc_burst_info(&raw, false, &mut info);
        for _ in 0..2 {
            let b = bptc_burst(CC, DT_VLC, &info, dsync);
            self.slots[s].q.push_back((b, act));
        }
        let mut frag = [[0u8; 32]; 4];
        emb_lc_encode(&raw, &mut frag);
        let (ta, pieces) = match alias {
            Some(a) => alias_lcs(a),
            None => ([[0u8; 9]; 4], 0),
        };
        let supers = supers.max(2 * pieces);
        for sf in 0..supers {
            let mut fr = frag;
            if pieces > 0 && sf % 2 == 1 && sf / 2 < pieces {
                emb_lc_encode(&ta[sf / 2], &mut fr);
            }
            for burst in 0..6 {
                let mut vs = [0u8; 216];
                for v in vs.iter_mut() {
                    *v = self.rng.bit();
                }
                let mut b = [0u8; 264];
                if burst == 0 {
                    make_voice_burst(&vs, vsync, CC, 0, 0, &[0; 32], &mut b);
                } else if burst < 5 {
                    let lcss = match burst {
                        1 => 1,
                        4 => 2,
                        _ => 3,
                    };
                    make_voice_burst(&vs, -1, CC, 0, lcss, &fr[burst - 1], &mut b);
                } else {
                    make_voice_burst(&vs, -1, CC, 0, 0, &[0; 32], &mut b);
                }
                self.slots[s].q.push_back((b, act));
            }
        }
        lc_burst_info(&raw, true, &mut info);
        for _ in 0..2 {
            let b = bptc_burst(CC, DT_TLC, &info, dsync);
            self.slots[s].q.push_back((b, act));
        }
    }

    fn csbk(&mut self, s: usize, opcode: i32, d0: u8, d1: u8, src: u32, dst: u32) {
        let mut c = Csbk {
            opcode,
            ..Csbk::default()
        };
        c.data[0] = d0;
        c.data[1] = d1;
        put_be24(&mut c.data[2..], dst);
        put_be24(&mut c.data[5..], src);
        let mut info = [0u8; 96];
        csbk_info(&c, &mut info);
        let b = bptc_burst(CC, DT_CSBK, &info, sync_of(self.family(s), false));
        self.slots[s].q.push_back((b, 3));
    }

    #[allow(clippy::too_many_arguments)]
    fn packet(
        &mut self,
        s: usize,
        data: &[u8],
        dt: i32,
        dpf: i32,
        sap: i32,
        dd: i32,
        src: u32,
        dst: u32,
        group: bool,
    ) {
        let bs = data_block_bytes(dt, false) as usize;
        let n_blocks = (data.len() + 4).div_ceil(bs);
        let area = n_blocks * bs - 4;
        let pad = area - data.len();
        let mut msg = data.to_vec();
        msg.resize(area, 0);
        let crc = crc32_msg(&msg);
        msg.extend_from_slice(&crc.to_le_bytes());
        self.csbk(s, 0x3D, 0x80, (n_blocks + 1) as u8, src, dst);
        let mut h = DataHeader {
            dpf,
            sap,
            group,
            dst,
            src,
            blocks: n_blocks as i32,
            ..DataHeader::default()
        };
        if dpf == DPF_SHORT_DEFINED {
            h.dd = dd;
            h.fmf = true;
            h.pad = (pad * 8) as i32;
        } else {
            h.fmf = true;
            h.pad = pad as i32;
        }
        let hb = pack_data_header(&h);
        let mut info = [0u8; 96];
        crc_block_info(&hb, MASK_DATA_HEADER, &mut info);
        let sync = sync_of(self.family(s), false);
        let b = bptc_burst(CC, DT_DATA_HEADER, &info, sync);
        self.slots[s].q.push_back((b, 10));
        for k in 0..n_blocks {
            let pay = data_block_encode(dt, &msg[k * bs..(k + 1) * bs], false, 0);
            let mut b = [0u8; 264];
            make_data_burst(CC, dt, &pay, sync, &mut b);
            self.slots[s].q.push_back((b, 10));
        }
    }

    fn refill(&mut self, s: usize) {
        let step = self.slots[s].step;
        self.slots[s].step += 1;
        if s == 0 || self.opt.direct {
            match step % 4 {
                0 => self.idle(s, if self.opt.direct { 0 } else { 4 }),
                1 => self.voice_call(s, 0, CALL1.0, CALL1.1, 0, 3, Some(ALIAS1)),
                2 => self.idle(s, if self.opt.direct { 0 } else { 6 }),
                _ => self.voice_call(s, 1, CALL2.0, CALL2.1, 0x40, 2, None),
            }
            if self.opt.direct && step % 4 == 3 {
                let (src, dst) = CSBK_IDS;
                self.csbk(s, 0x04, 0, 0, src, dst);
            }
        } else {
            match step % 7 {
                0 => self.idle(s, 3),
                1 => {
                    let bytes: Vec<u8> = SMS.2.bytes().collect();
                    self.packet(
                        s,
                        &bytes,
                        DT_RATE12,
                        DPF_SHORT_DEFINED,
                        10,
                        DD_ISO8859_1,
                        SMS.0,
                        SMS.1,
                        true,
                    );
                }
                2 => self.idle(s, 4),
                3 => {
                    let p = lrrp::encode(LRRP.2, LRRP.3, 5.0, 1);
                    self.packet(
                        s,
                        &p,
                        DT_RATE34,
                        DPF_UNCONFIRMED,
                        9,
                        0,
                        LRRP.0,
                        LRRP.1,
                        false,
                    );
                }
                4 => self.idle(s, 3),
                5 => self.csbk(s, 0x04, 0, 0, CSBK_IDS.0, CSBK_IDS.1),
                _ => self.idle(s, 5),
            }
        }
    }

    fn next_burst(&mut self, s: usize) -> (Burst, i32) {
        let mut guard = 0;
        while self.slots[s].q.is_empty() && guard < 16 {
            self.refill(s);
            guard += 1;
        }
        self.slots[s].q.pop_front().unwrap_or(([0u8; 264], 0))
    }

    /// One frame of 30 ms (144 symbols) into the modulator.
    fn frame(&mut self) {
        let mut syms: Vec<Option<i8>> = Vec::with_capacity(144);
        let mut lv = [0i8; 132];
        if self.opt.direct {
            // slot 1 transmits, slot 2 is silent; a gap of 12 symbols where the CACH would be
            if self.frame.is_multiple_of(2) {
                let (b, _) = self.next_burst(0);
                bits_to_symbols(&b, &mut lv);
                syms.extend(std::iter::repeat_n(None, 6));
                syms.extend(lv.iter().map(|&v| Some(v)));
                syms.extend(std::iter::repeat_n(None, 6));
            } else {
                syms.extend(std::iter::repeat_n(None, 144));
            }
        } else {
            let s = (self.frame % 2) as usize;
            let (b, act) = self.next_burst(s);
            self.act[s] = act;
            // short LC: an activity update every four CACHs
            let k = (self.frame % 4) as usize;
            if k == 0 {
                let lc28 = (1u32 << 24)
                    | ((self.act[0] as u32 & 15) << 20)
                    | ((self.act[1] as u32 & 15) << 16);
                short_lc_encode(lc28, &mut self.slc);
            }
            let lcss = [1, 3, 3, 2][k];
            let mut p17 = 0u32;
            for (i, &x) in self.slc[k].iter().enumerate() {
                p17 |= u32::from(x) << i;
            }
            let at = i32::from(self.act[0] != 0 || self.act[1] != 0);
            let cach = cach_encode(at, s as i32, lcss, p17);
            let mut cs = [0i8; 12];
            bits_to_symbols(&cach, &mut cs);
            syms.extend(cs.iter().map(|&v| Some(v)));
            bits_to_symbols(&b, &mut lv);
            syms.extend(lv.iter().map(|&v| Some(v)));
        }
        self.frame += 1;
        self.modu.push(&syms);
    }
}

impl Generator for DmrGen {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let mut done = 0;
        while done < out.len() {
            while self.modu.queued() < 4096 {
                self.frame();
            }
            let n = self.modu.read(&mut out[done..]);
            if n == 0 {
                // the read position is at the end of what is queued (the queue can be a sample or two over the mark)
                self.frame();
            }
            done += n;
        }
        let _ = RATE48;
    }
}
