// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S2 transmitter chain for the test signals: transport stream packets (or a generic stream) in, PLFRAME symbols
//! (one sample per symbol, before pulse shaping) out. Port of `TxS2` in `core/src/dvbs/dvbs_tx.cpp`.

use super::fec::encode_frame;
use super::phy::{self, Dims};
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_mode_tvcore::bbunpack::{BbHeader, crc8};

/// A source of 188-byte transport stream packets.
pub type PacketSource = Box<dyn FnMut() -> [u8; 188] + Send>;
/// A source of generic stream data: returns the bytes of the next data field (at most the length asked for; the
/// rest is padded with zeros, which GSE reads as padding).
pub type FieldSource = Box<dyn FnMut(usize) -> Vec<u8> + Send>;

/// One MODCOD step (modulation, rate, short, pilots).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Step {
    pub modulation: usize,
    pub rate: usize,
    pub short: bool,
    pub pilots: bool,
}

/// The MODCODs the VCM test signal cycles through (as in the C++).
pub const VCM_CYCLE: [Step; 7] = [
    Step {
        modulation: 0,
        rate: 3,
        short: false,
        pilots: false,
    },
    Step {
        modulation: 1,
        rate: 5,
        short: false,
        pilots: true,
    },
    Step {
        modulation: 0,
        rate: 6,
        short: true,
        pilots: false,
    },
    Step {
        modulation: 2,
        rate: 6,
        short: false,
        pilots: false,
    },
    Step {
        modulation: 0,
        rate: 5,
        short: false,
        pilots: true,
    },
    Step {
        modulation: 3,
        rate: 8,
        short: true,
        pilots: true,
    },
    Step {
        modulation: 1,
        rate: 4,
        short: false,
        pilots: false,
    },
];

/// Configuration of the transmitter.
#[derive(Clone, Debug)]
pub struct S2TxConfig {
    pub step: Step,
    /// Physical layer scrambling code number.
    pub pl_code: u32,
    /// Roll-off for the RO field (0.35, 0.25, 0.20; 0.15, 0.10, 0.05 alternate with 11).
    pub roll_off: f64,
    /// Cycle through `VCM_CYCLE` frame by frame.
    pub vcm: bool,
    /// A dummy PLFRAME after this many data frames (0 never).
    pub dummy_every: usize,
    /// Delete null packets (NPD, DNP byte).
    pub npd: bool,
    /// Multiple input streams: frames alternate between ISI 0 (the transport stream) and ISI 1 (the generic stream).
    pub mis: bool,
}

impl Default for S2TxConfig {
    fn default() -> Self {
        S2TxConfig {
            step: Step {
                modulation: 0,
                rate: 5,
                short: false,
                pilots: false,
            },
            pl_code: 0,
            roll_off: 0.35,
            vcm: false,
            dummy_every: 0,
            npd: false,
            mis: false,
        }
    }
}

fn null_packet() -> [u8; 188] {
    let mut p = [0xFFu8; 188];
    p[0] = 0x47;
    p[1] = 0x1F;
    p[2] = 0xFF;
    p[3] = 0x10;
    p
}

fn is_null(p: &[u8; 188]) -> bool {
    p[0] == 0x47 && (((p[1] & 0x1F) as u16) << 8 | p[2] as u16) == 0x1FFF
}

/// The transmitter.
pub struct S2Tx {
    c: S2TxConfig,
    ts: Option<PacketSource>,
    gse: Option<FieldSource>,
    frame: Vec<Complex32>,
    pos: usize,
    cur: Vec<u8>,
    up_pos: usize,
    prev_crc: u8,
    dnp: u8,
    vcm_pos: usize,
    since_dummy: usize,
    ro_toggle: usize,
    mis_toggle: usize,
    rn: std::sync::Arc<Vec<u8>>,
    syms: Vec<Complex32>,
    /// Transport stream packets taken from the source.
    pub packets: u64,
    /// Data frames sent.
    pub frames: u64,
}

impl S2Tx {
    /// A transmitter of a transport stream (`ts`; null packets when `None`) and/or a generic stream (`gse`; with
    /// `mis` both alternate, otherwise `gse` replaces the transport stream).
    pub fn new(c: S2TxConfig, ts: Option<PacketSource>, gse: Option<FieldSource>) -> Self {
        let rn = phy::scrambling_rn(c.pl_code);
        S2Tx {
            c,
            ts,
            gse,
            frame: Vec::new(),
            pos: 0,
            cur: Vec::new(),
            up_pos: 0,
            prev_crc: 0,
            dnp: 0,
            vcm_pos: 0,
            since_dummy: 0,
            ro_toggle: 0,
            mis_toggle: 0,
            rn,
            syms: Vec::new(),
            packets: 0,
            frames: 0,
        }
    }

    /// The next `out.len()` symbols.
    pub fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            while self.pos >= self.frame.len() {
                self.next_frame();
            }
            *o = self.frame[self.pos];
            self.pos += 1;
        }
    }

    /// Transport stream bit rate when the chain is always full (VCM: the mean over the cycle).
    pub fn net_bitrate(c: &S2TxConfig, symbol_rate: f64) -> f64 {
        let one = |s: &Step| {
            Dims::new(s.modulation, s.rate, s.short).map_or((0.0, 1.0), |d| {
                ((d.kbch - 80) as f64, d.frame_symbols(s.pilots) as f64)
            })
        };
        let (b, s) = if c.vcm {
            VCM_CYCLE
                .iter()
                .map(one)
                .fold((0.0, 0.0), |a, x| (a.0 + x.0, a.1 + x.1))
        } else {
            one(&c.step)
        };
        let ts_share = if c.mis { 0.5 } else { 1.0 };
        symbol_rate * b / s.max(1.0) * ts_share
    }

    fn next_up(&mut self) {
        loop {
            let p = match &mut self.ts {
                Some(f) => f(),
                None => null_packet(),
            };
            self.packets += 1;
            if self.c.npd && is_null(&p) && self.dnp < 255 {
                self.dnp += 1;
                continue;
            }
            self.cur.clear();
            self.cur.extend_from_slice(&p);
            if self.c.npd {
                self.cur.push(self.dnp);
                self.dnp = 0;
            }
            self.cur[0] = self.prev_crc;
            self.prev_crc = crc8(&self.cur[1..188]);
            // with NPD the CRC covers the 187 bytes of the packet only (the DNP byte follows it)
            return;
        }
    }

    fn next_ro(&mut self) -> u8 {
        let r = self.c.roll_off;
        if r > 0.3 {
            return 0;
        }
        if r > 0.22 {
            return 1;
        }
        if r > 0.17 {
            return 2;
        }
        let lo = if r > 0.125 {
            0
        } else if r > 0.075 {
            1
        } else {
            2
        };
        self.ro_toggle += 1;
        if self.ro_toggle & 1 == 1 { lo } else { 3 }
    }

    fn fill_bbframe(&mut self, kbch: usize) -> Vec<u8> {
        let dfl = (kbch - 80) / 8 * 8;
        let up_bits = if self.c.npd { 1512 } else { 1504 };
        let mut bb = vec![0u8; kbch / 8];
        let gse_frame = self.gse.is_some()
            && (!self.c.mis || {
                self.mis_toggle += 1;
                self.mis_toggle & 1 == 0
            });
        let mut h = BbHeader {
            ro: self.next_ro(),
            ccm_acm: (!self.c.vcm) as u8,
            npd: self.c.npd as u8,
            upl: up_bits,
            dfl: dfl as u16,
            sis_mis: (!self.c.mis) as u8,
            isi: 0,
            ..Default::default()
        };
        if gse_frame {
            h.ts_gs = 1;
            h.upl = 0;
            h.syncd = 0;
            h.npd = 0;
            h.sync = 0;
            h.isi = if self.c.mis { 1 } else { 0 };
            let mut f = match &mut self.gse {
                Some(g) => g(dfl / 8),
                None => Vec::new(),
            };
            f.resize(dfl / 8, 0);
            bb[..10].copy_from_slice(&h.build());
            bb[10..10 + dfl / 8].copy_from_slice(&f);
            return bb;
        }
        let syncd = if self.up_pos == 0 {
            0
        } else {
            up_bits as usize - self.up_pos * 8
        };
        h.syncd = if syncd >= dfl { 0xFFFF } else { syncd as u16 };
        bb[..10].copy_from_slice(&h.build());
        for b in bb[10..10 + dfl / 8].iter_mut() {
            if self.cur.is_empty() || self.up_pos >= self.cur.len() {
                self.next_up();
                self.up_pos = 0;
            }
            *b = self.cur[self.up_pos];
            self.up_pos += 1;
            if self.up_pos == self.cur.len() {
                self.up_pos = 0;
                self.cur.clear();
            }
        }
        bb
    }

    fn next_frame(&mut self) {
        let mut s = self.c.step;
        if self.c.vcm {
            s = VCM_CYCLE[self.vcm_pos % VCM_CYCLE.len()];
            self.vcm_pos += 1;
        }
        self.frame.clear();
        self.pos = 0;
        if self.c.dummy_every > 0 {
            self.since_dummy += 1;
            if self.since_dummy > self.c.dummy_every {
                self.since_dummy = 0;
                self.frame
                    .extend_from_slice(&phy::pl_header(0, false, false));
                for i in 0..36 * 90 {
                    self.frame.push(phy::rotate(phy::PILOT, self.rn[i]));
                }
                return;
            }
        }
        let Some(d) = Dims::new(s.modulation, s.rate, s.short) else {
            // a bad configuration: dummy frames
            self.frame
                .extend_from_slice(&phy::pl_header(0, false, false));
            for i in 0..36 * 90 {
                self.frame.push(phy::rotate(phy::PILOT, self.rn[i]));
            }
            return;
        };
        let bb = self.fill_bbframe(d.kbch);
        let mut syms = std::mem::take(&mut self.syms);
        if !encode_frame(&bb, &d, &mut syms) {
            syms.clear();
            syms.resize(d.xfec_symbols, phy::PILOT);
        }
        self.frames += 1;
        let mc = phy::modcod(s.modulation, s.rate).unwrap_or(0);
        self.frame
            .extend_from_slice(&phy::pl_header(mc, s.short, s.pilots));
        let mut i = 0;
        let mut si = 0;
        for slot in 0..d.slots {
            for _ in 0..90 {
                self.frame.push(phy::rotate(syms[si], self.rn[i]));
                si += 1;
                i += 1;
            }
            if s.pilots && (slot + 1) % 16 == 0 && slot + 1 < d.slots {
                for _ in 0..36 {
                    self.frame.push(phy::rotate(phy::PILOT, self.rn[i]));
                    i += 1;
                }
            }
        }
        self.syms = syms;
    }
}
