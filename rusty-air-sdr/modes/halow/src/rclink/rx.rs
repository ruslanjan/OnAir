// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio-control and mesh link monitor, one protocol per mode: Reticulum / RNode (LoRa, the mesh crate's demodulator: one channel
//! filter per bandwidth, one demodulator per spreading factor), ExpressLRS (LoRa, implicit header, every hop channel inside the
//! capture in both IQ polarities: `elrs`), and the FSK / DSSS links sharing one burst finder over the whole
//! capture (MAVLink on SiK radios, FrSky D8 / D16, FlySky AFHDS / 2A, Futaba S-FHSS, Spektrum DSM2 / DSMX: every hop channel inside
//! the band is heard). Receive only. Port of core/src/rclink/rc_rx.cpp.

use super::dsm::*;
use super::fsk::*;
use super::proto::*;
use crate::util::{Blocker, hex_compact, power_db};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_mode_mesh::phy::{ChanBuf, Channelizer, Demod, Params, RxFrame, auto_ldro};

mod decode;
mod elrs;

pub use elrs::*;

const BLOCK: usize = 4096;
const DEV_MAX: usize = 100;

#[derive(Clone)]
struct FskDef {
    rate: f64,
    pattern: Vec<u8>,
    max_bytes: usize,
    msb_first: bool,
    /// 0 SiK, 1 FrSky D8, 2 FrSky D16, 3 FlySky, 4 S-FHSS
    kind: u8,
}

struct LoraChain {
    ch: Channelizer,
    buf: ChanBuf,
    decs: Vec<Demod>,
    /// The channel centre, Hz from the reference (the tuned frequency).
    off_hz: f64,
    /// The inverted IQ polarity of the same channel (ExpressLRS).
    inv: Option<InvChain>,
}

/// The conjugate of a channel's samples, with its own demodulators.
struct InvChain {
    buf: ChanBuf,
    decs: Vec<Demod>,
    scratch: Vec<Complex32>,
}

#[derive(Clone, Debug, Default)]
struct Device {
    id: String,
    count: u64,
    first: f64,
    last: f64,
    kind: String,
    detail: String,
    freq_mhz: f64,
    pos: Option<(f64, f64, f64)>,
}

pub struct RcReceiver {
    id: ModeId,
    proto: u32,
    fs: f64,
    tuned_hz: Option<f64>,
    lora_bw: f64,
    lora_sf: u32,
    sik_kbps: u32,
    elrs_domain: usize,
    elrs_phrase: String,
    elrs: ElrsLink,
    dirty: bool,
    finder: BurstFinder,
    defs: Vec<FskDef>,
    chains: Vec<LoraChain>,
    reas: Vec<(usize, RnodeReassembly)>,
    sik_tail: Vec<(u16, Vec<u8>)>,
    dsm_pend: Vec<Burst>,
    dsm_done: Vec<(i64, i64)>,
    dsm_done_span: (i64, i64),
    blk: Blocker,
    n_in: i64,
    bursts: Vec<Burst>,
    frames: Vec<RxFrame>,
    devices: Vec<Device>,
    n_ok: u64,
    n_bursts: u64,
    n_bad: u64,
    last_good: f64,
    last_snr: Option<f32>,
    level: f32,
    tables_due: bool,
}

impl RcReceiver {
    pub fn new(id: ModeId, proto: u32, rate: f64) -> Self {
        RcReceiver {
            id,
            proto,
            fs: rate,
            tuned_hz: None,
            lora_bw: 0.0,
            lora_sf: 0,
            sik_kbps: 0,
            elrs_domain: ELRS_DEFAULT_DOMAIN,
            elrs_phrase: String::new(),
            elrs: ElrsLink::default(),
            dirty: true,
            finder: BurstFinder::new(rate, 9.0, 0.08),
            defs: Vec::new(),
            chains: Vec::new(),
            reas: Vec::new(),
            sik_tail: Vec::new(),
            dsm_pend: Vec::new(),
            dsm_done: Vec::new(),
            dsm_done_span: (-1, -1),
            blk: Blocker::default(),
            n_in: 0,
            bursts: Vec::new(),
            frames: Vec::new(),
            devices: Vec::new(),
            n_ok: 0,
            n_bursts: 0,
            n_bad: 0,
            last_good: -1e9,
            last_snr: None,
            level: -200.0,
            tables_due: true,
        }
    }

    fn centre(&self) -> f64 {
        self.tuned_hz.unwrap_or(0.0)
    }

    fn rebuild(&mut self) {
        self.dirty = false;
        let fs = self.fs;
        self.finder = BurstFinder::new(fs, 9.0, 0.08);
        self.defs.clear();
        self.chains.clear();
        self.dsm_pend.clear();
        self.dsm_done.clear();
        self.dsm_done_span = (-1, -1);
        self.blk.clear();
        let mk = |rate: f64, kind: u8, max_bytes: usize, msb_first: bool, pat: &[u8]| FskDef {
            rate,
            pattern: bits_of_bytes(pat, msb_first),
            max_bytes,
            msb_first,
            kind,
        };
        match self.proto {
            SIK => {
                for k in [2u32, 4, 8, 16, 19, 24, 32, 48, 64, 96, 128, 192, 250] {
                    if (self.sik_kbps == 0 || k == self.sik_kbps) && f64::from(k) * 1e3 * 2.5 <= fs
                    {
                        self.defs.push(mk(
                            f64::from(k) * 1e3,
                            0,
                            300,
                            true,
                            &[0xAA, 0xAA, 0x2D, 0xD4],
                        ));
                    }
                }
            }
            FRSKY => {
                for (r, kind, mb) in [(31044.0, 1, 22), (70.0e3, 2, 40), (99.97e3, 2, 40)] {
                    if r * 2.5 <= fs {
                        self.defs
                            .push(mk(r, kind, mb, true, &[0xAA, 0xAA, 0xD3, 0x91]));
                    }
                }
            }
            FLYSKY if fs >= 2.5e6 => {
                for msb in [true, false] {
                    self.defs
                        .push(mk(500e3, 3, 40, msb, &[0x54, 0x75, 0xC5, 0x2A]));
                }
            }
            SFHSS if 128_143.0 * 2.5 <= fs => {
                self.defs
                    .push(mk(128_143.0, 4, 15, true, &[0xAA, 0xAA, 0xD3, 0x91]))
            }
            RETICULUM => {
                let bws: Vec<f64> = if self.lora_bw > 0.0 {
                    vec![self.lora_bw]
                } else {
                    vec![125e3, 250e3, 62.5e3]
                };
                let sfs: Vec<u32> = if self.lora_sf > 0 {
                    vec![self.lora_sf]
                } else {
                    (7..=11).collect()
                };
                for bw in bws {
                    if bw * 2.0 > fs {
                        continue;
                    }
                    let ch = Channelizer::new(fs, 0.0, bw);
                    let r = ch.out_rate();
                    let decs = sfs
                        .iter()
                        .map(|&sf| {
                            Demod::new(
                                Params {
                                    sf,
                                    bw_hz: bw,
                                    cr: 5,
                                    preamble: 8,
                                    sync_word: 0x12,
                                    more_sync: Vec::new(),
                                    ldro: auto_ldro(sf, bw),
                                    crc: true,
                                    implicit_len: None,
                                },
                                r,
                            )
                        })
                        .collect();
                    self.chains.push(LoraChain {
                        ch,
                        buf: ChanBuf::default(),
                        decs,
                        off_hz: 0.0,
                        inv: None,
                    });
                }
            }
            ELRS => self.rebuild_elrs(),
            _ => {}
        }
    }

    fn sec(&self) -> f64 {
        self.n_in as f64 / self.fs.max(1.0)
    }

    fn tables(&self, out: &mut RxOutput) {
        let mut dev: Vec<&Device> = self.devices.iter().collect();
        dev.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: format!("{}_links", self.id.0),
            title: format!("{} links", proto_name(self.proto)),
            columns: [
                "Id",
                "Frames",
                "Last type",
                "Last",
                "MHz",
                "Position",
                "First s",
                "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: dev
                .iter()
                .map(|d| {
                    vec![
                        d.id.clone(),
                        d.count.to_string(),
                        d.kind.clone(),
                        d.detail.clone(),
                        format!("{:.4}", d.freq_mhz),
                        d.pos
                            .map(|p| format!("{:.6} {:.6} {:.0} m", p.0, p.1, p.2))
                            .unwrap_or_default(),
                        format!("{:.1}", d.first),
                        format!("{:.1}", d.last),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for RcReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.dirty {
            self.rebuild();
        }
        if !iq.is_empty() {
            self.level = power_db(&iq[..iq.len().min(4096)]);
        }
        let mut blk = std::mem::take(&mut self.blk);
        blk.feed(iq, BLOCK, |b| self.block(b, out));
        self.blk = blk;
        if self.tables_due {
            self.tables_due = false;
            self.tables(out);
        }
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.sec() - self.last_good < 5.0,
            level_db: self.level,
            snr_db: self.last_snr,
            text: format!(
                "{} links, {} frames; {} bursts, {} bad",
                self.devices.len(),
                self.n_ok,
                self.n_bursts,
                self.n_bad
            ),
            decodes: self.n_ok,
        }
    }
    fn reset(&mut self) {
        self.dirty = true;
        self.sik_tail.clear();
        self.reas.clear();
        self.elrs = ElrsLink::default();
    }
    fn params(&self) -> Vec<Param> {
        match self.proto {
            RETICULUM => {
                let bw = ["Auto", "62.5 kHz", "125 kHz", "250 kHz"];
                let sel = match self.lora_bw as u32 {
                    62_500 => 1,
                    125_000 => 2,
                    250_000 => 3,
                    _ => 0,
                };
                vec![
                    Param::choice("bandwidth", "LoRa bandwidth", bw[sel], &bw),
                    Param::int(
                        "sf",
                        "Spreading factor (0 = SF7 - SF11)",
                        i64::from(self.lora_sf),
                        0,
                        12,
                    ),
                ]
            }
            ELRS => self.elrs_param_list(),
            SIK => vec![Param::int(
                "air_kbps",
                "SiK air speed, kbit/s (0 = all)",
                i64::from(self.sik_kbps),
                0,
                250,
            )],
            _ => Vec::new(),
        }
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let i = value.trim().parse::<i64>().unwrap_or(0);
        match key {
            "domain" | "binding_phrase" => self.set_elrs_param(key, value),
            "bandwidth" => {
                self.lora_bw = match value {
                    "62.5 kHz" => 62_500.0,
                    "125 kHz" => 125_000.0,
                    "250 kHz" => 250_000.0,
                    _ => 0.0,
                }
            }
            "sf" => {
                if i != 0 && !(7..=12).contains(&i) {
                    return Err(Error::Unsupported("SF7 - SF12, or 0".into()));
                }
                self.lora_sf = i as u32
            }
            _ => {
                const K: [i64; 14] = [0, 2, 4, 8, 16, 19, 24, 32, 48, 64, 96, 128, 192, 250];
                if !K.contains(&i) {
                    return Err(Error::Unsupported(format!("not a SiK air speed: {i}")));
                }
                self.sik_kbps = i as u32
            }
        }
        self.dirty = true;
        Ok(())
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        let t = (center > 0.0 && f.is_finite()).then_some(f);
        if t != self.tuned_hz {
            self.tuned_hz = t;
            // the ExpressLRS hop channels are placed from the tuned frequency
            self.dirty |= self.proto == ELRS;
        }
    }
}
