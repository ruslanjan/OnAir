// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Radio-control and mesh link monitor, one protocol per mode: Reticulum / RNode (LoRa, the mesh crate's demodulator: one channel
//! filter per bandwidth, one demodulator per spreading factor), and the FSK / DSSS links sharing one burst finder over the whole
//! capture (MAVLink on SiK radios, FrSky D8 / D16, FlySky AFHDS / 2A, Futaba S-FHSS, Spektrum DSM2 / DSMX: every hop channel inside
//! the band is heard). Receive only. Port of core/src/rclink/rc_rx.cpp.

use super::dsm::*;
use super::fsk::*;
use super::proto::*;
use crate::util::{Blocker, hex_compact, power_db};
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_mode_mesh::phy::{ChanBuf, Channelizer, Demod, Params, RxFrame, auto_ldro};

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
                                },
                                r,
                            )
                        })
                        .collect();
                    self.chains.push(LoraChain {
                        ch,
                        buf: ChanBuf::default(),
                        decs,
                    });
                }
            }
            _ => {}
        }
    }

    fn sec(&self) -> f64 {
        self.n_in as f64 / self.fs.max(1.0)
    }

    fn add_frame(&mut self, d: Decoded, freq_hz: f64, snr: f32, raw: &[u8], out: &mut RxOutput) {
        let t = self.sec();
        self.n_ok += 1;
        self.last_good = t;
        self.last_snr = Some(snr);
        self.tables_due = true;
        let has_centre = self.tuned_hz.is_some();
        let freq = if has_centre {
            format!("{:.4} MHz", freq_hz / 1e6)
        } else {
            format!("{:+.1} kHz", freq_hz / 1e3)
        };
        let mut dec = Decode::new(
            self.id,
            format!("{} {} {}: {}", d.kind, proto_name(d.proto), d.id, d.detail),
        )
        .field("protocol", proto_name(d.proto))
        .field("id", &d.id)
        .field("type", &d.kind)
        .field("detail", &d.detail)
        .field("frequency", &freq)
        .field("snr_db", format!("{snr:.1}"))
        .field("encrypted", d.encrypted)
        .field("time_s", format!("{t:.4}"));
        if !raw.is_empty() {
            dec = dec.field("hex", hex_compact(&raw[..raw.len().min(64)]));
        }
        if let Some(v) = d.volt {
            dec = dec.field("battery_v", format!("{v:.2}"));
        }
        if let Some(a) = d.rel_alt {
            dec = dec.field("rel_alt_m", format!("{a:.1}"));
        }
        if let Some((lat, lon, alt)) = d.pos {
            dec = dec.field("alt_m", format!("{alt:.1}")).at(lat, lon);
        }
        out.decodes.push(dec);
        let i = match self.devices.iter().position(|x| x.id == d.id) {
            Some(i) => i,
            None => {
                if self.devices.len() >= DEV_MAX {
                    let old = (0..self.devices.len())
                        .min_by(|&a, &b| self.devices[a].last.total_cmp(&self.devices[b].last))
                        .unwrap_or(0);
                    self.devices.remove(old);
                }
                self.devices.push(Device {
                    id: d.id.clone(),
                    first: t,
                    ..Device::default()
                });
                self.devices.len() - 1
            }
        };
        let dv = &mut self.devices[i];
        dv.count += 1;
        dv.last = t;
        dv.kind = d.kind;
        dv.detail = d.detail;
        dv.freq_mhz = freq_hz / 1e6;
        if d.pos.is_some() {
            dv.pos = d.pos;
        }
    }

    fn block(&mut self, x: &[Complex32], out: &mut RxOutput) {
        if !self.defs.is_empty() || self.proto == DSM {
            let mut b = std::mem::take(&mut self.bursts);
            b.clear();
            self.finder.feed(x, &mut b);
            for burst in &b {
                self.on_burst(burst, out);
            }
            self.bursts = b;
            if !self.dsm_pend.is_empty() {
                let budget = ((2.0 * x.len() as f64 / self.fs * 1000.0) as usize).max(4);
                self.dsm_drain(false, budget, out);
            }
            let keep = self
                .dsm_pend
                .iter()
                .map(|b| b.start - self.dsm_need())
                .min()
                .unwrap_or(i64::MAX);
            self.finder.trim(keep);
        }
        let mut frames = std::mem::take(&mut self.frames);
        for ci in 0..self.chains.len() {
            let c = &mut self.chains[ci];
            c.ch.process(x, &mut c.buf);
            let mut keep = c.buf.end();
            for j in 0..c.decs.len() {
                let c = &mut self.chains[ci];
                frames.clear();
                c.decs[j].process(&c.buf, &mut frames);
                keep = keep.min(c.decs[j].oldest_needed());
                for f in frames.drain(..) {
                    self.on_lora(ci * 16 + j, f, out);
                }
            }
            let c = &mut self.chains[ci];
            c.buf.trim(keep);
        }
        self.frames = frames;
        self.n_in += x.len() as i64;
    }

    fn on_lora(&mut self, key: usize, f: RxFrame, out: &mut RxOutput) {
        if !f.crc_ok {
            return;
        }
        let st = match self.reas.iter().position(|r| r.0 == key) {
            Some(i) => &mut self.reas[i].1,
            None => {
                self.reas.push((key, RnodeReassembly::default()));
                let n = self.reas.len() - 1;
                &mut self.reas[n].1
            }
        };
        let Some(pkt) = rnode_unframe(&f.payload, st) else {
            return;
        };
        let d = reticulum_parse(&pkt);
        if d.ok {
            let fq = self.centre() + f.cfo_hz;
            self.add_frame(d, fq, f.snr_db as f32, &pkt, out);
        } else {
            self.n_bad += 1;
        }
    }

    fn on_burst(&mut self, b: &Burst, out: &mut RxOutput) {
        self.n_bursts += 1;
        if self.proto == DSM && self.fs >= 4e6 && b.bw_hz < 3.5e6 {
            if self.dsm_pend.len() >= 64 {
                self.dsm_pend.remove(0);
            }
            self.dsm_pend.push(*b);
            return;
        }
        let defs = self.defs.clone();
        for d in &defs {
            if b.bw_hz > 8.0 * d.rate + 200e3 {
                continue;
            }
            let (disc, actual) = discriminate(&self.finder, b, 1.2 * d.rate + 20e3, 8.0 * d.rate);
            if actual < 2.0 * d.rate || disc.is_empty() {
                continue;
            }
            let sps = actual / d.rate;
            let Some(hit) = find_sync(&disc, sps, &d.pattern, 1, d.kind == 3) else {
                continue;
            };
            let bytes = slice_bytes(&disc, sps, &hit, d.max_bytes, d.msb_first);
            if self.handle(d, &bytes, b, out) {
                break;
            }
        }
    }

    fn handle(&mut self, d: &FskDef, bytes: &[u8], b: &Burst, out: &mut RxOutput) -> bool {
        let f = self.centre() + b.freq_hz;
        if d.kind == 0 {
            let Some(s) = sik_parse(bytes) else {
                return false;
            };
            let i = match self.sik_tail.iter().position(|t| t.0 == s.net_id) {
                Some(i) => i,
                None => {
                    if self.sik_tail.len() >= 16 {
                        self.sik_tail.remove(0);
                    }
                    self.sik_tail.push((s.net_id, Vec::new()));
                    self.sik_tail.len() - 1
                }
            };
            self.sik_tail[i].1.extend_from_slice(&s.data);
            let tail = self.sik_tail[i].1.clone();
            let (frames, used) = mavlink_scan(&tail);
            let any = !frames.is_empty();
            for mut x in frames {
                x.id = format!("net {}, {}", s.net_id, x.id);
                self.add_frame(x, f, b.snr_db, &tail[..used], out);
            }
            let t = &mut self.sik_tail[i].1;
            t.drain(..used.min(t.len()));
            if t.len() > 300 {
                t.clear();
            }
            if !any {
                let x = Decoded {
                    ok: true,
                    proto: SIK,
                    id: format!("net {}", s.net_id),
                    kind: if s.golay {
                        "SiK packet (ECC)"
                    } else {
                        "SiK packet"
                    }
                    .into(),
                    detail: format!(
                        "{} bytes, window {}, bonus {}, resend {}",
                        s.data.len(),
                        s.window,
                        u8::from(s.bonus),
                        u8::from(s.resend)
                    ),
                    ..Decoded::default()
                };
                self.add_frame(x, f, b.snr_db, &s.data, out);
            }
            return true;
        }
        let x = match d.kind {
            1 => frsky_d8_parse(bytes),
            2 => frsky_x_parse(bytes),
            4 => sfhss_parse(bytes),
            _ => flysky_parse(bytes),
        };
        if !x.ok {
            return false;
        }
        let raw = if d.kind == 1 {
            &bytes[..bytes.len().min(20)]
        } else {
            bytes
        };
        self.add_frame(x, f, b.snr_db, raw, out);
        true
    }

    fn dsm_need(&self) -> i64 {
        ((24 + 128 + 19 * 64 + 96) as f64 * self.fs / 1e6) as i64
    }

    fn dsm_drain(&mut self, all: bool, mut budget: usize, out: &mut RxOutput) {
        self.dsm_pend.sort_by_key(|b| b.start);
        let need = self.dsm_need();
        let mut i = 0;
        while i < self.dsm_pend.len() {
            let b0 = self.dsm_pend[i];
            if !all && b0.start + need > self.finder.end() {
                break;
            }
            if b0.start >= self.dsm_done_span.0 && b0.start <= self.dsm_done_span.1 {
                i += 1;
                continue;
            }
            let mut fq = vec![b0.freq_hz];
            if let Some(c) = self.tuned_hz {
                let ch = 2400e6 + ((c + b0.freq_hz - 2400e6) / 1e6).round() * 1e6 - c;
                if (ch - b0.freq_hz).abs() > 50e3 {
                    fq.push(ch);
                }
            }
            fq.push(b0.freq_hz - 400e3);
            fq.push(b0.freq_hz + 400e3);
            if budget < fq.len() {
                break;
            }
            for f in fq {
                budget -= 1;
                let b = Burst {
                    freq_hz: f,
                    start: (b0.start - need).max(self.finder.begin()),
                    end: (b0.start + need).min(self.finder.end()),
                    ..b0
                };
                if self.dsm_try(&b, out) {
                    break;
                }
            }
            i += 1;
        }
        self.dsm_pend.drain(..i);
    }

    fn dsm_try(&mut self, b: &Burst, out: &mut RxOutput) -> bool {
        let (disc, actual) = discriminate(&self.finder, b, 1.3e6, 4e6);
        if actual < 3.5e6 || disc.is_empty() {
            return false;
        }
        let sps = actual / 1e6;
        let mut best: Option<(SyncHit, usize, usize)> = None;
        for row in 0..5 {
            for col in 0..8 {
                let k = dsm_codes(row, col);
                let pat: Vec<u8> = (0..64)
                    .map(|j| (k.sop >> j & 1) as u8)
                    .chain((0..64).map(|j| (!k.sop >> j & 1) as u8))
                    .collect();
                if let Some(h) = find_sync(&disc, sps, &pat, 16, false)
                    && best.is_none_or(|(bh, _, _)| h.errors < bh.errors)
                {
                    best = Some((h, row, col));
                }
            }
        }
        let Some((hit, row, col)) = best else {
            return false;
        };
        let k = dsm_codes(row, col);
        let chips = slice_bytes(&disc, sps, &hit, 19 * 8, false);
        if chips.len() < 19 * 8 {
            return false;
        }
        let mut v = [0u8; 19];
        for (s, vs) in v.iter_mut().enumerate() {
            let c = u64::from_le_bytes(chips[8 * s..8 * s + 8].try_into().unwrap_or([0; 8]));
            let (x, e) = dsm_despread(&k, c);
            if e > 14 {
                return false;
            }
            *vs = x;
        }
        if v[0] != 16 {
            return false;
        }
        let cfo = hit.offset * actual / (2.0 * std::f64::consts::PI);
        if cfo.abs() > 600e3 {
            return false;
        }
        let at = b.start + (hit.position * (self.fs / 4e6).floor().max(1.0)).round() as i64;
        if self
            .dsm_done
            .iter()
            .any(|w| at > w.0 - (64.0 * self.fs / 1e6) as i64 && at < w.1)
        {
            return true;
        }
        let f = self.centre() + b.freq_hz + cfo;
        let rf = self.tuned_hz.and_then(|_| {
            let n = ((f - 2400e6) / 1e6).round();
            ((0.0..80.0).contains(&n) && (f - 2400e6 - n * 1e6).abs() < 300e3).then_some(n as i32)
        });
        let mut x = dsm_parse(&v[1..], rf, Some(row));
        if !x.ok {
            return false;
        }
        self.dsm_done_span = (
            at - (160.0 * self.fs / 1e6) as i64,
            at + (19.0 * 64.0 * self.fs / 1e6) as i64,
        );
        self.dsm_done.push((at, self.dsm_done_span.1));
        if self.dsm_done.len() > 16 {
            self.dsm_done.remove(0);
        }
        x.detail += &format!(", pn row {row}, SOP column {col}");
        self.add_frame(x, f, b.snr_db, &v[1..], out);
        true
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
        }
    }
}
