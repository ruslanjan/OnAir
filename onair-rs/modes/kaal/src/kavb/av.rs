// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAVB container layer, ported from `core/src/kavb/kavb_av.cpp`: packets ([type:4|stream:4][seq:16][len:16][payload][CRC-32]) packed into
//! cells (one LDPC block each, a first byte that points at the first packet starting in it), cells in FEC groups (Reed-Solomon erasure code,
//! Cauchy matrix), the group profile in the frame header. No video or audio codec: packets are opaque bytes.

use super::phy::{BLOCKS_PER_FRAME, Profile};
use super::rx::RxFrame;
use crate::kris::{self, XorShift64, erasure};
use std::collections::{BTreeMap, VecDeque};

pub const TYPE_VIDEO: u8 = 0;
pub const TYPE_AUDIO: u8 = 1;
pub const TYPE_TEXT: u8 = 2;
pub const TYPE_PICTURE: u8 = 3;
pub const TYPE_DATA: u8 = 4;
pub const PACKET_OVERHEAD: usize = 9;

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct AvPacket {
    pub kind: u8,
    pub stream: u8,
    pub seq: u16,
    pub payload: Vec<u8>,
}

pub fn serialize_packet(p: &AvPacket) -> Vec<u8> {
    let n = p.payload.len().min(65535);
    let mut d = Vec::with_capacity(n + PACKET_OVERHEAD);
    d.push((p.kind << 4) | (p.stream & 15));
    d.extend_from_slice(&p.seq.to_be_bytes());
    d.extend_from_slice(&(n as u16).to_be_bytes());
    d.extend_from_slice(&p.payload[..n]);
    let c = kris::crc32(&d);
    d.extend_from_slice(&c.to_be_bytes());
    d
}

pub enum Parsed {
    Packet(AvPacket, usize),
    NeedMore,
    Invalid,
}

pub fn parse_packet(d: &[u8]) -> Parsed {
    if d.len() < 5 {
        return Parsed::NeedMore;
    }
    let kind = d[0] >> 4;
    if kind > 4 {
        return Parsed::Invalid;
    }
    let len = usize::from(u16::from_be_bytes([d[3], d[4]]));
    let total = 5 + len + 4;
    if d.len() < total {
        return Parsed::NeedMore;
    }
    let got = u32::from_be_bytes([d[5 + len], d[6 + len], d[7 + len], d[8 + len]]);
    if kris::crc32(&d[..5 + len]) != got {
        return Parsed::Invalid;
    }
    Parsed::Packet(
        AvPacket {
            kind,
            stream: d[0] & 15,
            seq: u16::from_be_bytes([d[1], d[2]]),
            payload: d[5..5 + len].to_vec(),
        },
        total,
    )
}

/// (data cells G, parity cells P) of a FEC profile.
pub fn fec_profile(idx: usize) -> (usize, usize) {
    [
        (4, 0),
        (14, 2),
        (12, 4),
        (28, 4),
        (24, 8),
        (6, 2),
        (56, 8),
        (48, 16),
    ][idx & 7]
}

pub fn fec_encode(idx: usize, data: &[Vec<u8>]) -> Vec<Vec<u8>> {
    let (g, p) = fec_profile(idx);
    let n = data.first().map_or(0, |c| c.len());
    if p == 0 || n == 0 || data.len() != g {
        return vec![vec![0; n]; p];
    }
    let flat: Vec<u8> = data.concat();
    let mut par = vec![0u8; p * n];
    if !erasure::encode(g, p, n, &flat, &mut par) {
        return vec![vec![0; n]; p];
    }
    par.chunks(n).map(|c| c.to_vec()).collect()
}

/// `cells`: G + P entries, empty = missing. True when every data cell is present afterwards.
pub fn fec_recover(idx: usize, cells: &mut [Vec<u8>]) -> bool {
    let (g, p) = fec_profile(idx);
    if cells.len() != g + p {
        return false;
    }
    if cells[..g].iter().all(|c| !c.is_empty()) {
        return true;
    }
    let Some(n) = cells.iter().find(|c| !c.is_empty()).map(|c| c.len()) else {
        return false;
    };
    let mut flat = vec![0u8; (g + p) * n];
    let mut present = vec![0u8; g + p];
    for (i, c) in cells.iter().enumerate() {
        if c.len() == n {
            flat[i * n..(i + 1) * n].copy_from_slice(c);
            present[i] = 1;
        }
    }
    if !erasure::recover(g, p, n, &mut flat, &present) {
        return false;
    }
    for (i, c) in cells.iter_mut().enumerate().take(g) {
        if c.is_empty() {
            *c = flat[i * n..(i + 1) * n].to_vec();
        }
    }
    true
}

/// Splits a unit into packets (flag byte: bit 0 first, bit 1 last, bit 2 key; the first carries a 4-byte time in ms).
pub fn fragment_unit(
    kind: u8,
    stream: u8,
    seq: &mut u16,
    pts_ms: u32,
    key: bool,
    unit: &[u8],
    max_payload: usize,
) -> Vec<AvPacket> {
    let mut out = Vec::new();
    let mut pos = 0;
    let mut first = true;
    loop {
        let mut room = if max_payload > 6 { max_payload - 1 } else { 1 };
        let mut pl = vec![0u8];
        if first {
            pl.extend_from_slice(&pts_ms.to_be_bytes());
            room = if room > 4 { room - 4 } else { 1 };
        }
        let take = room.min(unit.len() - pos);
        pl.extend_from_slice(&unit[pos..pos + take]);
        pos += take;
        pl[0] = u8::from(first) | if pos >= unit.len() { 2 } else { 0 } | if key { 4 } else { 0 };
        out.push(AvPacket {
            kind,
            stream,
            seq: *seq,
            payload: pl,
        });
        *seq = seq.wrapping_add(1);
        first = false;
        if pos >= unit.len() {
            break;
        }
    }
    out
}

pub struct Packetiser {
    block_payload: usize,
    fec: usize,
    gbuf: Vec<u8>,
    cell_start: Vec<Option<usize>>,
    fill: usize,
    frames: VecDeque<Vec<u8>>,
    pending: Vec<Vec<u8>>,
    pub frames_out: usize,
}

impl Packetiser {
    pub fn new(p: &Profile, fec: usize) -> Self {
        let (g, _) = fec_profile(fec);
        Packetiser {
            block_payload: p.block_payload_bytes,
            fec: fec & 7,
            gbuf: vec![0xFF; g * (p.block_payload_bytes - 1)],
            cell_start: vec![None; g],
            fill: 0,
            frames: VecDeque::new(),
            pending: Vec::new(),
            frames_out: 0,
        }
    }
    pub fn max_payload(&self) -> usize {
        self.gbuf.len() - PACKET_OVERHEAD
    }
    pub fn push(&mut self, p: &AvPacket) -> bool {
        if p.payload.len() > self.max_payload() {
            return false;
        }
        let d = serialize_packet(p);
        if self.fill + d.len() > self.gbuf.len() {
            self.close_group();
        }
        let cd = self.block_payload - 1;
        let cell = self.fill / cd;
        if self.cell_start[cell].is_none() {
            self.cell_start[cell] = Some(self.fill % cd);
        }
        self.gbuf[self.fill..self.fill + d.len()].copy_from_slice(&d);
        self.fill += d.len();
        if self.fill == self.gbuf.len() {
            self.close_group();
        }
        true
    }
    fn close_group(&mut self) {
        if self.fill == 0 {
            return;
        }
        let cd = self.block_payload - 1;
        let cells: Vec<Vec<u8>> = self
            .cell_start
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let mut c = vec![s.map_or(0xFF, |v| v as u8)];
                c.extend_from_slice(&self.gbuf[i * cd..(i + 1) * cd]);
                c
            })
            .collect();
        let par = fec_encode(self.fec, &cells);
        self.pending.extend(cells);
        self.pending.extend(par);
        while self.pending.len() >= BLOCKS_PER_FRAME {
            let fr: Vec<u8> = self.pending.drain(..BLOCKS_PER_FRAME).flatten().collect();
            self.frames.push_back(fr);
        }
        self.gbuf.fill(0xFF);
        self.cell_start.fill(None);
        self.fill = 0;
    }
    pub fn take_frames(&mut self, flush: bool) -> Vec<Vec<u8>> {
        if flush {
            self.close_group();
        }
        let out: Vec<Vec<u8>> = self.frames.drain(..).collect();
        self.frames_out += out.len();
        out
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct DepStats {
    pub groups_ok: u64,
    pub groups_recovered: u64,
    pub groups_lost: u64,
    pub packets: u64,
    pub packets_dropped: u64,
}

struct Group {
    fec: usize,
    id: usize,
    cells: Vec<Vec<u8>>,
}

pub struct Depacketiser {
    block_payload: usize,
    open: BTreeMap<usize, Group>,
    done_ids: VecDeque<usize>,
    out: Vec<AvPacket>,
    pub stats: DepStats,
}

impl Depacketiser {
    pub fn new(p: &Profile) -> Self {
        Depacketiser {
            block_payload: p.block_payload_bytes,
            open: BTreeMap::new(),
            done_ids: VecDeque::new(),
            out: Vec::new(),
            stats: DepStats::default(),
        }
    }

    pub fn push_frame(&mut self, f: &RxFrame) {
        let cells: Vec<Vec<u8>> = if f.blocks.len() == BLOCKS_PER_FRAME
            && f.prof.block_payload_bytes == self.block_payload
        {
            f.blocks
                .iter()
                .map(|b| if b.ok { b.bytes.clone() } else { Vec::new() })
                .collect()
        } else {
            vec![Vec::new(); BLOCKS_PER_FRAME]
        };
        self.push_cells(f.hdr.seq, f.hdr.fec, &cells);
    }

    pub fn push_cells(&mut self, seq: usize, fec: usize, cells: &[Vec<u8>]) {
        let (g, p) = fec_profile(fec);
        let n = g + p;
        let gf = n / BLOCKS_PER_FRAME;
        let (gid, pos) = (seq / gf, seq % gf);
        if self.done_ids.contains(&gid) {
            return;
        }
        let older: Vec<usize> = self.open.keys().copied().filter(|&k| k != gid).collect();
        for k in older {
            if let Some(mut grp) = self.open.remove(&k) {
                self.finish(&mut grp);
            }
        }
        let grp = self.open.entry(gid).or_insert_with(|| Group {
            fec,
            id: gid,
            cells: vec![Vec::new(); n],
        });
        if grp.fec != fec {
            return;
        }
        for (b, c) in cells.iter().enumerate().take(BLOCKS_PER_FRAME) {
            let slot = &mut grp.cells[pos * BLOCKS_PER_FRAME + b];
            if slot.is_empty() && !c.is_empty() {
                *slot = c.clone();
            }
        }
        if grp.cells[..g].iter().all(|c| !c.is_empty())
            && let Some(mut grp) = self.open.remove(&gid)
        {
            self.finish(&mut grp);
        }
    }

    pub fn flush(&mut self) {
        let all: Vec<usize> = self.open.keys().copied().collect();
        for k in all {
            if let Some(mut grp) = self.open.remove(&k) {
                self.finish(&mut grp);
            }
        }
    }

    pub fn take_packets(&mut self) -> Vec<AvPacket> {
        std::mem::take(&mut self.out)
    }

    fn finish(&mut self, grp: &mut Group) {
        self.done_ids.push_back(grp.id);
        if self.done_ids.len() > 16 {
            self.done_ids.pop_front();
        }
        let (g, _) = fec_profile(grp.fec);
        let missing = grp.cells[..g].iter().filter(|c| c.is_empty()).count();
        let recovered = missing > 0 && fec_recover(grp.fec, &mut grp.cells);
        if missing == 0 {
            self.stats.groups_ok += 1;
        } else if recovered {
            self.stats.groups_recovered += 1;
        } else {
            self.stats.groups_lost += 1;
        }
        let cd = self.block_payload - 1;
        let cells = &grp.cells;
        let mut i = 0;
        while i < g {
            if cells[i].len() != cd + 1 {
                i += 1;
                continue;
            }
            let mut j = i;
            while j + 1 < g && cells[j + 1].len() == cd + 1 {
                j += 1;
            }
            let start = if i == 0 {
                Some((0, 0))
            } else {
                (i..=j)
                    .find(|&c| cells[c][0] != 0xFF)
                    .map(|c| (c, usize::from(cells[c][0])))
            };
            if let Some((c0, off0)) = start {
                let bytes: Vec<u8> = (c0..=j)
                    .flat_map(|c| cells[c][1..].iter().copied())
                    .collect();
                let mut pos = off0;
                while pos < bytes.len() {
                    if bytes[pos] == 0xFF {
                        break;
                    }
                    match parse_packet(&bytes[pos..]) {
                        Parsed::Packet(pk, used) => {
                            self.out.push(pk);
                            self.stats.packets += 1;
                            pos += used;
                        }
                        Parsed::NeedMore => {
                            self.stats.packets_dropped += 1;
                            break;
                        }
                        Parsed::Invalid => {
                            self.stats.packets_dropped += 1;
                            let cur = c0 + pos / cd;
                            pos = (cur + 1..=j)
                                .find(|&c| cells[c][0] != 0xFF)
                                .map_or(bytes.len(), |c| (c - c0) * cd + usize::from(cells[c][0]));
                        }
                    }
                }
            }
            i = j + 1;
        }
        if self.out.len() > 4096 {
            let extra = self.out.len() - 4096;
            self.out.drain(..extra);
        }
    }
}

/// Bits per second for packets (after LDPC, CRC, preamble, header, pilots, the cell byte and the parity cells).
pub fn packet_bps(p: &Profile, fec: usize) -> f64 {
    let (g, par) = fec_profile(fec);
    let phy = (p.frame_payload_bytes() * 8) as f64 / p.frame_seconds();
    phy * (p.block_payload_bytes - 1) as f64 / p.block_payload_bytes as f64 * g as f64
        / (g + par) as f64
}

/// Video units (30 per second, a key unit 5 x larger every 30) and 20 ms audio units, as packets. Bytes are a function of (stream, unit).
pub struct SyntheticAv {
    video_bps: f64,
    audio_bps: f64,
    max_payload: usize,
    v_unit: u32,
    a_unit: u32,
    pub v_t: f64,
    pub a_t: f64,
    v_seq: u16,
    a_seq: u16,
    q: VecDeque<AvPacket>,
}

impl SyntheticAv {
    pub fn new(video_bps: f64, audio_bps: f64, max_payload: usize) -> Self {
        SyntheticAv {
            video_bps,
            audio_bps,
            max_payload,
            v_unit: 0,
            a_unit: 0,
            v_t: 0.0,
            a_t: 0.0,
            v_seq: 0,
            a_seq: 0,
            q: VecDeque::new(),
        }
    }
    pub fn unit_bytes(stream: u8, unit: u32, n: usize) -> Vec<u8> {
        let mut g = XorShift64::raw(
            (u64::from(stream) << 40)
                ^ u64::from(unit).wrapping_mul(0x9E37_79B9_7F4A_7C15)
                ^ 0x123_4567,
        );
        (0..n).map(|_| (g.next() >> 24) as u8).collect()
    }
    pub fn time(&self) -> f64 {
        self.v_t.max(self.a_t)
    }
    pub fn next_packet(&mut self) -> AvPacket {
        if self.q.is_empty() {
            const FPS: f64 = 30.0;
            const KEY: u32 = 30;
            if self.v_t <= self.a_t {
                let key = self.v_unit.is_multiple_of(KEY);
                let base = self.video_bps / 8.0 / FPS * f64::from(KEY) / (f64::from(KEY) + 4.0);
                let n = if key { 5.0 * base } else { base } as usize;
                let u = Self::unit_bytes(0, self.v_unit, n);
                self.q.extend(fragment_unit(
                    TYPE_VIDEO,
                    0,
                    &mut self.v_seq,
                    (self.v_t * 1000.0) as u32,
                    key,
                    &u,
                    self.max_payload,
                ));
                self.v_unit += 1;
                self.v_t += 1.0 / FPS;
            } else {
                let u = Self::unit_bytes(1, self.a_unit, (self.audio_bps / 8.0 * 0.02) as usize);
                self.q.extend(fragment_unit(
                    TYPE_AUDIO,
                    0,
                    &mut self.a_seq,
                    (self.a_t * 1000.0) as u32,
                    true,
                    &u,
                    self.max_payload,
                ));
                self.a_unit += 1;
                self.a_t += 0.02;
            }
        }
        self.q.pop_front().unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn packets_groups_and_recovery() {
        let p = Profile::new(0, false);
        for fec in [0usize, 1, 5] {
            let mut pk = Packetiser::new(&p, fec);
            let sent: Vec<AvPacket> = (0..40u16)
                .map(|i| AvPacket {
                    kind: TYPE_DATA,
                    stream: 1,
                    seq: i,
                    payload: vec![i as u8; 50 + 13 * usize::from(i)],
                })
                .collect();
            for s in &sent {
                assert!(pk.push(s));
            }
            let frames = pk.take_frames(true);
            let mut dep = Depacketiser::new(&p);
            let (g, par) = fec_profile(fec);
            let per_group = (g + par) / BLOCKS_PER_FRAME;
            for (i, fr) in frames.iter().enumerate() {
                let mut cells: Vec<Vec<u8>> = fr
                    .chunks(p.block_payload_bytes)
                    .map(|c| c.to_vec())
                    .collect();
                // with parity: lose one cell of every group
                if par > 0 && i % per_group == 0 {
                    cells[1].clear();
                }
                dep.push_cells(i, fec, &cells);
            }
            dep.flush();
            assert_eq!(dep.take_packets(), sent, "fec {fec}");
        }
    }
}
