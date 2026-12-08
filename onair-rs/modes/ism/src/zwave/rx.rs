// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Z-Wave receiver: one channel per covered frequency of the region (R1 / R2 / R3 share a channel when they are 20 kHz apart),
//! each mixed down and decimated to about 400 kHz; a burst detector on the channel power; then the chips by tone energy
//! (noncoherent, the default) or by the discriminator, the bits (Manchester for R1), the start of frame and the check. Port of
//! core/src/zwave/zwave_rx.cpp without the S0 decryption (it needs the key store), the topology map and the wire tap.

use super::proto::{self, Frame, HDR_ACK, HDR_MULTICAST};
use crate::util::{Ddc, lowpass};
use onair_core::{
    Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::BTreeMap;
use std::f64::consts::PI;

const CHAN_RATE: f64 = 400e3;
const MAX_BURST_SEC: f64 = 0.25;
const BURST_ON: f32 = 3.0;
const BURST_OFF: f32 = 1.8;
const NET_MAX: usize = 64;
const NODE_MAX: usize = 512;

/// A frame found in a burst.
#[derive(Clone, Debug)]
pub struct Decoded {
    pub f: Frame,
    pub rate: i32,
    pub mpdu: Vec<u8>,
}

/// Look for a start of frame (after at least 11 clean preamble bits) and a frame with a good check.
fn search_frames(bits: &[u8], rate: i32, saw_sof: &mut bool) -> Option<Decoded> {
    let sof = proto::sof_byte(rate);
    let chk = proto::check_octets(rate);
    let mut p = 12;
    while p + 8 + 8 * 9 <= bits.len() {
        let v = bits[p..p + 8].iter().fold(0u8, |a, &b| (a << 1) | b);
        if v == sof && (p - 11..p).filter(|&i| bits[i] == bits[i - 1]).count() <= 1 {
            let q = p + 8;
            let byte_at = |k: usize| {
                bits[q + k * 8..q + k * 8 + 8]
                    .iter()
                    .fold(0u8, |a, &b| (a << 1) | b)
            };
            let len = byte_at(7) as usize;
            if len >= 9 + chk && len <= proto::max_length(rate) && q + len * 8 <= bits.len() {
                *saw_sof = true;
                let m: Vec<u8> = (0..len).map(byte_at).collect();
                if let Some(f) = proto::parse(&m, rate)
                    && f.check_ok
                {
                    return Some(Decoded { f, rate, mpdu: m });
                }
            }
        }
        p += 1;
    }
    None
}

/// The chips of rate `rate` from sample `a` of the burst: by the frequency `d` (Hz per sample), or with `x` given by the
/// energy at the upper tone against the lower one over a chip.
fn decode_rate(
    d: &[f32],
    a: usize,
    rate: i32,
    fs: f64,
    x: Option<(&[Complex32], f64)>,
    saw_sof: &mut bool,
) -> Option<Decoded> {
    let spc = fs / proto::chip_rate(rate);
    let w = spc.round().max(1.0) as usize;
    if d.len() < a + (40.0 * spc) as usize + w {
        return None;
    }
    let n = d.len();
    let mut ps = vec![0f64; n + 1];
    let mut pu: Vec<(f64, f64)> = Vec::new();
    let mut pl: Vec<(f64, f64)> = Vec::new();
    if let Some((x, cfo)) = x {
        let dev = if rate == 3 { 29e3 } else { 20e3 };
        pu = vec![(0.0, 0.0); n + 1];
        pl = vec![(0.0, 0.0); n + 1];
        let wu = -2.0 * PI * (cfo + dev) / fs;
        let wl = -2.0 * PI * (cfo - dev) / fs;
        for i in 0..n {
            let (re, im) = (x[i].re as f64, x[i].im as f64);
            let (cu, su) = ((wu * i as f64).cos(), (wu * i as f64).sin());
            let (cl, sl) = ((wl * i as f64).cos(), (wl * i as f64).sin());
            pu[i + 1] = (pu[i].0 + re * cu - im * su, pu[i].1 + re * su + im * cu);
            pl[i + 1] = (pl[i].0 + re * cl - im * sl, pl[i].1 + re * sl + im * cl);
        }
    } else {
        for i in 0..n {
            ps[i + 1] = ps[i] + d[i] as f64;
        }
    }
    let m = |pos: f64| -> f64 {
        let i = pos.round() as i64;
        if i < w as i64 || i >= n as i64 {
            return 0.0;
        }
        let i = i as usize;
        if !pu.is_empty() {
            let e = |v: &[(f64, f64)]| {
                (v[i + 1].0 - v[i + 1 - w].0).powi(2) + (v[i + 1].1 - v[i + 1 - w].1).powi(2)
            };
            let (eu, el) = (e(&pu), e(&pl));
            let t = eu + el;
            return if t > 0.0 { (eu - el) / t } else { 0.0 };
        }
        (ps[i + 1] - ps[i + 1 - w]) / w as f64
    };
    let (mut best, mut bphi) = (-1.0, 0.0);
    let mut phi = 0.0;
    while phi < spc {
        let s: f64 = (1..=16)
            .map(|k| m(a as f64 + phi + k as f64 * spc).abs())
            .sum();
        if s > best {
            best = s;
            bphi = phi;
        }
        phi += 0.5;
    }
    let mut chips = Vec::new();
    let mut k = 0usize;
    loop {
        let pos = a as f64 + bphi + k as f64 * spc;
        if pos >= n as f64 - 1.0 {
            break;
        }
        chips.push(u8::from(m(pos) > 0.0));
        k += 1;
    }
    for inv in 0..2u8 {
        if rate == 1 {
            for al in 0..2 {
                let bits: Vec<u8> = chips[al..]
                    .chunks_exact(2)
                    .map(|c| u8::from((c[0] ^ inv) > (c[1] ^ inv)))
                    .collect();
                if let Some(r) = search_frames(&bits, rate, saw_sof) {
                    return Some(r);
                }
            }
        } else {
            let bits: Vec<u8> = chips.iter().map(|&c| c ^ inv).collect();
            if let Some(r) = search_frames(&bits, rate, saw_sof) {
                return Some(r);
            }
        }
    }
    None
}

struct Group {
    mhz: f64,
    /// Bit r: rate r is decoded here.
    mask: u8,
    ddc: Ddc,
    chan_rate: f64,
    pe: f32,
    nz: f32,
    nz_init: u32,
    above: u32,
    below: u32,
    in_burst: bool,
    hist: Vec<Complex32>,
    hpos: usize,
    hfill: usize,
    cur: Vec<Complex32>,
    s0: usize,
    nz_at_start: f32,
    ybuf: Vec<Complex32>,
}

#[derive(Clone, Debug, Default)]
struct Network {
    frames: u64,
    encrypted: u64,
    controller: bool,
    last_sec: f64,
}

#[derive(Clone, Debug, Default)]
struct Node {
    sent: u64,
    received: u64,
    encrypted: u64,
    rate: i32,
    last_cc: String,
    last_sec: f64,
}

pub struct ZwaveReceiver {
    mode: ModeId,
    rate: f64,
    region_set: String,
    tone_chips: bool,
    center: f64,
    groups: Vec<Group>,
    region_used: &'static str,
    n_samp: u64,
    ok: u64,
    bad: u64,
    bursts: u64,
    enc_s0: u64,
    enc_s2: u64,
    snr_ema: Option<f32>,
    level_db: f32,
    last_good: f64,
    nets: BTreeMap<u32, Network>,
    nodes: BTreeMap<(u32, u8), Node>,
    changed: bool,
}

impl ZwaveReceiver {
    pub fn new(mode: ModeId, rate: f64) -> ZwaveReceiver {
        let mut r = ZwaveReceiver {
            mode,
            rate,
            region_set: "auto".into(),
            tone_chips: true,
            center: 0.0,
            groups: Vec::new(),
            region_used: "EU",
            n_samp: 0,
            ok: 0,
            bad: 0,
            bursts: 0,
            enc_s0: 0,
            enc_s2: 0,
            snr_ema: None,
            level_db: -120.0,
            last_good: -1e9,
            nets: BTreeMap::new(),
            nodes: BTreeMap::new(),
            changed: false,
        };
        r.rebuild();
        r
    }

    fn now(&self) -> f64 {
        self.n_samp as f64 / self.rate
    }

    fn rebuild(&mut self) {
        let fs = self.rate;
        let centre = if self.center > 0.0 {
            self.center
        } else {
            super::DEFAULT_HZ
        };
        let covered = |mhz: f64| (mhz * 1e6 - centre).abs() < 0.45 * fs;
        let reg = proto::region(&self.region_set).unwrap_or_else(|| {
            let mut best = &proto::REGIONS[0];
            let mut bn = 0;
            for r in &proto::REGIONS {
                let n = r.chans.iter().filter(|c| covered(c.0)).count();
                if n > bn {
                    bn = n;
                    best = r;
                }
            }
            best
        });
        self.region_used = reg.id;
        self.groups.clear();
        for &(mhz, rate) in &reg.chans {
            if !covered(mhz) {
                continue;
            }
            if let Some(g) = self.groups.iter_mut().find(|g| (g.mhz - mhz).abs() < 0.06) {
                g.mask |= 1 << rate;
                continue;
            }
            let d = ((fs / CHAN_RATE).round() as usize).max(1);
            let taps = lowpass(8 * d + 1, (110e3 / fs).min(0.45));
            self.groups.push(Group {
                mhz,
                mask: 1 << rate,
                ddc: Ddc::new(fs, mhz * 1e6 - centre, d, taps),
                chan_rate: fs / d as f64,
                pe: 0.0,
                nz: 0.0,
                nz_init: 0,
                above: 0,
                below: 0,
                in_burst: false,
                hist: vec![Complex32::default(); 512],
                hpos: 0,
                hfill: 0,
                cur: Vec::new(),
                s0: 0,
                nz_at_start: 0.0,
                ybuf: Vec::new(),
            });
        }
    }

    fn burst_done(&mut self, gi: usize, out: &mut RxOutput) {
        let g = &self.groups[gi];
        let fs = g.chan_rate;
        let l = g.cur.len();
        if l < 400 {
            return;
        }
        self.bursts += 1;
        let mut d = vec![0f32; l];
        for i in 1..l {
            d[i] = ((g.cur[i] * g.cur[i - 1].conj()).arg() as f64 * fs / (2.0 * PI)) as f32;
        }
        let a = g.s0 + (0.0004 * fs) as usize;
        let e = l.min(g.s0 + (0.0024 * fs) as usize);
        let mut cfo = 0.0;
        if e > a + 20 {
            cfo = d[a..e].iter().map(|&v| v as f64).sum::<f64>() / (e - a) as f64;
        }
        for v in d.iter_mut() {
            *v -= cfo as f32;
        }
        let pb = l.min(g.s0 + (0.0004 * fs) as usize);
        let pend = if l > 200 { l - 160 } else { l };
        let (mut pw, mut np) = (0f64, 0usize);
        for v in &g.cur[pb.min(pend)..pend] {
            pw += v.norm_sqr() as f64;
            np += 1;
        }
        let pw = if np > 0 { pw / np as f64 } else { 0.0 };
        let level_db = (10.0 * (pw + 1e-20).log10()) as f32;
        let snr = (10.0
            * (pw / (g.nz_at_start as f64).max(1e-20) - 1.0)
                .max(1e-3)
                .log10()) as f32;
        let mut best = None;
        let mut saw = false;
        for r in 1..=3 {
            if g.mask & (1 << r) == 0 {
                continue;
            }
            let mut sof = false;
            let mut dec = if self.tone_chips {
                decode_rate(&d, a, r, fs, Some((&g.cur, cfo)), &mut sof)
            } else {
                None
            };
            if dec.is_none() {
                dec = decode_rate(&d, a, r, fs, None, &mut sof);
            }
            if dec.is_some() {
                best = dec;
                break;
            }
            saw |= sof;
        }
        let mhz = g.mhz;
        match best {
            Some(dec) => self.add_frame(mhz, dec, level_db, snr, cfo, out),
            None => {
                if saw {
                    self.bad += 1;
                }
            }
        }
    }

    fn add_frame(
        &mut self,
        mhz: f64,
        dec: Decoded,
        level_db: f32,
        snr: f32,
        cfo: f64,
        out: &mut RxOutput,
    ) {
        let f = &dec.f;
        let now = self.now();
        self.ok += 1;
        self.last_good = now;
        self.level_db = level_db;
        self.snr_ema = Some(match self.snr_ema {
            None => snr,
            Some(s) => 0.8 * s + 0.2 * snr,
        });
        let enc = proto::encryption(&f.payload);
        if enc == 1 {
            self.enc_s0 += 1;
        } else if enc == 2 {
            self.enc_s2 += 1;
        }
        let home = format!("{:08X}", f.home_id);
        let dst = if f.header_type == HDR_MULTICAST {
            f.group
                .iter()
                .map(|g| g.to_string())
                .collect::<Vec<_>>()
                .join(",")
        } else {
            proto::node_text(f.dst)
        };
        let kind = if f.routed {
            "routed"
        } else {
            proto::header_name(f.header_type)
        };
        let text = proto::describe(f);
        let summary = format!(
            "{home} {} > {dst} {kind}{}{text}",
            f.src,
            if text.is_empty() { "" } else { ": " }
        );
        out.decodes.push(
            Decode::new(self.mode, summary)
                .field("home_id", &home)
                .field("source", f.src)
                .field("destination", &dst)
                .field("frame", kind)
                .field(
                    "rate",
                    format!(
                        "R{} ({:.1} kbit/s)",
                        dec.rate,
                        proto::bit_rate(dec.rate) / 1e3
                    ),
                )
                .field("sequence", f.seq)
                .field("ack_requested", f.ack_req)
                .field("encryption", ["none", "S0", "S2"][enc as usize])
                .field("command", &text)
                .field("frequency_mhz", format!("{mhz:.3}"))
                .field("cfo_khz", format!("{:.1}", cfo / 1e3))
                .field("level_db", format!("{level_db:.1}"))
                .field("snr_db", format!("{snr:.1}"))
                .field("hex", proto::hex(&dec.mpdu)),
        );
        let nt = self.nets.entry(f.home_id).or_default();
        nt.frames += 1;
        if enc != 0 {
            nt.encrypted += 1;
        }
        nt.last_sec = now;
        if f.src == 1 {
            nt.controller = true;
        }
        let s = self.nodes.entry((f.home_id, f.src)).or_default();
        s.sent += 1;
        if enc != 0 {
            s.encrypted += 1;
        }
        s.rate = dec.rate;
        s.last_sec = now;
        if !f.payload.is_empty() && f.header_type != HDR_ACK && !f.routed {
            let n = proto::cc_name(f.payload[0]);
            s.last_cc = if n.is_empty() {
                format!("0x{:02X}", f.payload[0])
            } else {
                n.to_owned()
            };
        }
        let dsts: Vec<i32> = if f.header_type == HDR_MULTICAST {
            f.group.clone()
        } else {
            vec![f.dst]
        };
        for dn in dsts {
            if (1..=232).contains(&dn) {
                self.nodes
                    .entry((f.home_id, dn as u8))
                    .or_default()
                    .received += 1;
            }
        }
        while self.nets.len() > NET_MAX {
            let k = *self
                .nets
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|e| e.0)
                .unwrap_or(&0);
            self.nets.remove(&k);
        }
        while self.nodes.len() > NODE_MAX {
            let k = *self
                .nodes
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                .map(|e| e.0)
                .unwrap_or(&(0, 0));
            self.nodes.remove(&k);
        }
        self.changed = true;
    }

    fn tables(&self, out: &mut RxOutput) {
        let now = self.now();
        let col = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "networks".into(),
            title: "Z-Wave networks".into(),
            columns: col(&[
                "Home ID",
                "Frames",
                "Encrypted",
                "Nodes",
                "Controller heard",
                "Age s",
            ]),
            rows: self
                .nets
                .iter()
                .map(|(h, n)| {
                    vec![
                        format!("{h:08X}"),
                        n.frames.to_string(),
                        n.encrypted.to_string(),
                        self.nodes.keys().filter(|k| k.0 == *h).count().to_string(),
                        if n.controller { "yes" } else { "no" }.into(),
                        format!("{:.0}", now - n.last_sec),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "nodes".into(),
            title: "Z-Wave nodes".into(),
            columns: col(&[
                "Home ID",
                "Node",
                "Role",
                "Sent",
                "Received",
                "Encrypted",
                "Rate",
                "Last command class",
                "Age s",
            ]),
            rows: self
                .nodes
                .iter()
                .map(|((h, id), n)| {
                    vec![
                        format!("{h:08X}"),
                        id.to_string(),
                        if *id == 1 { "controller" } else { "node" }.into(),
                        n.sent.to_string(),
                        n.received.to_string(),
                        n.encrypted.to_string(),
                        if n.rate > 0 {
                            format!("R{}", n.rate)
                        } else {
                            String::new()
                        },
                        n.last_cc.clone(),
                        if n.sent > 0 {
                            format!("{:.0}", now - n.last_sec)
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        });
    }

    fn feed_group(&mut self, gi: usize, x: &[Complex32], out: &mut RxOutput) {
        let mut ys = std::mem::take(&mut self.groups[gi].ybuf);
        ys.clear();
        self.groups[gi].ddc.process(x, &mut ys);
        for &y in &ys {
            let tone = self.tone_chips;
            let max_len = (MAX_BURST_SEC * self.groups[gi].chan_rate) as usize;
            let g = &mut self.groups[gi];
            let p = y.norm_sqr();
            g.pe += 0.2 * (p - g.pe);
            if g.nz_init < 2000 {
                g.nz_init += 1;
                g.nz += (g.pe - g.nz) / g.nz_init as f32;
            }
            if !g.in_burst {
                if g.pe < 3.0 * g.nz {
                    g.nz += 0.002 * (g.pe - g.nz);
                }
                let hl = g.hist.len();
                g.hist[g.hpos] = y;
                g.hpos = (g.hpos + 1) % hl;
                g.hfill = (g.hfill + 1).min(hl);
                if g.nz_init >= 2000 && g.pe > (if tone { BURST_ON } else { 6.0 }) * g.nz {
                    g.above += 1;
                } else {
                    g.above = 0;
                }
                if g.above >= 6 {
                    g.in_burst = true;
                    g.below = 0;
                    g.nz_at_start = g.nz;
                    let pre = g.hfill.min(206);
                    g.cur.clear();
                    for j in 0..pre {
                        g.cur.push(g.hist[(g.hpos + hl - pre + j) % hl]);
                    }
                    g.s0 = pre.saturating_sub(12);
                }
            } else {
                g.cur.push(y);
                if g.pe < (if tone { BURST_OFF } else { 2.5 }) * g.nz_at_start {
                    g.below += 1;
                } else {
                    g.below = 0;
                }
                if g.below >= 160 || g.cur.len() > max_len {
                    g.in_burst = false;
                    g.above = 0;
                    g.hfill = 0;
                    self.burst_done(gi, out);
                    self.groups[gi].cur.clear();
                }
            }
        }
        self.groups[gi].ybuf = ys;
    }
}

impl Receiver for ZwaveReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        for gi in 0..self.groups.len() {
            self.feed_group(gi, iq, out);
        }
        self.n_samp += iq.len() as u64;
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let chans = self
            .groups
            .iter()
            .map(|g| format!("{:.2}", g.mhz))
            .collect::<Vec<_>>()
            .join(", ");
        RxStatus {
            locked: self.now() - self.last_good < 5.0,
            level_db: self.level_db,
            snr_db: self.snr_ema,
            text: format!(
                "{}: {} MHz; {} frames, {} bad, {} bursts, S0 {}, S2 {}",
                self.region_used,
                if chans.is_empty() {
                    "no channel in the band".to_owned()
                } else {
                    chans
                },
                self.ok,
                self.bad,
                self.bursts,
                self.enc_s0,
                self.enc_s2
            ),
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        let mut regs = vec!["auto"];
        regs.extend(proto::REGIONS.iter().map(|r| r.id));
        vec![
            Param::choice("region", "Region (channel plan)", &self.region_set, &regs),
            Param::bool(
                "tone_chips",
                "Chips by tone energy (better on weak frames)",
                self.tone_chips,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "region" => {
                if value != "auto" && proto::region(value).is_none() {
                    return Err(Error::Format(format!("\"{value}\": not a region")));
                }
                self.region_set = value.to_owned();
                self.rebuild();
                Ok(())
            }
            "tone_chips" => {
                if value != "true" && value != "false" {
                    return Err(Error::Format(format!("\"{value}\": not true or false")));
                }
                self.tone_chips = value == "true";
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let c = center + offset;
        let c = if c.is_finite() && c > 0.0 { c } else { 0.0 };
        if c != self.center {
            self.center = c;
            self.rebuild();
        }
    }
}
