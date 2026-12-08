// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver of the five modes: the mode's channel plan (every LoRa setting of the region that falls inside the band gets a
//! channel filter and a demodulator), the packet layer on every frame with a good CRC, decodes, the node and message tables and
//! the status. Port of core/src/mesh/mesh_rx.cpp (one protocol per mode here; the C++ ran all of them in one receiver).

use crate::directory::DIRECTORY;
use crate::phy::{ChanBuf, Channelizer, Demod, Params, RxFrame};
use crate::presets::{self, CORE_PRESETS, CORE_REGIONS, Proto, Setting};
use crate::proto::{self, Keys, Packet};
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::{HashMap, HashSet, VecDeque};

/// Input is processed in blocks of this size, so the result does not depend on how the input was cut.
const BLOCK: usize = 4096;
const NODE_CAP: usize = 300;
const MSG_CAP: usize = 100;

/// What one mode is: protocol, input rate, default frequency.
#[derive(Clone, Copy, Debug)]
pub struct ModeCfg {
    pub id: ModeId,
    pub proto: Proto,
    pub rate: f64,
    pub default_hz: f64,
}

struct Dec {
    dm: Demod,
    set: Setting,
}

struct Chan {
    ch: Channelizer,
    buf: ChanBuf,
    freq_hz: f64,
    base: i64,
    decs: Vec<Dec>,
}

#[derive(Clone, Debug, Default)]
struct NodeRow {
    id: String,
    name: String,
    short: String,
    hw: String,
    role: String,
    pos: Option<(f64, f64)>,
    battery: f64,
    voltage: f64,
    detail: String,
    snr: f64,
    packets: u64,
    hops: i32,
    last: f64,
}

struct MsgRow {
    time: f64,
    channel: String,
    from: String,
    to: String,
    text: String,
    hops: i32,
}

/// Does a channel of `bw` at `off` from the centre get a demodulator at this input rate?
pub fn channel_fits(rate: f64, off: f64, bw: f64) -> bool {
    off.abs() + 0.5 * bw + 25e3 < 0.45 * rate && rate >= 2.2 * bw
}

pub struct MeshReceiver {
    cfg: ModeCfg,
    tuned_hz: f64,
    region: String,
    preset: String,
    all_presets: bool,
    channels: String,
    directory: bool,
    keys: Keys,
    dirty: bool,
    chans: Vec<Chan>,
    plan_text: String,
    pend: Vec<Complex32>,
    n_proc: i64,
    frames: Vec<RxFrame>,
    nodes: Vec<NodeRow>,
    node_idx: HashMap<String, usize>,
    msgs: VecDeque<MsgRow>,
    msg_seen: HashSet<String>,
    nodes_changed: bool,
    msgs_changed: bool,
    n_frames: u64,
    n_crc_bad: u64,
    n_good: u64,
    last_good_t: f64,
    last_snr: Option<f32>,
    last_level: f32,
}

fn primary_region(p: Proto) -> &'static str {
    match p {
        Proto::Meshtastic => "EU_868",
        Proto::MeshCore => "Europe",
        Proto::Lorawan => "EU868",
        _ => "",
    }
}

const ALL: &str = "All";

impl MeshReceiver {
    pub fn new(cfg: ModeCfg) -> Self {
        MeshReceiver {
            cfg,
            tuned_hz: cfg.default_hz,
            region: primary_region(cfg.proto).to_owned(),
            preset: match cfg.proto {
                Proto::Meshtastic => "LongFast".to_owned(),
                _ => ALL.to_owned(),
            },
            all_presets: false,
            channels: String::new(),
            directory: false,
            keys: Keys::new(),
            dirty: true,
            chans: Vec::new(),
            plan_text: String::new(),
            pend: Vec::with_capacity(2 * BLOCK),
            n_proc: 0,
            frames: Vec::new(),
            nodes: Vec::new(),
            node_idx: HashMap::new(),
            msgs: VecDeque::new(),
            msg_seen: HashSet::new(),
            nodes_changed: false,
            msgs_changed: false,
            n_frames: 0,
            n_crc_bad: 0,
            n_good: 0,
            last_good_t: -1e9,
            last_snr: None,
            last_level: -120.0,
        }
    }

    /// The LoRa settings of the mode's plan, primary first.
    fn plan(&self) -> Vec<Setting> {
        let mut v: Vec<Setting> = Vec::new();
        match self.cfg.proto {
            Proto::Meshtastic => {
                let mut names = vec![self.preset.clone()];
                if self.all_presets {
                    names.extend(
                        presets::meshtastic_presets()
                            .into_iter()
                            .filter(|n| *n != self.preset)
                            .map(str::to_owned),
                    );
                }
                v.extend(
                    names
                        .iter()
                        .filter_map(|n| presets::meshtastic_setting(&self.region, n)),
                );
            }
            Proto::MeshCore => {
                for p in CORE_PRESETS {
                    if (self.preset == ALL && p.region == self.region) || p.title == self.preset {
                        v.push(presets::core_setting(p));
                    }
                }
            }
            Proto::LoraAprs => v = presets::lora_aprs_presets(),
            Proto::MeshCom => v = presets::meshcom_presets(),
            Proto::Lorawan => v = presets::lorawan_plan(self.region == "US915"),
        }
        if matches!(self.cfg.proto, Proto::LoraAprs | Proto::MeshCom) && self.preset != ALL {
            v.retain(|s| s.name == self.preset);
        }
        // one demodulator per (frequency, bandwidth, SF): the coding rate comes from each frame's header
        let mut out: Vec<Setting> = Vec::new();
        for s in v {
            if !out.iter().any(|e| {
                (e.freq_hz - s.freq_hz).abs() < 1.0
                    && (e.bw_hz - s.bw_hz).abs() < 1.0
                    && e.sf == s.sf
                    && e.sync == s.sync
            }) {
                out.push(s);
            }
        }
        out
    }

    fn rebuild_keys(&mut self) -> Result<()> {
        let mut k = Keys::new();
        for item in self
            .channels
            .split([';', '\n'])
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            let (name, key) = match item.split_once('=') {
                Some((n, k)) => (n.trim(), k.trim()),
                None => (item, ""),
            };
            let ok = match self.cfg.proto {
                Proto::Meshtastic => {
                    k.add_meshtastic(name, if key.is_empty() { "AQ==" } else { key })
                }
                Proto::MeshCore => k.add_meshcore(name, key),
                _ => true,
            };
            if !ok {
                return Err(Error::Format(format!("bad channel key for \"{name}\"")));
            }
        }
        if self.directory && self.cfg.proto == Proto::MeshCore {
            for (_, name) in DIRECTORY {
                k.add_meshcore(name, "");
            }
        }
        self.keys = k;
        Ok(())
    }

    fn rebuild(&mut self) {
        self.dirty = false;
        self.chans.clear();
        let rate = self.cfg.rate;
        let plan = self.plan();
        let mut fits: Vec<(Setting, f64)> = plan
            .iter()
            .filter(|s| channel_fits(rate, s.freq_hz - self.tuned_hz, s.bw_hz))
            .map(|s| (s.clone(), s.freq_hz - self.tuned_hz))
            .collect();
        if fits.is_empty() {
            // nothing of the plan in the band: the radio is taken to be tuned to the primary setting itself
            if let Some(s) = plan.first().filter(|s| rate >= 2.2 * s.bw_hz) {
                fits.push((s.clone(), 0.0));
            }
        }
        let mut text = Vec::new();
        for (s, off) in fits {
            let p = Params {
                sf: s.sf,
                bw_hz: s.bw_hz,
                cr: s.cr,
                preamble: s.preamble,
                sync_word: s.sync,
                more_sync: Vec::new(),
                ldro: s.ldro,
                crc: true,
            };
            let ci = match self.chans.iter().position(|c| {
                (c.freq_hz - (self.tuned_hz + off)).abs() < 1.0 && c.decs[0].set.bw_hz == s.bw_hz
            }) {
                Some(i) => i,
                None => {
                    self.chans.push(Chan {
                        ch: Channelizer::new(rate, off, s.bw_hz),
                        buf: ChanBuf::default(),
                        freq_hz: self.tuned_hz + off,
                        base: self.n_proc,
                        decs: Vec::new(),
                    });
                    self.chans.len() - 1
                }
            };
            let fs = self.chans[ci].ch.out_rate();
            text.push(format!(
                "{} {:.4} MHz SF{} {} kHz",
                s.name,
                (self.tuned_hz + off) / 1e6,
                s.sf,
                s.bw_hz / 1e3
            ));
            self.chans[ci].decs.push(Dec {
                dm: Demod::new(p, fs),
                set: s,
            });
        }
        self.plan_text = if text.is_empty() {
            "nothing of the plan fits the band".into()
        } else {
            text.join(", ")
        };
    }

    fn process_block(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for ci in 0..self.chans.len() {
            let c = &mut self.chans[ci];
            c.ch.process(x, &mut c.buf);
            let mut keep = c.buf.end();
            for di in 0..c.decs.len() {
                let c = &mut self.chans[ci];
                self.frames.clear();
                c.decs[di].dm.process(&c.buf, &mut self.frames);
                keep = keep.min(c.decs[di].dm.oldest_needed());
                let frames = std::mem::take(&mut self.frames);
                for f in &frames {
                    self.on_frame(ci, di, f, out);
                }
                self.frames = frames;
            }
            self.chans[ci].buf.trim(keep);
        }
        self.n_proc += x.len() as i64;
    }

    fn signal_time(&self, ci: usize, f: &RxFrame) -> f64 {
        let c = &self.chans[ci];
        (c.base as f64 + f.start_sample * c.ch.decim() as f64 - c.ch.delay_in()) / self.cfg.rate
    }

    fn on_frame(&mut self, ci: usize, di: usize, f: &RxFrame, out: &mut RxOutput) {
        self.n_frames += 1;
        let t = self.signal_time(ci, f);
        let crc_bad = f.hdr.crc && !f.crc_ok;
        if crc_bad {
            self.n_crc_bad += 1;
            return;
        }
        let set = self.chans[ci].decs[di].set.clone();
        let freq = self.chans[ci].freq_hz + f.cfo_hz;
        let p: Packet = match self.cfg.proto {
            Proto::Meshtastic => self.keys.decode_meshtastic(&f.payload),
            Proto::MeshCore => self.keys.decode_meshcore(&f.payload),
            Proto::LoraAprs => proto::decode_lora_aprs(&f.payload),
            Proto::MeshCom => proto::decode_meshcom(&f.payload),
            Proto::Lorawan => proto::decode_lorawan(&f.payload),
        };
        self.last_snr = Some(f.snr_db as f32);
        self.last_level = f.level_db as f32;
        if !p.ok {
            return;
        }
        self.n_good += 1;
        self.last_good_t = t;
        let pn = self.cfg.proto.name();
        let mut summary = p.kind.clone();
        if !p.from.is_empty() {
            summary += &format!(" {}", p.from);
            if !p.to.is_empty() && p.to != "^all" {
                summary += &format!(" > {}", p.to);
            }
        }
        if !p.detail.is_empty() {
            summary += &format!(": {}", p.detail);
        } else if !p.note.is_empty() {
            summary += &format!(" ({})", p.note);
        }
        let mut d = Decode::new(self.cfg.id, summary)
            .field("protocol", pn)
            .field("setting", &set.name)
            .field("frequency MHz", format!("{:.4}", freq / 1e6))
            .field("SF", set.sf)
            .field("bandwidth kHz", set.bw_hz / 1e3)
            .field("CR", format!("4/{}", f.hdr.cr))
            .field("SNR dB", format!("{:.1}", f.snr_db))
            .field("carrier offset Hz", format!("{:.0}", f.cfo_hz))
            .field("time s", format!("{t:.3}"))
            .field("type", &p.kind)
            .field("bytes", f.payload.len());
        for (k, v) in [
            ("from", &p.from),
            ("to", &p.to),
            ("channel", &p.channel),
            ("note", &p.note),
            ("detail", &p.detail),
        ] {
            if !v.is_empty() {
                d = d.field(k, v);
            }
        }
        if p.hops >= 0 {
            d = d.field("hops", p.hops);
        }
        if !f.crc_ok {
            d = d.field("CRC", "none");
        }
        d = d.field("decrypted", p.decrypted);
        for (k, v) in &p.fields {
            d = d.field(k.as_str(), v);
        }
        if let Some((la, lo)) = p.position {
            d = d.at(la, lo);
        }
        out.decodes.push(d);
        self.update_tables(t, f, &p);
    }

    fn node(&mut self, id: &str) -> &mut NodeRow {
        if let Some(&i) = self.node_idx.get(id) {
            return &mut self.nodes[i];
        }
        if self.nodes.len() >= NODE_CAP {
            let old = (0..self.nodes.len())
                .min_by(|&a, &b| self.nodes[a].last.total_cmp(&self.nodes[b].last))
                .unwrap_or(0);
            self.nodes.remove(old);
            self.node_idx = self
                .nodes
                .iter()
                .enumerate()
                .map(|(i, n)| (n.id.clone(), i))
                .collect();
        }
        self.nodes.push(NodeRow {
            id: id.to_owned(),
            battery: -1.0,
            voltage: -1.0,
            hops: -1,
            ..NodeRow::default()
        });
        self.node_idx.insert(id.to_owned(), self.nodes.len() - 1);
        self.nodes.last_mut().expect("just pushed")
    }

    fn update_tables(&mut self, t: f64, f: &RxFrame, p: &Packet) {
        let heard = |n: &mut NodeRow| {
            n.packets += 1;
            n.snr = f.snr_db;
            n.last = t;
        };
        // the sender: Meshtastic names it in every packet, APRS / MeshCom by call, LoRaWAN by DevAddr or DevEUI
        let sender = match self.cfg.proto {
            Proto::MeshCore => None,
            Proto::Lorawan => p
                .fields
                .iter()
                .find(|(k, _)| k == "DevAddr" || k == "DevEUI")
                .map(|(_, v)| v.clone()),
            _ => (!p.from.is_empty()).then(|| p.from.clone()),
        };
        if let Some(id) = sender {
            let hops = p.hops;
            let pos = p.position;
            let proto = self.cfg.proto;
            let kind = p.kind.clone();
            let fields = p.fields.clone();
            let n = self.node(&id);
            heard(n);
            if hops >= 0 && proto == Proto::Meshtastic {
                n.hops = hops;
            }
            if proto != Proto::Meshtastic {
                if let Some(pp) = pos {
                    n.pos = Some(pp);
                }
                n.detail = kind;
            }
            if proto == Proto::Lorawan {
                let get = |k: &str| {
                    fields
                        .iter()
                        .find(|(a, _)| a == k)
                        .map(|(_, v)| v.clone())
                        .unwrap_or_default()
                };
                n.name = [get("network"), get("vendor")]
                    .into_iter()
                    .find(|s| !s.is_empty())
                    .unwrap_or_default();
                let fc = get("FCnt");
                n.detail = if fc.is_empty() {
                    p.kind.clone()
                } else {
                    format!("{}, FCnt {fc}", p.kind)
                };
            }
            self.nodes_changed = true;
        }
        for u in &p.nodes {
            if u.id.is_empty() {
                continue;
            }
            let proto = self.cfg.proto;
            let hops = p.hops;
            let n = self.node(&u.id);
            if proto == Proto::MeshCore {
                heard(n);
                if hops >= 0 {
                    n.hops = hops;
                }
            }
            if !u.long_name.is_empty() {
                n.name = u.long_name.clone();
            }
            if !u.short_name.is_empty() {
                n.short = u.short_name.clone();
            }
            if !u.hw.is_empty() {
                n.hw = u.hw.clone();
            }
            if !u.role.is_empty() {
                n.role = u.role.clone();
            }
            if let Some((la, lo, _)) = u.pos {
                n.pos = Some((la, lo));
            }
            if u.battery_pct >= 0.0 {
                n.battery = u.battery_pct;
            }
            if u.voltage >= 0.0 {
                n.voltage = u.voltage;
            }
            if let Some((tc, h, hpa)) = u.env {
                n.detail = format!("{tc:.1} C, {h:.0} %, {hpa:.1} hPa");
            }
            if let Some(ok) = u.signature_ok {
                n.detail = if ok {
                    "signature OK".into()
                } else {
                    "signature BAD".into()
                };
            }
            self.nodes_changed = true;
        }
        for m in &p.messages {
            // a message relayed by several nodes arrives several times: keep the first
            let key = format!(
                "{}|{}|{}|{}",
                m.from,
                m.packet_id,
                m.sender_time,
                if m.packet_id != 0 { "" } else { &m.text }
            );
            if !self.msg_seen.insert(key) {
                continue;
            }
            if self.msg_seen.len() > 4000 {
                self.msg_seen.clear();
            }
            if self.msgs.len() >= MSG_CAP {
                self.msgs.pop_front();
            }
            self.msgs.push_back(MsgRow {
                time: t,
                channel: m.channel.clone(),
                from: m.from.clone(),
                to: m.to.clone(),
                text: m.text.chars().take(240).collect(),
                hops: m.hops,
            });
            self.msgs_changed = true;
        }
    }

    fn tables(&mut self, out: &mut RxOutput) {
        let id = self.cfg.id.0;
        let name = self.cfg.proto.name();
        if self.nodes_changed {
            self.nodes_changed = false;
            let opt = |v: f64, prec: usize| {
                if v >= 0.0 {
                    format!("{v:.prec$}")
                } else {
                    String::new()
                }
            };
            let rows = self
                .nodes
                .iter()
                .map(|n| {
                    vec![
                        n.id.clone(),
                        n.name.clone(),
                        n.short.clone(),
                        n.hw.clone(),
                        n.role.clone(),
                        n.pos.map(|p| format!("{:.5}", p.0)).unwrap_or_default(),
                        n.pos.map(|p| format!("{:.5}", p.1)).unwrap_or_default(),
                        opt(n.battery, 0),
                        opt(n.voltage, 2),
                        n.detail.clone(),
                        format!("{:.1}", n.snr),
                        n.packets.to_string(),
                        if n.hops >= 0 {
                            n.hops.to_string()
                        } else {
                            String::new()
                        },
                        format!("{:.1}", n.last),
                    ]
                })
                .collect();
            let cols = [
                "ID",
                "Name",
                "Short",
                "Hardware",
                "Role",
                "Lat",
                "Lon",
                "Battery %",
                "Voltage",
                "Detail",
                "SNR dB",
                "Packets",
                "Hops",
                "Last heard s",
            ];
            out.tables.push(TableOut {
                key: format!("{id}_nodes"),
                title: format!("{name} nodes"),
                columns: cols.iter().map(|s| (*s).to_owned()).collect(),
                rows,
            });
        }
        if self.msgs_changed {
            self.msgs_changed = false;
            let rows = self
                .msgs
                .iter()
                .map(|m| {
                    vec![
                        format!("{:.1}", m.time),
                        m.channel.clone(),
                        m.from.clone(),
                        m.to.clone(),
                        m.text.clone(),
                        if m.hops >= 0 {
                            m.hops.to_string()
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect();
            out.tables.push(TableOut {
                key: format!("{id}_messages"),
                title: format!("{name} messages"),
                columns: ["Time s", "Channel", "From", "To", "Text", "Hops"]
                    .iter()
                    .map(|s| (*s).to_owned())
                    .collect(),
                rows,
            });
        }
    }
}

impl Receiver for MeshReceiver {
    fn mode(&self) -> ModeId {
        self.cfg.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.dirty {
            self.rebuild();
        }
        // non-finite samples become zero and huge ones are clipped, so no power sum can overflow
        self.pend.extend(iq.iter().map(|x| {
            if x.re.is_finite() && x.im.is_finite() {
                Complex32::new(x.re.clamp(-1e4, 1e4), x.im.clamp(-1e4, 1e4))
            } else {
                Complex32::default()
            }
        }));
        let mut at = 0;
        while self.pend.len() - at >= BLOCK {
            let blk: Vec<Complex32> = self.pend[at..at + BLOCK].to_vec();
            self.process_block(&blk, out);
            at += BLOCK;
        }
        self.pend.drain(..at);
        self.tables(out);
    }

    fn status(&self) -> RxStatus {
        let now = self.n_proc as f64 / self.cfg.rate;
        let busy = self
            .chans
            .iter()
            .any(|c| c.decs.iter().any(|d| d.dm.busy()));
        RxStatus {
            locked: busy || now - self.last_good_t < 10.0,
            level_db: self.last_level,
            snr_db: self.last_snr,
            text: format!(
                "{}; {} frames, {} CRC errors, {} nodes, {} messages",
                self.plan_text,
                self.n_frames,
                self.n_crc_bad,
                self.nodes.len(),
                self.msgs.len()
            ),
            decodes: self.n_good,
        }
    }

    fn reset(&mut self) {
        self.pend.clear();
        self.dirty = true;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        match self.cfg.proto {
            Proto::Meshtastic => {
                v.push(Param::choice(
                    "region",
                    "Region",
                    &self.region,
                    &presets::meshtastic_regions(),
                ));
                v.push(Param::choice(
                    "preset",
                    "Modem preset",
                    &self.preset,
                    &presets::meshtastic_presets(),
                ));
                v.push(Param::bool(
                    "all_presets",
                    "Also the other presets of the region",
                    self.all_presets,
                ));
                v.push(Param::text(
                    "channels",
                    "Channels (name=base64 key; ...)",
                    &self.channels,
                ));
            }
            Proto::MeshCore => {
                v.push(Param::choice(
                    "region",
                    "Region",
                    &self.region,
                    CORE_REGIONS,
                ));
                let mut opts = vec![ALL];
                opts.extend(CORE_PRESETS.iter().map(|p| p.title));
                v.push(Param::choice(
                    "preset",
                    "Preset (All: every preset of the region)",
                    &self.preset,
                    &opts,
                ));
                v.push(Param::text(
                    "channels",
                    "Channels (#hashtag or name=secret; ...)",
                    &self.channels,
                ));
                v.push(Param::bool(
                    "directory",
                    "Try the known public hashtag channels",
                    self.directory,
                ));
            }
            Proto::LoraAprs | Proto::MeshCom => {
                let ps = if self.cfg.proto == Proto::LoraAprs {
                    presets::lora_aprs_presets()
                } else {
                    presets::meshcom_presets()
                };
                let mut opts = vec![ALL.to_owned()];
                opts.extend(ps.into_iter().map(|s| s.name));
                let o: Vec<&str> = opts.iter().map(String::as_str).collect();
                v.push(Param::choice(
                    "preset",
                    "Preset (All: every one inside the band)",
                    &self.preset,
                    &o,
                ));
            }
            Proto::Lorawan => v.push(Param::choice(
                "region",
                "Region",
                &self.region,
                &["EU868", "US915"],
            )),
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "region" => self.region = value.to_owned(),
            "preset" => self.preset = value.to_owned(),
            "all_presets" => self.all_presets = value == "true",
            "channels" | "directory" => {
                let (old_c, old_d) = (self.channels.clone(), self.directory);
                if key == "channels" {
                    self.channels = value.chars().take(4096).collect();
                } else {
                    self.directory = value == "true";
                }
                if let Err(e) = self.rebuild_keys() {
                    self.channels = old_c;
                    self.directory = old_d;
                    let _ = self.rebuild_keys();
                    return Err(e);
                }
                return Ok(());
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        self.dirty = true;
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 && (f - self.tuned_hz).abs() > 0.5 {
            self.tuned_hz = f;
            self.dirty = true;
        }
    }
}
