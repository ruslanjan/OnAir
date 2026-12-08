// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRaWAN wide-capture monitor: every channel of a regional plan that fits the input band gets a channel filter and one LoRa
//! demodulator per spreading factor (normal IQ for uplinks, conjugated samples for the gateways' inverted-IQ downlinks), plus the
//! plan's FSK channel; every frame is parsed down to the MAC layer. Keyless: nothing is decrypted, no MIC is checked.
//! Port of core/src/lorawan/lorawan_rx.cpp and lora_bank.cpp (the LoRa PHY is the mesh crate's).

use super::fsk;
use super::plan::*;
use crate::util::{Blocker, hex, power_db};
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_mode_mesh::phy::{ChanBuf, Channelizer, Demod, Params, RxFrame, auto_ldro};

const BLOCK: usize = 4096;
const DEV_MAX: usize = 200;

struct Dec {
    dm: Demod,
    sf: u32,
    inverted: bool,
}

struct Chan {
    info: usize,
    bw: f64,
    ch: Channelizer,
    buf: ChanBuf,
    buf_inv: ChanBuf,
    want_inv: bool,
    decs: Vec<Dec>,
}

#[derive(Clone, Debug, Default)]
struct ChanInfo {
    freq_hz: f64,
    bw_hz: f64,
    sf_min: u32,
    sf_max: u32,
    downlink_only: bool,
    in_band: bool,
    fsk: bool,
    frames: u64,
    crc_bad: u64,
}

#[derive(Clone, Debug, Default)]
struct Device {
    id: String,
    last: f64,
    freq_hz: f64,
    sf: u32,
    snr: f32,
    packets: u64,
    uplinks: u64,
    downlinks: u64,
    joins: u64,
    fcnt: Option<u16>,
    missed: u64,
    last_type: String,
    last_mac: String,
}

pub struct LorawanReceiver {
    plan: usize,
    sub_band: u32,
    downlinks: bool,
    defaults_only: bool,
    private_sync: bool,
    max_channels: usize,
    wide: bool,
    fsk_on: bool,
    rate: f64,
    dial_hz: f64,
    tuned_hz: Option<f64>,
    dirty: bool,
    chans: Vec<Chan>,
    infos: Vec<ChanInfo>,
    fsk_rx: fsk::Receiver,
    fsk_info: Vec<usize>,
    note: String,
    blk: Blocker,
    n_proc: i64,
    frames: Vec<RxFrame>,
    fsk_frames: Vec<fsk::RxFrame>,
    recent: Vec<(Vec<u8>, f64, usize)>,
    devices: Vec<Device>,
    n_good: u64,
    n_crc_bad: u64,
    last_good: f64,
    last_snr: Option<f32>,
    level: f32,
    tables_due: bool,
}

impl LorawanReceiver {
    pub fn new(rate: f64) -> Self {
        LorawanReceiver {
            plan: EU868,
            sub_band: 0,
            downlinks: true,
            defaults_only: false,
            private_sync: false,
            max_channels: 24,
            wide: true,
            fsk_on: true,
            rate,
            dial_hz: plan_centre_mhz(EU868) * 1e6,
            tuned_hz: None,
            dirty: true,
            chans: Vec::new(),
            infos: Vec::new(),
            fsk_rx: fsk::Receiver::default(),
            fsk_info: Vec::new(),
            note: String::new(),
            blk: Blocker::default(),
            n_proc: 0,
            frames: Vec::new(),
            fsk_frames: Vec::new(),
            recent: Vec::new(),
            devices: Vec::new(),
            n_good: 0,
            n_crc_bad: 0,
            last_good: -1e9,
            last_snr: None,
            level: -200.0,
            tables_due: true,
        }
    }

    fn fits(rate: f64, off: f64, bw: f64) -> bool {
        rate >= 2.2 * bw && off.abs() + 0.5 * bw + 25e3 < 0.45 * rate
    }

    fn rebuild(&mut self) {
        self.dirty = false;
        self.chans.clear();
        self.infos.clear();
        self.fsk_info.clear();
        self.blk.clear();
        self.n_proc = 0;
        self.recent.clear();
        let rate = self.rate;
        let dial = self.dial_hz;
        let sel: Vec<PlanChannel> = select_channels(self.plan, self.sub_band, self.downlinks)
            .into_iter()
            .filter(|c| !self.defaults_only || c.dflt)
            .filter(|c| self.wide || c.bw_khz == 125.0)
            .collect();
        // run the channels nearest the centre first, up to the limit
        let mut order: Vec<(usize, f64, bool)> = sel
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let off = c.mhz * 1e6 - dial;
                (i, off, Self::fits(rate, off, c.bw_khz * 1e3))
            })
            .collect();
        order.sort_by(|a, b| b.2.cmp(&a.2).then(a.1.abs().total_cmp(&b.1.abs())));
        let mut run = vec![false; sel.len()];
        let mut used = 0;
        let mut n_fit = 0;
        for &(i, _, fits) in &order {
            if fits {
                n_fit += 1;
                if used < self.max_channels {
                    run[i] = true;
                    used += 1;
                }
            }
        }
        for (i, c) in sel.iter().enumerate() {
            let bw = c.bw_khz * 1e3;
            let (up_lo, up_hi) = plan_sf_range(self.plan, c.bw_khz, false);
            let (dn_lo, dn_hi) = plan_sf_range(self.plan, c.bw_khz, true);
            let want_dn = self.downlinks && c.downlink;
            let lo = (if c.uplink { up_lo } else { 99 }).min(if want_dn { dn_lo } else { 99 });
            let hi = (if c.uplink { up_hi } else { 0 }).max(if want_dn { dn_hi } else { 0 });
            self.infos.push(ChanInfo {
                freq_hz: c.mhz * 1e6,
                bw_hz: bw,
                sf_min: lo,
                sf_max: hi,
                downlink_only: !c.uplink,
                in_band: run[i],
                ..ChanInfo::default()
            });
            if !run[i] {
                continue;
            }
            let off = c.mhz * 1e6 - dial;
            let ch = Channelizer::new(rate, off, bw);
            let fs = ch.out_rate();
            let mut decs = Vec::new();
            for inv in [false, true] {
                if (!inv && !c.uplink) || (inv && !want_dn) {
                    continue;
                }
                let (a, b) = if inv { (dn_lo, dn_hi) } else { (up_lo, up_hi) };
                for sf in a..=b {
                    let p = Params {
                        sf,
                        bw_hz: bw,
                        cr: 5,
                        preamble: 8,
                        sync_word: 0x34,
                        more_sync: if self.private_sync {
                            vec![0x12]
                        } else {
                            Vec::new()
                        },
                        ldro: auto_ldro(sf, bw),
                        crc: true,
                    };
                    decs.push(Dec {
                        dm: Demod::new(p, fs),
                        sf,
                        inverted: inv,
                    });
                }
            }
            self.chans.push(Chan {
                info: self.infos.len() - 1,
                bw,
                ch,
                buf: ChanBuf::default(),
                buf_inv: ChanBuf::default(),
                want_inv: want_dn,
                decs,
            });
        }
        let mut offs = Vec::new();
        let mut fsk_in = 0;
        if self.fsk_on {
            for mhz in plan_fsk_channels_mhz(self.plan) {
                let off = mhz * 1e6 - dial;
                let ok = fsk::Receiver::fits(rate, off);
                self.fsk_info.push(self.infos.len());
                self.infos.push(ChanInfo {
                    freq_hz: mhz * 1e6,
                    bw_hz: 2.0 * fsk::BIT_RATE,
                    in_band: ok,
                    fsk: true,
                    ..ChanInfo::default()
                });
                offs.push(off);
                fsk_in += usize::from(ok);
            }
        }
        self.fsk_rx = fsk::Receiver::new(rate, &offs);
        self.note = format!(
            "{} of {} {} channels are decoded ({} fit the {:.2} Msps capture around {:.3} MHz{}){}",
            self.chans.len(),
            sel.len(),
            PLAN_NAMES[self.plan],
            n_fit,
            rate / 1e6,
            dial / 1e6,
            if n_fit > self.max_channels {
                ", the rest is over the channel limit"
            } else {
                ""
            },
            if fsk_in > 0 {
                ", and the FSK channel"
            } else if offs.is_empty() {
                ""
            } else {
                "; the FSK channel lies outside the capture"
            }
        );
        self.tables_due = true;
    }

    fn block(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let rate = self.rate;
        let mut got: Vec<(usize, u32, bool, f64, RxFrame)> = Vec::new();
        for (ci, c) in self.chans.iter_mut().enumerate() {
            let before = c.buf.end();
            c.ch.process(x, &mut c.buf);
            if c.want_inv {
                let n = (c.buf.end() - before) as usize;
                let tmp: Vec<Complex32> = c.buf.at(before)[..n].iter().map(|v| v.conj()).collect();
                c.buf_inv.append(&tmp);
            }
            let (mut keep, mut keep_inv) = (c.buf.end(), c.buf_inv.end());
            let decim = c.ch.decim() as f64;
            let delay = c.ch.delay_in();
            for d in &mut c.decs {
                self.frames.clear();
                let b = if d.inverted { &c.buf_inv } else { &c.buf };
                d.dm.process(b, &mut self.frames);
                for f in self.frames.drain(..) {
                    let t = (f.start_sample * decim - delay) / rate;
                    got.push((ci, d.sf, d.inverted, t, f));
                }
                let k = d.dm.oldest_needed();
                if d.inverted {
                    keep_inv = keep_inv.min(k);
                } else {
                    keep = keep.min(k);
                }
            }
            c.buf.trim(keep);
            c.buf_inv.trim(keep_inv);
        }
        // strongest first: a strong frame also leaks into the neighbouring channels' filters
        got.sort_by(|a, b| b.4.level_db.total_cmp(&a.4.level_db));
        for (ci, sf, inv, t, f) in got {
            // another setting or a neighbouring channel locked the same frame
            if self
                .recent
                .iter()
                .any(|(p, s, _)| *p == f.payload && (s - t).abs() < 0.25)
            {
                continue;
            }
            self.recent.push((f.payload.clone(), t, ci));
            if self.recent.len() > 16 {
                self.recent.remove(0);
            }
            self.on_lora(ci, sf, inv, t, &f, out);
        }
        if self.fsk_rx.any_on() {
            self.fsk_rx.feed(x, &mut self.fsk_frames);
            let fr = std::mem::take(&mut self.fsk_frames);
            for f in &fr {
                self.on_fsk(f, out);
            }
        }
        self.n_proc += x.len() as i64;
    }

    fn on_lora(&mut self, ci: usize, sf: u32, inv: bool, t: f64, f: &RxFrame, out: &mut RxOutput) {
        let info = self.chans[ci].info;
        let bw = self.chans[ci].bw;
        self.infos[info].frames += 1;
        if f.hdr.crc && !f.crc_ok {
            self.infos[info].crc_bad += 1;
            self.n_crc_bad += 1;
            return;
        }
        let m = parse(&f.payload);
        if !m.ok && !f.hdr.crc {
            return; // a header-only frame that is no LoRaWAN is most likely noise
        }
        let freq = self.infos[info].freq_hz;
        let mut d = Decode::new(
            super::ID,
            format!(
                "{:.3} MHz SF{} {}{}: {}",
                freq / 1e6,
                sf,
                if m.ok {
                    MTYPE_NAMES[(m.mtype & 7) as usize]
                } else {
                    "not LoRaWAN"
                },
                if inv { " (gateway)" } else { "" },
                if m.ok {
                    m.summary.as_str()
                } else {
                    m.why.as_str()
                }
            ),
        )
        .field("time_s", format!("{t:.3}"))
        .field("freq_mhz", format!("{:.4}", freq / 1e6))
        .field("bw_khz", format!("{:.0}", bw / 1e3))
        .field("modulation", "LoRa")
        .field("sf", sf)
        .field("inverted_iq", inv)
        .field("crc", if f.hdr.crc { "ok" } else { "none" })
        .field("snr_db", format!("{:.1}", f.snr_db))
        .field("level_db", format!("{:.1}", f.level_db))
        .field("cfo_hz", format!("{:.0}", f.cfo_hz));
        d = Self::mac_fields(d, &m, &f.payload);
        self.after_good(t, freq, sf, f.snr_db as f32, &m, out, d);
    }

    fn on_fsk(&mut self, f: &fsk::RxFrame, out: &mut RxOutput) {
        let Some(&info) = self.fsk_info.get(f.chan) else {
            return;
        };
        self.infos[info].frames += 1;
        let m = parse(&f.payload);
        let freq = self.infos[info].freq_hz;
        let mut d = Decode::new(
            super::ID,
            format!(
                "{:.3} MHz FSK {}: {}",
                freq / 1e6,
                if m.ok {
                    MTYPE_NAMES[(m.mtype & 7) as usize]
                } else {
                    "not LoRaWAN"
                },
                if m.ok {
                    m.summary.as_str()
                } else {
                    m.why.as_str()
                }
            ),
        )
        .field("time_s", format!("{:.3}", f.sec))
        .field("freq_mhz", format!("{:.4}", freq / 1e6))
        .field("modulation", "FSK 50 kbit/s")
        .field("crc", "ok")
        .field("snr_db", format!("{:.1}", f.snr_db))
        .field("level_db", format!("{:.1}", f.level_db))
        .field("cfo_hz", format!("{:.0}", f.cfo_hz))
        .field("deviation_hz", format!("{:.0}", f.dev_hz));
        d = Self::mac_fields(d, &m, &f.payload);
        self.after_good(f.sec, freq, 0, f.snr_db, &m, out, d);
    }

    fn mac_fields(mut d: Decode, m: &Frame, payload: &[u8]) -> Decode {
        if m.ok {
            d = d.field("type", MTYPE_NAMES[(m.mtype & 7) as usize]);
            if (2..=5).contains(&m.mtype) {
                d = d
                    .field("devaddr", format!("{:08X}", m.dev_addr))
                    .field("addr_type", m.addr_type)
                    .field("nwkid", format!("0x{:X}", m.nwk_id))
                    .field("fcnt", m.fcnt)
                    .field("flags", &m.flags);
                if m.fport >= 0 {
                    d = d.field("fport", m.fport).field("frm_bytes", m.frm_len);
                }
                if !m.mac.is_empty() {
                    let s: Vec<String> = m
                        .mac
                        .iter()
                        .map(|c| {
                            if c.detail.is_empty() {
                                c.name.clone()
                            } else {
                                format!("{} ({})", c.name, c.detail)
                            }
                        })
                        .collect();
                    d = d.field("mac", s.join(", "));
                }
            }
            if m.mtype == 0 || m.mtype == 6 {
                d = d
                    .field("dev_eui", eui(m.dev_eui))
                    .field("dev_nonce", m.dev_nonce);
                if m.join_eui != 0 {
                    d = d.field("join_eui", eui(m.join_eui));
                }
            }
            if m.mtype != 7 {
                d = d.field("mic", format!("{:08X}", m.mic));
            }
        }
        d.field("hex", hex(payload))
    }

    #[allow(clippy::too_many_arguments)]
    fn after_good(
        &mut self,
        t: f64,
        freq: f64,
        sf: u32,
        snr: f32,
        m: &Frame,
        out: &mut RxOutput,
        d: Decode,
    ) {
        self.n_good += 1;
        self.last_good = t;
        self.last_snr = Some(snr);
        out.decodes.push(d);
        if m.ok {
            self.update_device(t, freq, sf, snr, m);
        }
        self.tables_due = true;
    }

    fn update_device(&mut self, t: f64, freq: f64, sf: u32, snr: f32, m: &Frame) {
        let has_addr = (2..=5).contains(&m.mtype);
        if !has_addr && m.dev_eui == 0 {
            return;
        }
        let id = if has_addr {
            format!("{:08X}", m.dev_addr)
        } else {
            format!("DevEUI {}", eui(m.dev_eui))
        };
        let i = match self.devices.iter().position(|d| d.id == id) {
            Some(i) => i,
            None => {
                if self.devices.len() >= DEV_MAX {
                    let old = (0..self.devices.len())
                        .min_by(|&a, &b| self.devices[a].last.total_cmp(&self.devices[b].last))
                        .unwrap_or(0);
                    self.devices.remove(old);
                }
                self.devices.push(Device {
                    id,
                    ..Device::default()
                });
                self.devices.len() - 1
            }
        };
        let dv = &mut self.devices[i];
        dv.last = t;
        dv.freq_hz = freq;
        dv.sf = sf;
        dv.snr = snr;
        dv.packets += 1;
        dv.last_type = MTYPE_NAMES[(m.mtype & 7) as usize].to_owned();
        dv.last_mac = m
            .mac
            .iter()
            .map(|c| c.name.as_str())
            .collect::<Vec<_>>()
            .join(", ");
        if m.mtype == 0 || m.mtype == 6 {
            dv.joins += 1;
        }
        if has_addr {
            if m.uplink {
                dv.uplinks += 1;
                if let Some(prev) = dv.fcnt {
                    let gap = m.fcnt.wrapping_sub(prev);
                    if gap > 1 && gap < 200 {
                        dv.missed += u64::from(gap - 1);
                    }
                }
                dv.fcnt = Some(m.fcnt);
            } else {
                dv.downlinks += 1;
            }
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        out.tables.push(TableOut {
            key: "lorawan_channels".into(),
            title: format!("LoRaWAN {} channels", PLAN_NAMES[self.plan]),
            columns: ["MHz", "Width", "SF", "Use", "Decoded", "Frames", "CRC bad"]
                .map(String::from)
                .to_vec(),
            rows: self
                .infos
                .iter()
                .map(|c| {
                    vec![
                        format!("{:.3}", c.freq_hz / 1e6),
                        if c.fsk {
                            "FSK 50k".into()
                        } else {
                            format!("{:.0} kHz", c.bw_hz / 1e3)
                        },
                        if c.fsk {
                            "-".into()
                        } else {
                            format!("{}-{}", c.sf_min, c.sf_max)
                        },
                        if c.downlink_only { "down" } else { "up/down" }.into(),
                        if c.in_band { "yes" } else { "no" }.into(),
                        c.frames.to_string(),
                        c.crc_bad.to_string(),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "lorawan_devices".into(),
            title: "LoRaWAN devices".into(),
            columns: [
                "Device",
                "Last s",
                "MHz",
                "SF",
                "SNR",
                "Packets",
                "Up",
                "Down",
                "Joins",
                "FCnt",
                "Missed",
                "Last type",
                "MAC",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .devices
                .iter()
                .map(|d| {
                    vec![
                        d.id.clone(),
                        format!("{:.1}", d.last),
                        format!("{:.3}", d.freq_hz / 1e6),
                        if d.sf == 0 {
                            "FSK".into()
                        } else {
                            d.sf.to_string()
                        },
                        format!("{:.1}", d.snr),
                        d.packets.to_string(),
                        d.uplinks.to_string(),
                        d.downlinks.to_string(),
                        d.joins.to_string(),
                        d.fcnt.map(|v| v.to_string()).unwrap_or_default(),
                        d.missed.to_string(),
                        d.last_type.clone(),
                        d.last_mac.clone(),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for LorawanReceiver {
    fn mode(&self) -> ModeId {
        super::ID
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
        let now = self.n_proc as f64 / self.rate.max(1.0);
        RxStatus {
            locked: now - self.last_good < 5.0,
            level_db: self.level,
            snr_db: self.last_snr,
            text: format!("{}; {} CRC errors", self.note, self.n_crc_bad),
            decodes: self.n_good,
        }
    }
    fn reset(&mut self) {
        self.dirty = true;
        self.last_good = -1e9;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice("plan", "Channel plan", PLAN_NAMES[self.plan], &PLAN_NAMES),
            Param::int(
                "sub_band",
                "Sub-band (US915 / AU915, 0 = all)",
                self.sub_band as i64,
                0,
                8,
            ),
            Param::bool(
                "downlinks",
                "Gateway downlinks (inverted IQ)",
                self.downlinks,
            ),
            Param::bool("defaults_only", "Join channels only", self.defaults_only),
            Param::bool(
                "private_sync",
                "Also private sync word 0x12",
                self.private_sync,
            ),
            Param::int(
                "max_channels",
                "Most channels decoded",
                self.max_channels as i64,
                1,
                72,
            ),
            Param::bool("wide", "250 / 500 kHz channels", self.wide),
            Param::bool("fsk", "FSK channel (DR7)", self.fsk_on),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        let b = value == "true";
        let i = value.trim().parse::<i64>().unwrap_or(0);
        match key {
            "plan" => self.plan = PLAN_NAMES.iter().position(|n| *n == value).unwrap_or(0),
            "sub_band" => self.sub_band = i as u32,
            "downlinks" => self.downlinks = b,
            "defaults_only" => self.defaults_only = b,
            "private_sync" => self.private_sync = b,
            "max_channels" => self.max_channels = i as usize,
            "wide" => self.wide = b,
            _ => self.fsk_on = b,
        }
        self.dial_hz = self.tuned_hz.unwrap_or(plan_centre_mhz(self.plan) * 1e6);
        self.dirty = true;
        Ok(())
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        self.tuned_hz = (center > 0.0 && f.is_finite()).then_some(f);
        let dial = self.tuned_hz.unwrap_or(plan_centre_mhz(self.plan) * 1e6);
        if dial != self.dial_hz {
            self.dial_hz = dial;
            self.dirty = true;
        }
    }
}
