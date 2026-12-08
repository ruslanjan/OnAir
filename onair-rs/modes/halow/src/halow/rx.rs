// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi HaLow network monitor: the receive chains (1 / 2 / 4 MHz on a 4 Msps grid, 8 MHz from 8 Msps, 16 MHz from 16 Msps), the
//! sub-channel scan (1 and 2 MHz chains behind their own mixers off the centre: the primary channels of a wider BSS), the FCS, the
//! frame parser, the network table and one decode per frame. Passive: nothing is sent, joined or decrypted.
//! Port of core/src/halow/halow_rx.cpp.

use super::chain::{Chain, Event, Stats};
use super::mac::*;
use super::oui::vendor_of;
use super::phy::*;
use crate::util::{Blocker, hex, power_db};
use onair_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use onair_dsp::Mixer;

const BLOCK: usize = 4096;
const NET_MAX: usize = 200;
const WIDTH_CHOICES: [&str; 6] = ["Auto", "1 MHz", "2 MHz", "4 MHz", "8 MHz", "16 MHz"];

struct Sub {
    hz: f64,
    mix: Mixer,
    buf: Vec<Complex32>,
    chain: Chain,
}

#[derive(Clone, Debug, Default)]
struct Net {
    bssid: String,
    vendor: String,
    vendor_ie: String,
    ssid: Option<String>,
    comp: Option<u32>,
    freq_mhz: Option<f64>,
    primary_mhz: Option<f64>,
    ccf: u8,
    op_class: u8,
    op_width_mhz: u32,
    seen_width_mhz: u32,
    mcs: u32,
    nss: usize,
    pre: u8,
    snr_db: f32,
    rssi: f32,
    security: String,
    interval_tu: u16,
    country: String,
    beacons: u64,
    packets: u64,
    first: f64,
    last: f64,
}

pub struct HalowReceiver {
    rate: f64,
    width_sel: usize,
    sub_scan: bool,
    tuned_hz: Option<f64>,
    dirty: bool,
    chains: Vec<Chain>,
    subs: Vec<Sub>,
    blk: Blocker,
    n_in: i64,
    events: Vec<Event>,
    nets: Vec<Net>,
    recent: Vec<(Vec<u8>, f64)>,
    acc: Stats,
    ok: u64,
    bad_fcs: u64,
    undecoded: u64,
    last_good: f64,
    snr_avg: f32,
    level: f32,
    tables_due: bool,
}

impl HalowReceiver {
    pub fn new(rate: f64) -> Self {
        HalowReceiver {
            rate,
            width_sel: 0,
            sub_scan: true,
            tuned_hz: None,
            dirty: true,
            chains: Vec::new(),
            subs: Vec::new(),
            blk: Blocker::default(),
            n_in: 0,
            events: Vec::new(),
            nets: Vec::new(),
            recent: Vec::new(),
            acc: Stats::default(),
            ok: 0,
            bad_fcs: 0,
            undecoded: 0,
            last_good: -1e9,
            snr_avg: 0.0,
            level: -200.0,
            tables_due: true,
        }
    }

    fn mask(&self) -> u32 {
        if self.width_sel == 0 {
            31
        } else {
            1 << (self.width_sel - 1)
        }
    }

    fn fold_stats(&mut self) {
        for c in self
            .chains
            .iter()
            .map(|c| &c.stats)
            .chain(self.subs.iter().map(|s| &s.chain.stats))
        {
            self.acc.preambles += c.preambles;
            self.acc.sig_ok += c.sig_ok;
            self.acc.sig_bad += c.sig_bad;
            self.acc.data_bad += c.data_bad;
        }
    }

    fn rebuild(&mut self) {
        self.dirty = false;
        self.fold_stats();
        self.chains.clear();
        self.subs.clear();
        self.blk.clear();
        if self.rate.is_nan() || self.rate < 2e6 - 1.0 {
            return;
        }
        let mask = self.mask();
        let rate = self.rate;
        let mut add = |ri: f64, w: &[usize]| {
            let mut c = Chain::new(rate, ri, w);
            c.set_width_mask(mask);
            self.chains.push(c);
        };
        add(4e6, &[W2, W1, W4]);
        if rate >= min_rate_hz(W8) - 1.0 {
            add(8e6, &[W8]);
        }
        if rate >= min_rate_hz(W16) - 1.0 {
            add(16e6, &[W16]);
        }
        if !self.sub_scan {
            return;
        }
        let mut offs: Vec<(f64, usize)> = Vec::new();
        if mask & 1 != 0 && rate >= 2.9e6 {
            let mut hz = 0.5e6;
            while hz + 0.6e6 <= 0.42 * rate && offs.len() < 12 {
                offs.push((-hz, W1));
                offs.push((hz, W1));
                hz += 1e6;
            }
        }
        if mask & 2 != 0 && rate >= 4e6 - 1.0 {
            let mut hz = 0.5e6;
            let mut n = 0;
            while hz + 1.1e6 <= 0.42 * rate && n < 16 {
                offs.push((-hz, W2));
                offs.push((hz, W2));
                hz += 0.5e6;
                n += 2;
            }
        }
        for (hz, w) in offs {
            let mut c = Chain::new(rate, 4e6, &[w]);
            c.set_width_mask(1 << w);
            self.subs.push(Sub {
                hz,
                mix: Mixer::new(rate, -hz),
                buf: Vec::new(),
                chain: c,
            });
        }
    }

    fn sec(&self) -> f64 {
        self.n_in as f64 / self.rate.max(1.0)
    }

    fn block(&mut self, x: &[Complex32], out: &mut RxOutput) {
        let mut ev = std::mem::take(&mut self.events);
        let mut got: Vec<(Event, f64, f64)> = Vec::new();
        for c in &mut self.chains {
            ev.clear();
            c.feed(x, &mut ev);
            let r = c.rate();
            got.extend(ev.drain(..).map(|e| (e, 0.0, r)));
        }
        for s in &mut self.subs {
            ev.clear();
            s.mix.process(x, &mut s.buf);
            s.chain.feed(&s.buf, &mut ev);
            let (hz, r) = (s.hz, s.chain.rate());
            got.extend(ev.drain(..).map(|e| (e, hz, r)));
        }
        self.events = ev;
        for (e, hz, r) in got {
            self.on_event(&e, hz, r, out);
        }
        self.n_in += x.len() as i64;
    }

    fn chan_text(&self, sub_hz: f64, w: usize) -> (Option<f64>, String) {
        let Some(f) = self.tuned_hz.map(|t| (t + sub_hz) / 1e6) else {
            return (None, String::new());
        };
        let ch = region_of(f).and_then(|r| nearest_channel(r, f, width_mhz(w)).map(|c| (r, c)));
        let s = match ch {
            Some((r, c)) => format!("{} ch {} ({:.1} MHz)", REGIONS[r].code, c.0, c.1),
            None => format!("{f:.3} MHz"),
        };
        (Some(f), s)
    }

    fn on_event(&mut self, e: &Event, sub_hz: f64, chain_rate: f64, out: &mut RxOutput) {
        let t = e.at as f64 / chain_rate;
        let sg = &e.sig;
        let w = sg.w;
        let phy = format!(
            "{} MHz {} MCS {} ({}){}{}",
            width_mhz(w),
            preamble_name(sg.pre),
            sg.mcs,
            mcs_info(sg.mcs).name,
            if sg.nss() > 1 {
                format!(", {} streams", sg.nss())
            } else {
                String::new()
            },
            if sg.sgi { ", short GI" } else { "" }
        );
        let (freq, chan) = self.chan_text(sub_hz, w);
        let base = |d: Decode| {
            let d = d
                .field("time_s", format!("{t:.4}"))
                .field("width_mhz", width_mhz(w))
                .field("preamble", preamble_name(sg.pre))
                .field("mcs", sg.mcs)
                .field("modulation", mcs_info(sg.mcs).name)
                .field("streams", sg.nss())
                .field("short_gi", sg.sgi)
                .field(
                    "rate_mbps",
                    format!("{:.2}", data_rate_mbps(w, sg.mcs, sg.nss(), sg.sgi)),
                )
                .field("snr_db", format!("{:.1}", e.snr_db))
                .field("level_db", format!("{:.1}", e.rssi))
                .field("cfo_hz", format!("{:.0}", e.cfo_hz))
                .field("offset_mhz", format!("{:.1}", sub_hz / 1e6));
            if chan.is_empty() {
                d
            } else {
                d.field("channel", &chan)
            }
        };
        let Some(psdu) = &e.psdu else {
            self.undecoded += 1;
            self.last_good = t;
            self.tables_due = true;
            let what = if sg.ndp {
                format!("{} MHz null data packet", width_mhz(w))
            } else {
                format!(
                    "{phy}, {} {}: SIG field read, {} not decoded",
                    sg.len,
                    if sg.agg { "symbols" } else { "bytes" },
                    e.why
                )
            };
            out.decodes.push(
                base(Decode::new(super::ID, format!("PPDU {what}")))
                    .field("type", if sg.ndp { "NDP" } else { "PPDU" })
                    .field("not_decoded", e.why)
                    .field("partial_aid", sg.id),
            );
            return;
        };
        if !fcs_ok(psdu) {
            self.bad_fcs += 1;
            return;
        }
        if self
            .recent
            .iter()
            .any(|(p, s)| p == psdu && (s - t).abs() < 0.005)
        {
            return;
        }
        self.recent.push((psdu.clone(), t));
        if self.recent.len() > 16 {
            self.recent.remove(0);
        }
        self.ok += 1;
        self.last_good = t;
        self.snr_avg = if self.snr_avg == 0.0 {
            e.snr_db
        } else {
            0.8 * self.snr_avg + 0.2 * e.snr_db
        };
        self.tables_due = true;
        let body = &psdu[..psdu.len() - 4];
        let Some(f) = parse_frame(body) else {
            return;
        };
        let net = f.s1g_beacon || f.probe_resp || f.mgmt_beacon;
        let mut d = base(Decode::new(super::ID, String::new())).field("frame", &f.summary);
        if f.has_addrs {
            d = d.field("bssid", mac_text(&f.bssid));
            if f.sa != f.bssid && f.sa != [0; 6] {
                d = d.field("sa", mac_text(&f.sa));
            }
            if f.da != [0; 6] && f.da != [0xFF; 6] && f.da != f.bssid {
                d = d.field("da", mac_text(&f.da));
            }
        }
        let mut summary = format!(
            "{} {}",
            f.summary,
            if f.has_addrs {
                mac_text(&f.bssid)
            } else {
                String::new()
            }
        );
        if net {
            let i = self.net_entry(&mac_text(&f.bssid), t);
            let n = &mut self.nets[i];
            n.vendor = vendor_of(&f.bssid).to_string();
            n.seen_width_mhz = width_mhz(w);
            n.mcs = sg.mcs;
            n.nss = sg.nss();
            n.pre = sg.pre;
            n.snr_db = e.snr_db;
            n.rssi = e.rssi;
            n.packets += 1;
            if f.s1g_beacon || f.mgmt_beacon {
                n.beacons += 1;
            }
            n.last = t;
            if let Some(s) = &f.ssid {
                n.ssid = Some(s.clone());
            }
            if f.comp_ssid.is_some() {
                n.comp = f.comp_ssid;
            }
            if f.has_op {
                n.ccf = f.ccf;
                n.op_class = f.op_class;
                n.op_width_mhz = f.op_width_mhz;
                n.freq_mhz = chan_mhz(f.op_class, f.ccf).or(n.freq_mhz);
                n.primary_mhz = chan_mhz(f.op_class, f.primary).or(n.primary_mhz);
            }
            if n.freq_mhz.is_none() {
                n.freq_mhz = freq;
            }
            if !f.vendor_ies.is_empty() {
                n.vendor_ie = f
                    .vendor_ies
                    .iter()
                    .map(|o| {
                        let b: Vec<u8> = o
                            .split(':')
                            .filter_map(|h| u8::from_str_radix(h, 16).ok())
                            .collect();
                        let v = if o == "50:6F:9A" {
                            "Wi-Fi Alliance"
                        } else {
                            vendor_of(&b)
                        };
                        if v.is_empty() || v == "local" {
                            o.clone()
                        } else {
                            format!("{o} {v}")
                        }
                    })
                    .collect::<Vec<_>>()
                    .join(", ");
            }
            if let Some(c) = &f.country {
                n.country = c.clone();
            }
            n.security = security_name(f.security).to_string();
            if f.interval_tu > 0 {
                n.interval_tu = f.interval_tu;
            }
            // a compressed SSID resolved from a frame of the same network that carried the full one
            if let Some(s) = f.ssid.clone().filter(|s| !s.is_empty()) {
                let c = crc32(s.as_bytes());
                for o in &mut self.nets {
                    if o.ssid.is_none() && o.comp == Some(c) {
                        o.ssid = Some(s.clone());
                    }
                }
            }
            let i = self
                .nets
                .iter()
                .position(|x| x.bssid == mac_text(&f.bssid))
                .unwrap_or(0);
            if self.nets[i].ssid.is_none()
                && let Some(c) = self.nets[i].comp
                && let Some(s) = self
                    .nets
                    .iter()
                    .find(|o| o.comp == Some(c) && o.ssid.is_some())
                    .and_then(|o| o.ssid.clone())
            {
                self.nets[i].ssid = Some(s);
            }
            let n = &self.nets[i];
            summary = format!(
                "{} {} \"{}\"{}, {}, {}",
                if f.s1g_beacon {
                    if f.short_beacon {
                        "S1G short beacon"
                    } else {
                        "S1G beacon"
                    }
                } else if f.probe_resp {
                    "Probe response"
                } else {
                    "Beacon"
                },
                n.bssid,
                n.ssid
                    .clone()
                    .unwrap_or_else(|| n.comp.map(|c| format!("c:{c:08X}")).unwrap_or_default()),
                if n.vendor.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", n.vendor)
                },
                n.security,
                phy
            );
            if let (Some(fm), true) = (n.freq_mhz, f.has_op) {
                summary.push_str(&format!(
                    ", ch {} {:.1} MHz / {} MHz",
                    f.ccf, fm, f.op_width_mhz
                ));
            }
            d = d.field("security", &n.security);
            if let Some(s) = &f.ssid {
                d = d.field("ssid", s);
            }
            if let Some(c) = f.comp_ssid {
                d = d.field("compressed_ssid", format!("{c:08X}"));
            }
            if f.has_op {
                d = d
                    .field("op_class", f.op_class)
                    .field("op_channel", f.ccf)
                    .field("op_width_mhz", f.op_width_mhz)
                    .field("primary_channel", f.primary);
                if let Some(m) = chan_mhz(f.op_class, f.ccf) {
                    d = d.field("op_freq_mhz", format!("{m:.1}"));
                }
            }
            if f.interval_tu > 0 {
                d = d.field("beacon_interval_tu", f.interval_tu);
            }
            if let Some(v) = f.dtim_period {
                d = d.field("dtim_period", v);
            }
            if let Some(c) = &f.country {
                d = d.field("country", c);
            }
            if let Some(p) = f.long_preamble {
                d = d.field("long_preamble", p);
            }
            if !n.vendor.is_empty() {
                d = d.field("vendor", &n.vendor);
            }
            if !n.vendor_ie.is_empty() {
                d = d.field("vendor_ies", &n.vendor_ie);
            }
            if f.has_raw {
                d = d.field("raw", true);
            }
            if f.has_twt {
                d = d.field("twt", true);
            }
        } else {
            summary = format!("{}, {} bytes, {phy}", summary.trim_end(), psdu.len());
        }
        d.summary = summary;
        out.decodes.push(
            d.field("bytes", psdu.len())
                .field("hex", hex(&psdu[..psdu.len().min(64)])),
        );
    }

    fn net_entry(&mut self, key: &str, t: f64) -> usize {
        if let Some(i) = self.nets.iter().position(|n| n.bssid == key) {
            return i;
        }
        if self.nets.len() >= NET_MAX {
            let old = (0..self.nets.len())
                .min_by(|&a, &b| self.nets[a].last.total_cmp(&self.nets[b].last))
                .unwrap_or(0);
            self.nets.remove(old);
        }
        self.nets.push(Net {
            bssid: key.into(),
            first: t,
            ..Net::default()
        });
        self.nets.len() - 1
    }

    fn stats(&self) -> Stats {
        let mut s = self.acc;
        for c in self
            .chains
            .iter()
            .map(|c| &c.stats)
            .chain(self.subs.iter().map(|s| &s.chain.stats))
        {
            s.preambles += c.preambles;
            s.sig_ok += c.sig_ok;
            s.sig_bad += c.sig_bad;
            s.data_bad += c.data_bad;
        }
        s
    }

    fn tables(&self, out: &mut RxOutput) {
        let mut nets: Vec<&Net> = self.nets.iter().collect();
        nets.sort_by(|a, b| b.last.total_cmp(&a.last));
        out.tables.push(TableOut {
            key: "halow_networks".into(),
            title: "Wi-Fi HaLow networks".into(),
            columns: [
                "SSID",
                "BSSID",
                "Vendor",
                "MHz",
                "Width",
                "Seen",
                "MCS",
                "Pre",
                "Security",
                "SNR",
                "Level",
                "Beacons",
                "Packets",
                "Interval TU",
                "Country",
                "Vendor IEs",
                "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: nets
                .iter()
                .map(|n| {
                    vec![
                        n.ssid
                            .clone()
                            .map(|s| if s.is_empty() { "(hidden)".into() } else { s })
                            .unwrap_or_else(|| {
                                n.comp.map(|c| format!("c:{c:08X}")).unwrap_or_default()
                            }),
                        n.bssid.clone(),
                        n.vendor.clone(),
                        n.freq_mhz.map(|f| format!("{f:.1}")).unwrap_or_default(),
                        if n.op_width_mhz > 0 {
                            format!("{} MHz", n.op_width_mhz)
                        } else {
                            String::new()
                        },
                        format!("{} MHz", n.seen_width_mhz),
                        n.mcs.to_string(),
                        preamble_name(n.pre).into(),
                        n.security.clone(),
                        format!("{:.1}", n.snr_db),
                        format!("{:.1}", n.rssi),
                        n.beacons.to_string(),
                        n.packets.to_string(),
                        if n.interval_tu > 0 {
                            n.interval_tu.to_string()
                        } else {
                            String::new()
                        },
                        n.country.clone(),
                        n.vendor_ie.clone(),
                        format!("{:.1}", n.first),
                        format!("{:.1}", n.last),
                    ]
                })
                .collect(),
        });
        let s = self.stats();
        out.tables.push(TableOut {
            key: "halow_stats".into(),
            title: "Wi-Fi HaLow receiver".into(),
            columns: ["Counter", "Value"].map(String::from).to_vec(),
            rows: [
                ("Preambles detected", s.preambles),
                ("SIG fields read", s.sig_ok),
                ("SIG fields failed", s.sig_bad),
                ("Data fields failed", s.data_bad),
                ("Frames with good FCS", self.ok),
                ("Frames with bad FCS", self.bad_fcs),
                ("PPDUs read from the SIG only", self.undecoded),
            ]
            .iter()
            .map(|(k, v)| vec![k.to_string(), v.to_string()])
            .collect(),
        });
    }
}

impl Receiver for HalowReceiver {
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
        let s = self.stats();
        RxStatus {
            locked: self.sec() - self.last_good < 5.0,
            level_db: self.level,
            snr_db: (self.ok > 0).then_some(self.snr_avg),
            text: format!(
                "{} networks; {} frames, {} SIG-only; {} preambles, {} SIG fields read",
                self.nets.len(),
                self.ok,
                self.undecoded,
                s.preambles,
                s.sig_ok
            ),
            decodes: self.ok + self.undecoded,
        }
    }
    fn reset(&mut self) {
        self.dirty = true;
        self.last_good = -1e9;
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::choice(
                "width",
                "Channel width",
                WIDTH_CHOICES[self.width_sel],
                &WIDTH_CHOICES,
            ),
            Param::bool(
                "sub_scan",
                "Scan 1 / 2 MHz channels off the centre",
                self.sub_scan,
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let p = self
            .params()
            .into_iter()
            .find(|p| p.key == key)
            .ok_or_else(|| Error::Unsupported(format!("no setting \"{key}\"")))?;
        p.kind.check(value)?;
        match key {
            "width" => self.width_sel = WIDTH_CHOICES.iter().position(|c| *c == value).unwrap_or(0),
            _ => self.sub_scan = value == "true",
        }
        self.dirty = true;
        Ok(())
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        self.tuned_hz = (center > 0.0 && f.is_finite()).then_some(f);
    }
}
