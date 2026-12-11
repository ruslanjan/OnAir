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
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::Mixer;

mod event;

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
