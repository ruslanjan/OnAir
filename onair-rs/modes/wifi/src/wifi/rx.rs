// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi network monitor (port of wifi_rx.cpp): the 802.11b DSSS chain (2.4 GHz, or an unknown band) and the OFDM receiver run side by
//! side on the same 20 Msps channel; beacons, probe responses and FILS discovery frames update the network table, every other frame is
//! only counted (data frames never decoded). A frame heard on a secondary 20 MHz of a wider 5 / 6 GHz BSS (the non-HT duplicate) is
//! counted, not listed again. `WifiCore` is shared with the ESP-NOW mode.

use onair_core::{Complex32, Decode, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use onair_mode_halow::halow::oui::vendor_of;

use super::chan::{BAND5, BAND24, band_name, band_of_mhz, channel_of, valid_channel};
use super::clients::ClientTracker;
use super::dsss::{DsssFrame, DsssRx};
use super::elems::{caps_text, fmt_short_ssid};
use super::ofdm::{OfdmFrame, OfdmRx};
use super::proto::{mac_text, parse_frame, rates_text, security_name};

pub const RATE: f64 = 20e6;
const AP_MAX: usize = 300;
const RSSI_HIST: usize = 24;

/// A frame from either PHY: `mpdu` without its FCS.
#[derive(Clone, Debug)]
pub struct RxFrame {
    pub mpdu: Vec<u8>,
    pub fcs_ok: bool,
    pub rate_kbps: u32,
    pub ofdm: bool,
    pub short_preamble: bool,
    pub rssi_db: f32,
    pub snr_db: f32,
    pub cfo_hz: f64,
    /// signal time of the frame start, seconds
    pub sec: f64,
}

/// Both PHYs on one 20 Msps channel and what the tuning says about the band and channel.
pub struct WifiCore {
    pub dsss: DsssRx,
    pub ofdm: OfdmRx,
    run_dsss: bool,
    /// 0 / 1 / 2 = 2.4 / 5 / 6 GHz, -1 unknown
    pub band: i32,
    /// the tuned channel, 0 unknown
    pub channel: i32,
    n: u64,
    df: Vec<DsssFrame>,
    of: Vec<OfdmFrame>,
    pub level: f32,
    pub snr_avg: f32,
    pub cfo_hz: f64,
    pub last_good: f64,
    pub ok: u64,
}

impl Default for WifiCore {
    fn default() -> Self {
        Self::new()
    }
}

impl WifiCore {
    pub fn new() -> Self {
        WifiCore {
            dsss: DsssRx::new(),
            ofdm: OfdmRx::new(),
            run_dsss: true,
            band: -1,
            channel: 0,
            n: 0,
            df: Vec::new(),
            of: Vec::new(),
            level: -200.,
            snr_avg: 0.,
            cfo_hz: 0.,
            last_good: -1e9,
            ok: 0,
        }
    }

    pub fn sec(&self) -> f64 {
        self.n as f64 / RATE
    }

    /// The demodulators only; tuning and counters stay.
    pub fn reset(&mut self) {
        self.dsss.reset();
        self.ofdm.reset();
        self.n = 0;
        self.last_good = -1e9;
    }

    pub fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let mhz = (center + offset) / 1e6;
        if !(center > 0. && mhz.is_finite()) {
            self.band = -1;
            self.channel = 0;
            self.run_dsss = true;
            return;
        }
        self.band = band_of_mhz(mhz);
        self.channel = if self.band < 0 {
            0
        } else {
            channel_of(self.band, mhz, if self.band == BAND24 { 1.0 } else { 2.5 })
        };
        self.run_dsss = self.band <= BAND24;
    }

    /// Frames with a good header (DSSS, `fcs_ok` false when the FCS failed) or a good FCS (OFDM), in time order within the block.
    pub fn process(&mut self, iq: &[Complex32], out: &mut Vec<RxFrame>) {
        if iq.is_empty() {
            return;
        }
        self.level = crate::util::power_db(&iq[..iq.len().min(8192)]);
        let first = out.len();
        if self.run_dsss {
            self.dsss.feed(iq, &mut self.df);
        }
        self.ofdm.feed(iq, &mut self.of);
        self.n += iq.len() as u64;
        for f in self.df.drain(..) {
            let n = f.data.len().saturating_sub(4);
            out.push(RxFrame {
                mpdu: f.data[..n].to_vec(),
                fcs_ok: f.fcs_ok,
                rate_kbps: f.rate_mbps * 1000,
                ofdm: false,
                short_preamble: f.short_preamble,
                rssi_db: f.rssi_db,
                snr_db: f.snr_db,
                cfo_hz: f.cfo_hz,
                sec: f.at as f64 / RATE,
            });
        }
        for f in self.of.drain(..) {
            let n = f.data.len().saturating_sub(4);
            out.push(RxFrame {
                mpdu: f.data[..n].to_vec(),
                fcs_ok: true,
                rate_kbps: f.info.rate_mbps * 1000,
                ofdm: true,
                short_preamble: false,
                rssi_db: f.info.rssi_db,
                snr_db: f.info.snr_db,
                cfo_hz: f.info.cfo_hz,
                sec: f.info.at as f64 / RATE,
            });
        }
        out[first..].sort_by(|a, b| a.sec.total_cmp(&b.sec));
        for f in &out[first..] {
            if f.fcs_ok {
                self.ok += 1;
                self.last_good = self.sec();
                if f.snr_db > 0. && f.snr_db.is_finite() {
                    self.snr_avg = if self.ok > 1 {
                        0.8 * self.snr_avg + 0.2 * f.snr_db
                    } else {
                        f.snr_db
                    };
                }
                self.cfo_hz = f.cfo_hz;
            }
        }
    }

    /// OFDM also reads 12 Mbit/s (QPSK 1/2).
    pub fn set_ofdm_qpsk(&mut self, on: bool) {
        self.ofdm.allow_qpsk = on;
    }
}

#[derive(Clone, Debug, Default)]
pub struct Ap {
    pub bssid: String,
    pub ssid: String,
    pub hidden: bool,
    pub vendor: String,
    pub channel: i32,
    pub heard_on: i32,
    pub security: i32,
    pub enterprise: bool,
    pub ciphers: String,
    pub rates: String,
    pub interval: i32,
    pub rssi: f32,
    pub rssi_hist: Vec<f32>,
    pub first: f64,
    pub last: f64,
    pub beacons: u64,
    pub probe_resps: u64,
    pub band: i32,
    pub width: i32,
    pub ofdm: bool,
    pub standard: String,
    pub caps: String,
    pub akms: String,
    pub pmf: i32,
    pub bss_color: i32,
    pub twt: bool,
    pub eht: bool,
    pub country: String,
    pub power_constraint: i32,
    pub mdid: i32,
    pub he6_reg: i32,
    pub neighbors: String,
    pub fils: bool,
    pub unsolicited: bool,
    pub fils_frames: u64,
}

#[derive(Default, Clone, Copy)]
pub struct Counts {
    pub per_type: [u64; 3],
    pub beacons: u64,
    pub probe_resps: u64,
    pub fils: u64,
    pub dup_frames: u64,
    pub bad_fcs: u64,
}

pub struct WifiReceiver {
    pub core: WifiCore,
    pub aps: Vec<Ap>,
    pub counts: Counts,
    pub clients: ClientTracker,
    frames: Vec<RxFrame>,
    next_table: f64,
    dirty: bool,
}

impl Default for WifiReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn run_salt() -> u32 {
    use std::hash::{BuildHasher, Hasher};
    let mut h = std::collections::hash_map::RandomState::new().build_hasher();
    h.write_u32(0x5A17);
    h.finish() as u32
}

impl WifiReceiver {
    pub fn new() -> Self {
        WifiReceiver {
            core: WifiCore::new(),
            aps: Vec::new(),
            counts: Counts::default(),
            clients: ClientTracker::new(run_salt()),
            frames: Vec::new(),
            next_table: 0.25,
            dirty: false,
        }
    }

    fn ap(&mut self, b: &[u8; 6], sec: f64) -> usize {
        let key = mac_text(b);
        if let Some(i) = self.aps.iter().position(|a| a.bssid == key) {
            return i;
        }
        if self.aps.len() >= AP_MAX {
            let old = (0..self.aps.len())
                .min_by(|&x, &y| self.aps[x].last.total_cmp(&self.aps[y].last))
                .unwrap_or(0);
            self.aps.remove(old);
        }
        self.aps.push(Ap {
            bssid: key,
            vendor: vendor_of(b).to_string(),
            first: sec,
            bss_color: -1,
            power_constraint: -1,
            mdid: -1,
            he6_reg: -1,
            width: 20,
            ..Default::default()
        });
        self.aps.len() - 1
    }

    fn accept(&mut self, fr: &RxFrame, out: &mut RxOutput) {
        if !fr.fcs_ok {
            self.counts.bad_fcs += 1;
            return;
        }
        let sec = self.core.sec();
        let (bnd, tuned) = (self.core.band, self.core.channel);
        let Some(f) = parse_frame(&fr.mpdu, bnd) else {
            return;
        };
        if (0..3).contains(&f.typ) {
            self.counts.per_type[f.typ as usize] += 1;
        }
        let bss = if fr.mpdu.len() >= 22 {
            mac_text(&f.bssid)
        } else {
            String::new()
        };
        if let Some(a) = self.clients.observe(&fr.mpdu, &bss, sec) {
            out.decodes.push(
                Decode::new(
                    super::ID,
                    format!(
                        "Deauthentication flood: {} frames from {} within 10 s",
                        a.frames, a.bssid
                    ),
                )
                .field("type", "deauth flood")
                .field("bssid", &a.bssid)
                .field("frames", a.frames),
            );
            self.dirty = true;
        }
        if !f.beacon && !f.probe_resp && !f.fils {
            return;
        }
        if bnd >= BAND5
            && tuned != 0
            && f.channel != 0
            && f.channel != tuned
            && valid_channel(bnd, f.channel)
            && !f.fils
        {
            self.counts.dup_frames += 1;
            return;
        }
        if f.fils {
            self.counts.fils += 1;
        } else if f.beacon {
            self.counts.beacons += 1;
        } else {
            self.counts.probe_resps += 1;
        }
        let i = self.ap(&f.bssid, sec);
        let a = &mut self.aps[i];
        if f.fils {
            a.fils = true;
            a.fils_frames += 1;
            if !f.ssid.is_empty() && a.ssid.is_empty() {
                a.ssid = f.ssid.clone();
            }
        } else if f.beacon {
            a.hidden = f.hidden;
            if !f.hidden {
                a.ssid = f.ssid.clone();
            }
            a.beacons += 1;
        } else {
            if !f.hidden {
                a.ssid = f.ssid.clone();
            }
            a.probe_resps += 1;
            if f.unsolicited {
                a.unsolicited = true;
            }
        }
        if f.channel != 0 {
            a.channel = f.channel;
        } else if tuned != 0 && a.channel == 0 && bnd != BAND24 {
            a.channel = tuned;
        }
        if tuned != 0 {
            a.heard_on = tuned;
        }
        if bnd >= 0 {
            a.band = bnd;
        }
        a.ofdm = fr.ofdm;
        if !f.fils {
            a.security = f.security;
            a.enterprise = f.enterprise;
            a.ciphers = f.ciphers.clone();
            let r = rates_text(&f.rates);
            if !r.is_empty() {
                a.rates = r;
            }
            a.interval = f.interval;
            let e = &f.el;
            a.width = e.width_mhz;
            a.standard = e.standard.clone();
            a.caps = caps_text(e);
            a.akms = e.akms.clone();
            a.pmf = e.pmf;
            a.bss_color = e.bss_color;
            a.twt = e.he_twt_req || e.he_twt_resp;
            a.eht = e.eht;
            if !e.country.is_empty() {
                a.country = e.country.clone();
            }
            if e.power_constraint >= 0 {
                a.power_constraint = e.power_constraint;
            }
            if e.mobility {
                a.mdid = e.mdid;
            }
            if e.he6 {
                a.he6_reg = e.he6_reg;
            }
            if !e.rnr.is_empty() {
                let mut t = String::new();
                for nb in &e.rnr {
                    if !t.is_empty() {
                        t += "; ";
                    }
                    t += &format!(
                        "{} ch {}",
                        band_name(if nb.band >= 0 { nb.band } else { 2 }),
                        nb.channel
                    );
                    if let Some(b) = &nb.bssid {
                        t += &format!(" {}", mac_text(b));
                    }
                    if nb.co_located {
                        t += " (co-located)";
                    }
                    if nb.unsolicited_probe {
                        t += " (unsolicited probe responses)";
                    }
                    if let Some(s) = nb.short_ssid {
                        t += &format!(" short SSID {}", fmt_short_ssid(s));
                    }
                }
                a.neighbors = t;
            }
        }
        a.rssi = fr.rssi_db;
        a.rssi_hist.push(fr.rssi_db);
        if a.rssi_hist.len() > RSSI_HIST {
            a.rssi_hist.remove(0);
        }
        a.last = sec;
        let a = &self.aps[i];
        let mut d = Decode::new(
            super::ID,
            format!(
                "{} {}{}",
                a.bssid,
                f.summary,
                if a.vendor.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", a.vendor)
                }
            ),
        )
        .field(
            "type",
            if f.fils {
                "FILS discovery"
            } else if f.beacon {
                "beacon"
            } else {
                "probe response"
            },
        )
        .field("bssid", &a.bssid)
        .field(
            "ssid",
            if f.hidden {
                "(hidden)"
            } else {
                f.ssid.as_str()
            },
        )
        .field("channel", a.channel)
        .field("band", if bnd >= 0 { band_name(bnd) } else { "" })
        .field(
            "phy",
            if fr.ofdm {
                format!("OFDM {} Mbit/s", fr.rate_kbps / 1000)
            } else {
                format!("DSSS {} Mbit/s", fr.rate_kbps / 1000)
            },
        )
        .field("rssi_dbfs", format!("{:.1}", fr.rssi_db))
        .field("snr_db", format!("{:.1}", fr.snr_db))
        .field("cfo_hz", format!("{:.0}", fr.cfo_hz));
        if !a.vendor.is_empty() {
            d = d.field("vendor", &a.vendor);
        }
        if !f.fils {
            d = d
                .field("security", security_name(f.security, f.enterprise))
                .field("interval_tu", f.interval)
                .field("width_mhz", a.width);
            for (k, v) in [
                ("ciphers", &a.ciphers),
                ("akm", &a.akms),
                ("standard", &a.standard),
                ("capabilities", &a.caps),
                ("rates", &a.rates),
                ("country", &a.country),
                ("neighbors", &a.neighbors),
            ] {
                if !v.is_empty() {
                    d = d.field(k, v);
                }
            }
            if a.pmf > 0 {
                d = d.field("pmf", if a.pmf == 2 { "required" } else { "capable" });
            }
        } else {
            d = d.field("short_ssid", fmt_short_ssid(f.short_ssid));
        }
        if f.unsolicited {
            d = d.field("unsolicited", "yes");
        }
        out.decodes.push(d);
        self.dirty = true;
    }

    fn tables(&self, out: &mut RxOutput) {
        let mut aps: Vec<&Ap> = self.aps.iter().collect();
        aps.sort_by(|a, b| b.last.total_cmp(&a.last));
        let pmf = |p: i32| match p {
            2 => "required",
            1 => "capable",
            _ => "",
        };
        out.tables.push(TableOut {
            key: "wifi_networks".into(),
            title: "Wi-Fi networks".into(),
            columns: [
                "SSID",
                "BSSID",
                "Vendor",
                "Band",
                "Ch",
                "Width",
                "Std",
                "Security",
                "AKM",
                "PMF",
                "Capabilities",
                "Level",
                "Beacons",
                "Probe resp",
                "Interval TU",
                "Rates",
                "Country",
                "Neighbours",
                "First s",
                "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: aps
                .iter()
                .map(|a| {
                    vec![
                        if a.hidden && a.ssid.is_empty() {
                            "(hidden)".into()
                        } else {
                            a.ssid.clone()
                        },
                        a.bssid.clone(),
                        a.vendor.clone(),
                        band_name(a.band).into(),
                        if a.channel != 0 {
                            a.channel.to_string()
                        } else {
                            String::new()
                        },
                        a.width.to_string(),
                        a.standard.clone(),
                        if a.fils && a.beacons == 0 && a.probe_resps == 0 {
                            String::new()
                        } else {
                            security_name(a.security, a.enterprise).into()
                        },
                        a.akms.clone(),
                        pmf(a.pmf).into(),
                        a.caps.clone(),
                        format!("{:.1}", a.rssi),
                        a.beacons.to_string(),
                        a.probe_resps.to_string(),
                        a.interval.to_string(),
                        a.rates.clone(),
                        a.country.clone(),
                        a.neighbors.clone(),
                        format!("{:.1}", a.first),
                        format!("{:.1}", a.last),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "wifi_clients".into(),
            title: "Wi-Fi clients (hashed tags)".into(),
            columns: [
                "Tag",
                "With AP",
                "Probes for",
                "Probe frames",
                "Data frames",
                "Last s",
            ]
            .map(String::from)
            .to_vec(),
            rows: self
                .clients
                .clients
                .iter()
                .map(|c| {
                    vec![
                        c.tag.clone(),
                        c.with_ap.clone(),
                        c.probes.join(", "),
                        c.probe_frames.to_string(),
                        c.data_frames.to_string(),
                        format!("{:.1}", c.last_sec),
                    ]
                })
                .collect(),
        });
        let c = &self.counts;
        let d = &self.core.dsss.stats;
        let o = &self.core.ofdm.stats;
        let rows = [
            ("management frames", c.per_type[0]),
            ("control frames", c.per_type[1]),
            ("data frames (counted only)", c.per_type[2]),
            ("beacons", c.beacons),
            ("probe responses", c.probe_resps),
            ("FILS discovery", c.fils),
            ("non-HT duplicates", c.dup_frames),
            ("deauth / disassoc", self.clients.deauths),
            ("EAPOL-Key (counted only)", self.clients.handshakes),
            ("DSSS SFD hits", d.sfd_hits),
            ("DSSS headers ok", d.headers_ok),
            ("DSSS headers bad", d.headers_bad),
            ("DSSS other rate (CCK)", d.other_rate),
            ("DSSS FCS bad", d.frames_bad),
            ("OFDM triggers", o.triggers),
            ("OFDM SIGNAL ok", o.signal_ok),
            ("OFDM SIGNAL bad", o.signal_bad),
            ("OFDM other rate", o.other_rate),
            ("OFDM FCS bad", o.frames_bad),
        ];
        out.tables.push(TableOut {
            key: "wifi_stats".into(),
            title: "Wi-Fi frames".into(),
            columns: ["Counter", "Value"].map(String::from).to_vec(),
            rows: rows
                .iter()
                .map(|(k, v)| vec![k.to_string(), v.to_string()])
                .collect(),
        });
    }
}

impl Receiver for WifiReceiver {
    fn mode(&self) -> ModeId {
        super::ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut fr = std::mem::take(&mut self.frames);
        self.core.process(iq, &mut fr);
        for f in fr.drain(..) {
            self.accept(&f, out);
        }
        self.frames = fr;
        let t = self.core.sec();
        if t >= self.next_table {
            self.next_table = t + 0.25;
            if self.dirty {
                self.dirty = false;
                self.tables(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let c = &self.core;
        RxStatus {
            locked: c.sec() - c.last_good < 5.0,
            level_db: c.level,
            snr_db: (c.ok > 0).then_some(c.snr_avg),
            text: if c.ok == 0 {
                if c.channel != 0 {
                    format!("listening on {} channel {}", band_name(c.band), c.channel)
                } else {
                    "listening for beacons".into()
                }
            } else {
                format!("{} networks, {} frames", self.aps.len(), c.ok)
            },
            decodes: c.ok,
        }
    }
    fn reset(&mut self) {
        self.core.reset();
        self.next_table = 0.25;
    }
    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.core.set_tuning(center, offset);
    }
}
