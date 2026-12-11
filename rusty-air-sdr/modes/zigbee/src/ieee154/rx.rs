// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Zigbee / Thread monitor: the frames devices send openly on one 802.15.4 channel (2.4 GHz O-QPSK, or the sub-GHz BPSK
//! channels at 868.3 / 906 - 924 MHz), as a sniffer shows them. Networks (PAN ID, extended PAN ID or Thread network name,
//! coordinator, join state), devices (short and extended address, vendor, role) and one decode per good frame. Receive only:
//! encrypted payloads stay encrypted. Port of core/src/zigbee/zigbee_rx.cpp without the key store decryption, the PCAP writer,
//! the wire tap, the topology map and the results file.

use super::bpsk::BpskDemod;
use super::mac::{self, ACK, BEACON, COMMAND, Frame};
use super::oqpsk::{DEMOD_RATE, OqpskDemod, PhyFrame};
use super::thread::{self, ThreadFrame};
use crate::util::{Front, hex};
use rusty_air_sdr_core::{
    Complex32, Decode, Error, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::collections::HashMap;

mod accept;
mod tables;

/// Which 802.15.4 PHY to demodulate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Phy {
    Oqpsk,
    Bpsk868,
    Bpsk915,
}

const PHY_CHOICES: &[&str] = &["auto", "2.4 GHz O-QPSK", "868 MHz BPSK", "915 MHz BPSK"];

/// One 802.15.4 channel's demodulator at the input rate: the front end and the PHY. Good frames (FCS checked) come out.
pub struct Phy154 {
    pub phy: Phy,
    rate: f64,
    front: Front,
    oq: OqpskDemod,
    bp: BpskDemod,
    out_rate: f64,
    bf: Vec<super::bpsk::BpskFrame>,
    pub fcs_bad: u64,
}

impl Phy154 {
    pub fn new(rate: f64, phy: Phy) -> Phy154 {
        let chip = match phy {
            Phy::Oqpsk => 2e6,
            Phy::Bpsk868 => 300e3,
            Phy::Bpsk915 => 600e3,
        };
        let (out_rate, cutoff) = if phy == Phy::Oqpsk {
            (DEMOD_RATE, 1.3e6)
        } else {
            (4.0 * chip, 1.1 * chip)
        };
        Phy154 {
            phy,
            rate,
            front: Front::new(rate, out_rate, cutoff.min(0.45 * rate)),
            oq: OqpskDemod::new(),
            bp: BpskDemod::new(chip),
            out_rate,
            bf: Vec::new(),
            fcs_bad: 0,
        }
    }

    pub fn set_soft(&mut self, on: bool) {
        self.oq.soft = on;
    }

    pub fn preambles(&self) -> u64 {
        self.oq.stats.preambles + self.bp.preambles
    }

    pub fn bad(&self) -> u64 {
        self.oq.stats.fcs_bad + self.fcs_bad
    }

    /// Input seconds consumed.
    pub fn seconds(&self) -> f64 {
        self.front.consumed() as f64 / self.rate
    }

    pub fn demod_rate(&self) -> f64 {
        self.out_rate
    }

    /// Feed input samples; good frames go to `out` (`start` in demodulator samples).
    pub fn feed(&mut self, iq: &[Complex32], out: &mut Vec<PhyFrame>) {
        let Phy154 {
            front,
            oq,
            bp,
            bf,
            phy,
            ..
        } = self;
        for &x in iq {
            if *phy == Phy::Oqpsk {
                front.push(x, |y| oq.push(y));
            } else {
                front.push(x, |y| bp.push(y, bf));
            }
        }
        if *phy == Phy::Oqpsk {
            oq.process(out);
        }
        for f in self.bf.drain(..) {
            if mac::fcs_ok(&f.psdu) {
                out.push(PhyFrame {
                    psdu: f.psdu,
                    rssi_db: f.rssi_db,
                    snr_db: f.snr_db,
                    cfo_hz: f.cfo_hz,
                    start: f.end_sample,
                    soft_fixed: false,
                });
            } else {
                self.fcs_bad += 1;
            }
        }
    }
}

#[derive(Clone, Debug, Default)]
struct Pan {
    pan: u16,
    channel: i32,
    ext_pan: String,
    network_name: String,
    thread_version: i32,
    coordinator: String,
    upper: bool,
    join_open: bool,
    stack_profile: i32,
    rssi: f32,
    packets: u64,
    last: f64,
}

#[derive(Clone, Debug, Default)]
struct Device {
    short: Option<u16>,
    ext: u64,
    vendor: &'static str,
    pan: u16,
    channel: i32,
    role: String,
    rssi: f32,
    packets: u64,
    last_sec: f64,
    last: String,
}

const PAN_MAX: usize = 100;
const DEV_MAX: usize = 600;

/// The receiver of the Zigbee and Thread modes.
pub struct Ieee154Receiver {
    id: ModeId,
    thread: bool,
    rate: f64,
    phy_choice: usize,
    phy: Phy154,
    center: Hz,
    offset: Hz,
    soft: bool,
    frames: Vec<PhyFrame>,
    pans: Vec<Pan>,
    devs: Vec<Device>,
    dev_short: HashMap<u32, usize>,
    dev_ext: HashMap<u64, usize>,
    good: u64,
    encrypted: u64,
    per_type: [u64; 8],
    snr_avg: f64,
    cfo: f64,
    level: f32,
    last_good: f64,
    dirty: bool,
    next_table: f64,
}

impl Ieee154Receiver {
    pub fn new(id: ModeId, thread: bool, rate: f64) -> Self {
        Ieee154Receiver {
            id,
            thread,
            rate,
            phy_choice: 0,
            phy: Phy154::new(rate, Phy::Oqpsk),
            center: 0.0,
            offset: 0.0,
            soft: true,
            frames: Vec::new(),
            pans: Vec::new(),
            devs: Vec::new(),
            dev_short: HashMap::new(),
            dev_ext: HashMap::new(),
            good: 0,
            encrypted: 0,
            per_type: [0; 8],
            snr_avg: 0.0,
            cfo: 0.0,
            level: -200.0,
            last_good: -100.0,
            dirty: false,
            next_table: 0.0,
        }
    }

    fn wanted_phy(&self) -> Phy {
        match self.phy_choice {
            1 => Phy::Oqpsk,
            2 => Phy::Bpsk868,
            3 => Phy::Bpsk915,
            _ => {
                let mhz = (self.center + self.offset) / 1e6;
                if self.center > 0.0 && mhz < 1000.0 && !self.thread {
                    if (mhz - 868.3).abs() < 5.0 {
                        Phy::Bpsk868
                    } else {
                        Phy::Bpsk915
                    }
                } else {
                    Phy::Oqpsk
                }
            }
        }
    }

    fn rebuild(&mut self) {
        let p = self.wanted_phy();
        if p != self.phy.phy {
            self.phy = Phy154::new(self.rate, p);
            self.phy.set_soft(self.soft);
        }
    }

    fn channel(&self) -> i32 {
        if self.center > 0.0 {
            mac::channel_code_of((self.center + self.offset) / 1e6)
        } else {
            0
        }
    }

    fn reindex(&mut self) {
        self.dev_short.clear();
        self.dev_ext.clear();
        for (i, d) in self.devs.iter().enumerate() {
            if let Some(s) = d.short {
                self.dev_short.insert((d.pan as u32) << 16 | s as u32, i);
            }
            if d.ext != 0 {
                self.dev_ext.insert(d.ext, i);
            }
        }
    }

    fn device(&mut self, pan: u16, short: Option<u16>, ext: u64, ch: i32, now: f64) -> usize {
        let si = short.and_then(|s| {
            self.dev_short
                .get(&((pan as u32) << 16 | s as u32))
                .copied()
        });
        let ei = if ext != 0 {
            self.dev_ext.get(&ext).copied()
        } else {
            None
        };
        let i = match si.or(ei) {
            Some(i) => i,
            None => {
                if self.devs.len() >= DEV_MAX {
                    let old = (0..self.devs.len())
                        .min_by(|&a, &b| self.devs[a].last_sec.total_cmp(&self.devs[b].last_sec))
                        .unwrap_or(0);
                    self.devs.remove(old);
                    self.reindex();
                }
                self.devs.push(Device {
                    pan,
                    channel: ch,
                    last_sec: now,
                    rssi: -200.0,
                    ..Device::default()
                });
                self.devs.len() - 1
            }
        };
        let d = &mut self.devs[i];
        if let (Some(s), None) = (short, d.short) {
            d.short = Some(s);
            self.dev_short.insert((pan as u32) << 16 | s as u32, i);
        }
        if ext != 0 && d.ext == 0 {
            d.ext = ext;
            d.vendor = mac::vendor_of_ext(ext);
            self.dev_ext.insert(ext, i);
        }
        d.pan = pan;
        if ch != 0 {
            d.channel = ch;
        }
        i
    }

    fn pan_entry(&mut self, pan: u16, ch: i32) -> usize {
        if let Some(i) = self
            .pans
            .iter()
            .position(|p| p.pan == pan && p.channel == ch)
        {
            return i;
        }
        if self.pans.len() >= PAN_MAX {
            let old = (0..self.pans.len())
                .min_by(|&a, &b| self.pans[a].last.total_cmp(&self.pans[b].last))
                .unwrap_or(0);
            self.pans.remove(old);
        }
        self.pans.push(Pan {
            pan,
            channel: ch,
            thread_version: -1,
            stack_profile: -1,
            ..Pan::default()
        });
        self.pans.len() - 1
    }
}

fn mle_text(c: i32) -> String {
    let n = thread::mle_command_name(c);
    if n.is_empty() {
        format!("command {c}")
    } else {
        n.to_string()
    }
}

impl Receiver for Ieee154Receiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        for x in iq {
            if x.re.is_finite() && x.im.is_finite() {
                p += (x.re as f64).powi(2) + (x.im as f64).powi(2);
            }
        }
        self.level = (10.0 * (p / iq.len() as f64 + 1e-20).log10()) as f32;
        let mut frames = std::mem::take(&mut self.frames);
        for chunk in iq.chunks(65536) {
            self.phy.feed(chunk, &mut frames);
            for f in frames.drain(..) {
                self.accept(&f, out);
            }
        }
        self.frames = frames;
        let now = self.phy.seconds();
        if now >= self.next_table {
            self.next_table = now + 0.25;
            if self.dirty {
                self.dirty = false;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let ch = self.channel();
        let text = if self.good == 0 {
            if ch != 0 {
                format!("listening on channel {}", mac::channel_code_name(ch))
            } else {
                "listening for 802.15.4 frames".into()
            }
        } else {
            format!(
                "{} networks, {} devices, {} frames ({} FCS failed), CFO {:.1} kHz",
                self.pans.len(),
                self.devs.len(),
                self.good,
                self.phy.bad(),
                self.cfo / 1e3
            )
        };
        RxStatus {
            locked: self.phy.seconds() - self.last_good < 5.0,
            level_db: self.level,
            snr_db: (self.good > 0).then_some(self.snr_avg as f32),
            text,
            decodes: self.good,
        }
    }

    fn reset(&mut self) {
        self.phy = Phy154::new(self.rate, self.wanted_phy());
        self.phy.set_soft(self.soft);
        self.last_good = -100.0;
        self.next_table = 0.0;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        if !self.thread {
            v.push(Param::choice(
                "phy",
                "PHY",
                PHY_CHOICES[self.phy_choice],
                PHY_CHOICES,
            ));
        }
        v.push(Param::bool(
            "soft",
            "Soft second try on FCS failure",
            self.soft,
        ));
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "phy" if !self.thread => {
                let i = PHY_CHOICES
                    .iter()
                    .position(|c| *c == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not a PHY")))?;
                self.phy_choice = i;
                self.rebuild();
                Ok(())
            }
            "soft" => {
                self.soft = match value {
                    "true" => true,
                    "false" => false,
                    _ => return Err(Error::Format(format!("\"{value}\": not true or false"))),
                };
                self.phy.set_soft(self.soft);
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.center = if center.is_finite() { center } else { 0.0 };
        self.offset = if offset.is_finite() { offset } else { 0.0 };
        self.rebuild();
    }
}
