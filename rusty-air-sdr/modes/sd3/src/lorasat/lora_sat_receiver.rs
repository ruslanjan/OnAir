// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRa satellites (port of core/src/lorasat): LoRa frames from (and to) satellites on 137 - 440 MHz and 868 / 915 MHz. The LoRa
// physical layer of the mesh crate with what a satellite adds: a Doppler shift of up to +-10 kHz at 436 MHz and +-20 kHz at 868
// MHz, so the channel filter is widened by the largest shift of a pass, every spreading factor (and both common sync words) is
// searched unless a preset says otherwise, and each good frame gives a point of the pass's Doppler curve.
//
// The presets are public knowledge only, written from what the operators and the community ground-station networks publish
// (TinyGS, SatNOGS DB). NOTHING HERE WAS CHECKED AGAINST A REAL SIGNAL: every entry carries how sure we are.

use super::*;

impl Confidence {
    pub fn name(self) -> &'static str {
        match self {
            Confidence::Documented => "documented",
            Confidence::Plausible => "plausible",
            Confidence::Uncertain => "uncertain",
        }
    }
}

pub(super) const fn pr(
    name: &'static str,
    mhz: f64,
    sf: u32,
    bw_hz: f64,
    sync: Option<u8>,
    uplink_only: bool,
    conf: Confidence,
) -> Preset {
    Preset {
        name,
        mhz,
        sf,
        bw_hz,
        sync,
        uplink_only,
        conf,
    }
}

/// The preset within `tol_khz` of `mhz`.
pub fn nearest(mhz: f64, tol_khz: f64) -> Option<usize> {
    let mut best = None;
    let mut bd = tol_khz / 1e3;
    for (i, p) in PRESETS.iter().enumerate() {
        let d = (p.mhz - mhz).abs();
        if d <= bd {
            bd = d;
            best = Some(i);
        }
    }
    best
}

/// The largest Doppler shift at `mhz` of a satellite at `alt_km` (seen at 0 degrees elevation).
pub fn max_doppler_hz(mhz: f64, alt_km: f64) -> f64 {
    let r = RE + alt_km * 1e3;
    let v = (GM / r).sqrt();
    mhz * 1e6 * v * (RE / r) / C
}

/// The largest Doppler rate (straight overhead), Hz/s: an upper bound.
pub fn max_doppler_rate(mhz: f64, alt_km: f64) -> f64 {
    let r = RE + alt_km * 1e3;
    let v = (GM / r).sqrt();
    mhz * 1e6 / C * v * v / (alt_km * 1e3) * (RE / r)
}

pub(super) fn bw_of(s: &str) -> Option<f64> {
    match s {
        "41.7" => Some(125e3 / 3.0),
        "62.5" => Some(62.5e3),
        "125" => Some(125e3),
        "250" => Some(250e3),
        "500" => Some(500e3),
        _ => None,
    }
}

pub(super) fn bw_name(b: f64) -> &'static str {
    if b < 50e3 {
        "41.7"
    } else if b < 100e3 {
        "62.5"
    } else if b < 200e3 {
        "125"
    } else if b < 400e3 {
        "250"
    } else {
        "500"
    }
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            follow_dial: true,
            sf: Some(11),
            bw: Some(125e3),
            sync: None,
            preamble: 8,
            doppler_max: 0.0,
        }
    }
}

/// The Doppler rates tried for a frame of spreading factor `sf`: a demodulator follows a drift of up to about 0.4 bin over a
/// frame of some 50 symbols; beyond that the rate is taken out in steps (the rate of a pass is never positive).
pub(super) fn rate_steps(sf: u32, bw: f64, max_rate: f64) -> Vec<f64> {
    let ts = (1u64 << sf) as f64 / bw;
    let tol = 0.4 / (50.0 * ts * ts);
    let step = 2.0 * tol;
    let k = (max_rate / step).ceil().clamp(0.0, 12.0) as usize;
    (0..=k).map(|i| -(i as f64) * step).collect()
}

impl LoraSatReceiver {
    pub fn new(rate: f64) -> Self {
        let mut r = LoraSatReceiver {
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                RATE
            },
            cfg: Settings::default(),
            dial_hz: DEFAULT_MHZ * 1e6,
            preset: None,
            chans: Vec::new(),
            n_proc: 0,
            frames: Vec::new(),
            ok: 0,
            bad: 0,
            last_good: -1e9,
            last_cfo: 0.0,
            last_snr: 0.0,
            level: -200.0,
            dmax: 0.0,
            doppler: VecDeque::new(),
            plan: String::new(),
            dirty_table: false,
            recent: VecDeque::new(),
        };
        r.rebuild();
        r
    }

    pub(super) fn rebuild(&mut self) {
        let mut bws: Vec<f64>;
        let sfs: Vec<u32>;
        let syncs: Vec<u8>;
        self.preset = if self.cfg.follow_dial {
            nearest(self.dial_hz / 1e6, 15.0)
        } else {
            None
        };
        let all_sf: Vec<u32> = (7..=12).collect();
        if let Some(p) = self.preset.map(|i| PRESETS[i]) {
            bws = vec![p.bw_hz];
            sfs = if p.sf > 0 { vec![p.sf] } else { all_sf };
            syncs = p.sync.map(|s| vec![s]).unwrap_or(vec![0x12, 0x34]);
        } else {
            bws = self
                .cfg
                .bw
                .map(|b| vec![b])
                .unwrap_or(vec![125e3, 250e3, 500e3]);
            sfs = self.cfg.sf.map(|s| vec![s]).unwrap_or(all_sf);
            syncs = self.cfg.sync.map(|s| vec![s]).unwrap_or(vec![0x12, 0x34]);
        }
        let mhz = self.dial_hz / 1e6;
        self.dmax = if self.cfg.doppler_max > 0.0 {
            self.cfg.doppler_max
        } else {
            1.15 * max_doppler_hz(if mhz > 1.0 { mhz } else { 436.0 }, 600.0) + 2e3
        };
        bws.retain(|&b| 2.0 * (b + 2.0 * self.dmax) <= self.rate * 1.001 || 2.2 * b <= self.rate);
        self.chans.clear();
        let max_rate = 1.1 * max_doppler_rate(if mhz > 1.0 { mhz } else { 436.0 }, 600.0);
        for &bw in &bws {
            let filt = (bw + 2.0 * self.dmax).min(0.5 * self.rate);
            let ch = Channelizer::new(self.rate, 0.0, filt);
            let fs = ch.out_rate();
            // every rate a spreading factor needs, each with the demodulators that need it
            let mut rates: Vec<f64> = Vec::new();
            for &sf in &sfs {
                for r in rate_steps(sf, bw, max_rate) {
                    if !rates.iter().any(|&x| (x - r).abs() < 1e-6) {
                        rates.push(r);
                    }
                }
            }
            let hyps = rates
                .iter()
                .map(|&rate| Hyp {
                    rate,
                    nref: 0,
                    buf: ChanBuf::default(),
                    decs: sfs
                        .iter()
                        .filter(|&&sf| {
                            rate_steps(sf, bw, max_rate)
                                .iter()
                                .any(|&x| (x - rate).abs() < 1e-6)
                        })
                        .map(|&sf| {
                            Demod::new(
                                Params {
                                    sf,
                                    bw_hz: bw,
                                    cr: 8,
                                    preamble: self.cfg.preamble,
                                    sync_word: syncs[0],
                                    more_sync: syncs[1..].to_vec(),
                                    ldro: auto_ldro(sf, bw),
                                    crc: true,
                                    implicit_len: None,
                                },
                                fs,
                            )
                        })
                        .collect(),
                })
                .collect();
            self.chans.push(Chan {
                ch,
                scratch: ChanBuf::default(),
                n: 0,
                base: self.n_proc,
                bw,
                hyps,
            });
        }
        self.plan = format!(
            "{}, SF {}, {} kHz, sync {}, channel filter for a Doppler shift of up to +-{:.1} kHz",
            self.preset
                .map(|i| PRESETS[i].name)
                .unwrap_or("manual settings"),
            sfs.iter()
                .map(|s| s.to_string())
                .collect::<Vec<_>>()
                .join("/"),
            bws.iter()
                .map(|&b| bw_name(b))
                .collect::<Vec<_>>()
                .join("/"),
            syncs
                .iter()
                .map(|s| format!("0x{s:02X}"))
                .collect::<Vec<_>>()
                .join("/"),
            self.dmax / 1e3
        );
    }

    pub(super) fn now(&self) -> f64 {
        self.n_proc as f64 / self.rate
    }

    pub(super) fn on_frame(
        &mut self,
        ci: usize,
        f: &RxFrame,
        sf: u32,
        rate: f64,
        out: &mut RxOutput,
    ) {
        let c = &self.chans[ci];
        let t =
            (c.base as f64 + f.start_sample * c.ch.decim() as f64 - c.ch.delay_in()) / self.rate;
        let bw = c.bw;
        let good = f.crc_ok || !f.hdr.crc;
        // the same frame from another Doppler-rate hypothesis
        let sym = (1u64 << sf) as f64 / bw;
        if self
            .recent
            .iter()
            .any(|(rt, p)| (rt - t).abs() < 2.0 * sym && (p == &f.payload || !good))
        {
            return;
        }
        if !good {
            // counted once, from the demodulator without a ramp (the others see every frame too)
            if rate == 0.0 {
                self.bad += 1;
            }
            return;
        }
        self.recent.push_back((t, f.payload.clone()));
        while self.recent.len() > 16 {
            self.recent.pop_front();
        }
        self.ok += 1;
        self.last_good = self.now();
        self.last_cfo = f.cfo_hz;
        self.last_snr = f.snr_db;
        self.doppler.push_back(Point {
            t,
            hz: f.cfo_hz,
            sf,
            snr: f.snr_db,
        });
        while self.doppler.len() > 600 {
            self.doppler.pop_front();
        }
        self.dirty_table = true;
        let text: String = f
            .payload
            .iter()
            .map(|&b| {
                if (32..127).contains(&b) {
                    b as char
                } else {
                    '.'
                }
            })
            .collect();
        let hex: String = f
            .payload
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect::<Vec<_>>()
            .join(" ");
        let mut d = Decode::new(
            ID,
            format!(
                "LoRa SF{sf} {} kHz, {} bytes, Doppler {:+.0} Hz: {}",
                bw_name(bw),
                f.payload.len(),
                f.cfo_hz,
                text
            ),
        )
        .field("time_s", format!("{t:.3}"))
        .field("sf", sf)
        .field("bw_khz", bw_name(bw))
        .field("cr", format!("4/{}", f.hdr.cr))
        .field("sync", format!("0x{:02X}", f.sync_word))
        .field("crc", if f.hdr.crc { "ok" } else { "none" })
        .field("doppler_hz", format!("{:.1}", f.cfo_hz))
        .field("doppler_rate_hz_s", format!("{rate:.0}"))
        .field("freq_hz", format!("{:.0}", self.dial_hz + f.cfo_hz))
        .field("snr_db", format!("{:.1}", f.snr_db))
        .field("corrected", f.corrected)
        .field("hex", hex)
        .field("text", text);
        if let Some(p) = self.preset {
            d = d.field("preset", PRESETS[p].name);
        }
        out.decodes.push(d);
    }
}
