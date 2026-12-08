// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Channel plans of the channelised analog voice services (a port of `chv_plan.cpp`): CB, FRS / GMRS, PMR446, amateur FM
//! repeaters, HFGCS and HF aviation voice, and the wireless microphone bands. Pure data and lookups. Receive aid only:
//! national rules differ and decide what may be used.
//!
//! Sources (public band plans): FCC 47 CFR 95 (CB, FRS / GMRS), ERC/REC 70-03 (CEPT CB), the German 80-channel and the UK
//! 27/81 plans, the Australian UHF CB plan, ECC Decision (15)05 (PMR446), the IARU region band plans, the HFGCS and VOLMET
//! station lists.

/// The services, one mode each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Service {
    Cb,
    Frs,
    Pmr,
    Ham,
    HfVoice,
    Mdc,
    Mic,
    Fsync,
}

impl Service {
    /// Follows every FM carrier of the span and decodes a data burst on it.
    pub fn is_id(self) -> bool {
        matches!(self, Service::Mdc | Service::Fsync)
    }
    pub fn name(self) -> &'static str {
        match self {
            Service::Cb => "CB radio",
            Service::Frs => "FRS / GMRS",
            Service::Pmr => "PMR446 analog",
            Service::Ham => "Ham FM repeaters",
            Service::HfVoice => "HFGCS / HF voice",
            Service::Mdc => "MDC-1200",
            Service::Mic => "Wireless mic finder",
            Service::Fsync => "Kenwood FleetSync",
        }
    }
}

/// How a channel is demodulated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Demod {
    Nfm,
    Am,
    Usb,
    Lsb,
    Wfm,
    /// CB: AM, FM or SSB, decided from the signal.
    Auto,
}

impl Demod {
    pub fn name(self) -> &'static str {
        match self {
            Demod::Nfm => "FM",
            Demod::Am => "AM",
            Demod::Usb => "USB",
            Demod::Lsb => "LSB",
            Demod::Wfm => "WFM",
            Demod::Auto => "AM / FM / SSB",
        }
    }
    pub fn from_name(s: &str) -> Option<Demod> {
        Some(match s {
            "FM" => Demod::Nfm,
            "AM" => Demod::Am,
            "USB" => Demod::Usb,
            "LSB" => Demod::Lsb,
            "auto" => Demod::Auto,
            _ => return None,
        })
    }
}

/// One channel of a plan.
#[derive(Clone, Debug)]
pub struct Channel {
    pub number: i32,
    pub label: String,
    /// Where to listen.
    pub mhz: f64,
    /// Repeater input (0: simplex).
    pub tx_mhz: f64,
    pub demod: Demod,
    pub bw_hz: f64,
    pub name: String,
    pub emergency: bool,
    pub calling: bool,
    /// HF voice: the minutes past the hour a scheduled broadcast starts (empty: always).
    pub minutes: Vec<i32>,
}

fn mk(number: i32, label: &str, mhz: f64, demod: Demod, bw_hz: f64, name: &str) -> Channel {
    Channel {
        number,
        label: label.to_owned(),
        mhz,
        tx_mhz: 0.0,
        demod,
        bw_hz,
        name: name.to_owned(),
        emergency: false,
        calling: false,
        minutes: Vec::new(),
    }
}

/// The region names of a service; index 0 is the default.
pub fn regions(s: Service) -> &'static [&'static str] {
    match s {
        Service::Cb => &["eu", "eu80", "uk", "us", "au_uhf"],
        Service::Frs => &["us"],
        Service::Pmr => &["eu"],
        Service::Ham => &["r1", "r2", "r3"],
        Service::HfVoice => &["world"],
        Service::Mdc | Service::Fsync => &["world"],
        Service::Mic => &["eu", "us"],
    }
}

fn cb_mhz(n: i32, cept: bool) -> f64 {
    const US: [f64; 40] = [
        26.965, 26.975, 26.985, 27.005, 27.015, 27.025, 27.035, 27.055, 27.065, 27.075, 27.085,
        27.105, 27.115, 27.125, 27.135, 27.155, 27.165, 27.175, 27.185, 27.205, 27.215, 27.225,
        27.255, 27.235, 27.245, 27.265, 27.275, 27.285, 27.295, 27.305, 27.315, 27.325, 27.335,
        27.345, 27.355, 27.365, 27.375, 27.385, 27.395, 27.405,
    ];
    if cept && (23..=25).contains(&n) {
        return 27.235 + 0.010 * (n - 23) as f64;
    }
    US[(n - 1).clamp(0, 39) as usize]
}

fn build_au_uhf() -> Vec<Channel> {
    const F: [f64; 80] = [
        476.4250, 476.4500, 476.4750, 476.5000, 476.5250, 476.5500, 476.5750, 476.6000, 476.6250,
        476.6500, 476.6750, 476.7000, 476.7250, 476.7500, 476.7750, 476.8000, 476.8250, 476.8500,
        476.8750, 476.9000, 476.9250, 476.9500, 476.9750, 477.0000, 477.0250, 477.0500, 477.0750,
        477.1000, 477.1250, 477.1500, 477.1750, 477.2000, 477.2250, 477.2500, 477.2750, 477.3000,
        477.3250, 477.3500, 477.3750, 477.4000, 476.4375, 476.4625, 476.4875, 476.5125, 476.5375,
        476.5625, 476.5875, 476.6125, 476.6375, 476.6625, 476.6875, 476.7125, 476.7375, 476.7625,
        476.7875, 476.8125, 476.8375, 476.8625, 476.8875, 476.9125, 0.0, 0.0, 0.0, 477.0125,
        477.0375, 477.0625, 477.0875, 477.1125, 477.1375, 477.1625, 477.1875, 477.2125, 477.2375,
        477.2625, 477.2875, 477.3125, 477.3375, 477.3625, 477.3875, 477.4125,
    ];
    let mut v = Vec::new();
    for n in 1..=80i32 {
        let f = F[(n - 1) as usize];
        if f == 0.0 {
            continue;
        }
        let out = n <= 8 || (41..=48).contains(&n);
        let mut c = mk(
            n,
            &n.to_string(),
            f,
            Demod::Nfm,
            12500.0,
            &format!("Ch {n}"),
        );
        if out {
            c.tx_mhz = F[(n + 29) as usize];
            c.name += " repeater";
        }
        match n {
            5 | 35 => {
                c.emergency = true;
                c.name = format!("Ch {n} emergency");
            }
            11 => {
                c.calling = true;
                c.name = "Ch 11 calling".into();
            }
            22 | 23 => {
                c.bw_hz = 25000.0;
                c.name = format!("Ch {n} data");
            }
            _ => {}
        }
        v.push(c);
    }
    v
}

fn build_cb(region: usize) -> Vec<Channel> {
    if region == 4 {
        return build_au_uhf();
    }
    let cept = region != 3;
    let mut v = Vec::new();
    for n in 1..=40 {
        let mut c = mk(
            n,
            &n.to_string(),
            cb_mhz(n, cept),
            Demod::Auto,
            10000.0,
            &format!("Channel {n}"),
        );
        if n == 9 {
            c.emergency = true;
            c.name = "9 Emergency".into();
        }
        if n == 19 {
            c.calling = true;
            c.name = "19 Truckers, road information".into();
        }
        v.push(c);
    }
    if region == 1 {
        for n in 41..=80 {
            v.push(mk(
                n,
                &n.to_string(),
                26.565 + 0.010 * (n - 41) as f64,
                Demod::Auto,
                10000.0,
                &format!("Channel {n}"),
            ));
        }
    }
    if region == 2 {
        for n in 1..=40 {
            v.push(mk(
                40 + n,
                &format!("U{n}"),
                27.60125 + 0.010 * (n - 1) as f64,
                Demod::Nfm,
                10000.0,
                &format!("27/81 channel {n}"),
            ));
        }
    }
    v
}

fn build_frs() -> Vec<Channel> {
    let mut v = Vec::new();
    for n in 1..=22 {
        let mhz = if n <= 7 {
            462.5625 + 0.025 * (n - 1) as f64
        } else if n <= 14 {
            467.5625 + 0.025 * (n - 8) as f64
        } else {
            462.550 + 0.025 * (n - 15) as f64
        };
        let mut c = mk(
            n,
            &n.to_string(),
            mhz,
            Demod::Nfm,
            12500.0,
            &format!("Channel {n}"),
        );
        if n >= 15 {
            c.tx_mhz = 467.550 + 0.025 * (n - 15) as f64;
        }
        v.push(c);
    }
    v
}

fn build_pmr() -> Vec<Channel> {
    (1..=16)
        .map(|n| {
            mk(
                n,
                &n.to_string(),
                446.00625 + 0.0125 * (n - 1) as f64,
                Demod::Nfm,
                12500.0,
                &format!("Channel {n}"),
            )
        })
        .collect()
}

fn rpt(v: &mut Vec<Channel>, out_mhz: f64, shift: f64, label: &str, bw: f64) {
    let mut c = mk(0, label, out_mhz, Demod::Nfm, bw, label);
    c.tx_mhz = out_mhz + shift;
    v.push(c);
}

fn calling(label: &str, mhz: f64, bw: f64, name: &str) -> Channel {
    let mut c = mk(0, label, mhz, Demod::Nfm, bw, name);
    c.calling = true;
    c
}

fn build_ham(region: usize) -> Vec<Channel> {
    let mut v = Vec::new();
    match region {
        0 => {
            v.push(calling("V40", 145.500, 12500.0, "2 m calling 145.500"));
            for i in 0..16 {
                rpt(
                    &mut v,
                    145.600 + 0.0125 * i as f64,
                    -0.6,
                    &format!("RV{}", 48 + i),
                    12500.0,
                );
            }
            v.push(calling("U272", 433.500, 12500.0, "70 cm calling 433.500"));
            for i in 0..32 {
                let f = 438.650 + 0.025 * i as f64;
                rpt(&mut v, f, -7.6, &format!("{f:.4}"), 12500.0);
            }
        }
        1 => {
            v.push(calling(
                "146.520",
                146.520,
                15000.0,
                "2 m national calling 146.520",
            ));
            for i in 0..25 {
                let f = 146.610 + 0.015 * i as f64;
                rpt(&mut v, f, -0.6, &format!("{f:.3}"), 15000.0);
            }
            for i in 0..27 {
                let f = 147.000 + 0.015 * i as f64;
                rpt(&mut v, f, 0.6, &format!("{f:.3}"), 15000.0);
            }
            v.push(calling(
                "446.000",
                446.000,
                25000.0,
                "70 cm national calling 446.000",
            ));
            for i in 0..120 {
                let f = 442.000 + 0.025 * i as f64;
                rpt(&mut v, f, 5.0, &format!("{f:.3}"), 25000.0);
            }
        }
        _ => {
            v.push(calling("146.500", 146.500, 12500.0, "2 m calling 146.500"));
            for i in 0..15 {
                let f = 146.625 + 0.025 * i as f64;
                rpt(&mut v, f, -0.6, &format!("{f:.3}"), 12500.0);
            }
            v.push(calling(
                "438.500",
                438.500,
                25000.0,
                "70 cm calling 438.500",
            ));
            for i in 0..79 {
                let f = 438.025 + 0.025 * i as f64;
                rpt(&mut v, f, -5.0, &format!("{f:.3}"), 25000.0);
            }
        }
    }
    v.sort_by(|a, b| a.mhz.total_cmp(&b.mhz));
    for (i, c) in v.iter_mut().enumerate() {
        c.number = i as i32 + 1;
    }
    v
}

fn hf(label: &str, khz: f64, name: &str, minutes: &[i32]) -> Channel {
    let mut c = mk(0, label, khz / 1000.0, Demod::Usb, 2700.0, name);
    c.minutes = minutes.to_vec();
    c
}

fn build_hf() -> Vec<Channel> {
    let mut v = vec![
        hf("HFGCS 4724", 4724.0, "HFGCS 4724 kHz", &[]),
        hf("HFGCS 8992", 8992.0, "HFGCS 8992 kHz", &[]),
        hf("HFGCS 11175", 11175.0, "HFGCS 11175 kHz", &[]),
        hf("HFGCS 15016", 15016.0, "HFGCS 15016 kHz", &[]),
        hf(
            "MARS 13927",
            13927.0,
            "Military Auxiliary Radio System 13927 kHz",
            &[],
        ),
        hf("CFHF 11232", 11232.0, "Canadian Forces HF 11232 kHz", &[]),
    ];
    for k in [3413.0, 5505.0, 8957.0, 13264.0] {
        v.push(hf(
            &format!("Shannon {k}"),
            k,
            &format!("Shannon VOLMET {k} kHz"),
            &[],
        ));
    }
    for k in [5450.0, 11253.0] {
        v.push(hf(
            &format!("RAF {k}"),
            k,
            &format!("RAF Volmet (Military One) {k} kHz"),
            &[],
        ));
    }
    for k in [3485.0, 6604.0, 10051.0, 13270.0] {
        v.push(hf(
            &format!("Gander {k}"),
            k,
            &format!("Gander VOLMET {k} kHz"),
            &[20, 50],
        ));
        v.push(hf(
            &format!("New York {k}"),
            k,
            &format!("New York VOLMET {k} kHz"),
            &[0, 30],
        ));
    }
    v.sort_by(|a, b| a.mhz.total_cmp(&b.mhz).then(a.label.cmp(&b.label)));
    for (i, c) in v.iter_mut().enumerate() {
        c.number = i as i32 + 1;
    }
    v
}

/// The channels of a service in a region (MDC-1200, FleetSync and the microphone finder have none).
pub fn channels(s: Service, region: usize) -> Vec<Channel> {
    match s {
        Service::Cb => build_cb(region.min(4)),
        Service::Frs => build_frs(),
        Service::Pmr => build_pmr(),
        Service::Ham => build_ham(region.min(2)),
        Service::HfVoice => build_hf(),
        _ => Vec::new(),
    }
}

/// The channel with this label ("19", "ch 19", "U3"), case blind.
pub fn find_label<'a>(chs: &'a [Channel], text: &str) -> Option<&'a Channel> {
    let mut t: String = text
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_lowercase();
    for p in ["channel", "ch.", "ch"] {
        if let Some(r) = t.strip_prefix(p) {
            t = r.to_owned();
            break;
        }
    }
    if t.is_empty() {
        return None;
    }
    chs.iter().find(|c| {
        c.label
            .chars()
            .filter(|c| !c.is_whitespace())
            .collect::<String>()
            .to_lowercase()
            == t
    })
}

/// The carrier raster of a service (Hz).
pub fn raster_hz(s: Service, region: usize) -> f64 {
    match s {
        Service::Cb => {
            if region == 4 {
                12500.0
            } else {
                10000.0
            }
        }
        Service::Frs => 12500.0,
        Service::Pmr => 6250.0,
        Service::Ham => {
            if region == 1 {
                5000.0
            } else {
                12500.0
            }
        }
        Service::Mdc | Service::Fsync => 12500.0,
        Service::Mic => 25000.0,
        Service::HfVoice => 1000.0,
    }
}

/// Default centre of the plan (MHz).
pub const fn plan_centre_mhz(s: Service, region: usize) -> f64 {
    match s {
        Service::Cb => match region {
            4 => 476.9125,
            1 => 26.760,
            _ => 27.185,
        },
        Service::Frs => 462.6375,
        Service::Pmr => 446.1,
        Service::Ham => match region {
            0 => 145.6,
            1 => 146.76,
            _ => 146.8,
        },
        Service::HfVoice => 11.175,
        Service::Mdc | Service::Fsync => 155.0,
        Service::Mic => 590.0,
    }
}

/// The default centre of a service (Hz), region 0.
pub const fn plan_centre_mhz_const(s: Service) -> f64 {
    plan_centre_mhz(s, 0) * 1e6
}

/// A wireless microphone band.
#[derive(Clone, Copy, Debug)]
pub struct MicBand {
    pub lo_mhz: f64,
    pub hi_mhz: f64,
    pub name: &'static str,
    pub step_khz: f64,
}

/// The microphone bands of a region (0 Europe, 1 USA / Canada), UHF first, then VHF.
pub fn mic_bands(region: usize) -> &'static [MicBand] {
    const EU: &[MicBand] = &[
        MicBand {
            lo_mhz: 470.0,
            hi_mhz: 694.0,
            name: "UHF 470 - 694 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 823.0,
            hi_mhz: 832.0,
            name: "823 - 832 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 863.0,
            hi_mhz: 865.0,
            name: "863 - 865 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 169.0,
            hi_mhz: 171.0,
            name: "VHF 169 - 171 MHz",
            step_khz: 25.0,
        },
        MicBand {
            lo_mhz: 173.8,
            hi_mhz: 175.0,
            name: "VHF 173.8 - 175.0 MHz",
            step_khz: 25.0,
        },
        MicBand {
            lo_mhz: 174.0,
            hi_mhz: 216.0,
            name: "VHF 174 - 216 MHz",
            step_khz: 25.0,
        },
    ];
    const US: &[MicBand] = &[
        MicBand {
            lo_mhz: 470.0,
            hi_mhz: 608.0,
            name: "UHF 470 - 608 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 614.0,
            hi_mhz: 698.0,
            name: "UHF 614 - 698 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 902.0,
            hi_mhz: 928.0,
            name: "902 - 928 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 944.0,
            hi_mhz: 952.0,
            name: "944 - 952 MHz",
            step_khz: 100.0,
        },
        MicBand {
            lo_mhz: 169.0,
            hi_mhz: 171.0,
            name: "VHF 169 - 171 MHz",
            step_khz: 25.0,
        },
        MicBand {
            lo_mhz: 173.8,
            hi_mhz: 175.0,
            name: "VHF 173.8 - 175.0 MHz",
            step_khz: 25.0,
        },
        MicBand {
            lo_mhz: 174.0,
            hi_mhz: 216.0,
            name: "VHF 174 - 216 MHz",
            step_khz: 25.0,
        },
    ];
    if region == 1 { US } else { EU }
}

/// The narrowest microphone band holding the frequency.
pub fn mic_band_at(mhz: f64, region: usize) -> Option<&'static MicBand> {
    mic_bands(region)
        .iter()
        .filter(|b| mhz >= b.lo_mhz && mhz <= b.hi_mhz)
        .min_by(|a, b| (a.hi_mhz - a.lo_mhz).total_cmp(&(b.hi_mhz - b.lo_mhz)))
}

/// True when a scheduled broadcast is on the air at this minute of the hour (5 minute slots).
pub fn on_air_at_minute(c: &Channel, m: i32) -> bool {
    if c.minutes.is_empty() {
        return true;
    }
    let m = m.rem_euclid(60);
    c.minutes.iter().any(|s| (m - s).rem_euclid(60) < 5)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plans() {
        let cb = channels(Service::Cb, 0);
        assert_eq!(cb.len(), 40);
        assert_eq!(find_label(&cb, "ch 19").unwrap().mhz, 27.185);
        assert!((find_label(&cb, "23").unwrap().mhz - 27.235).abs() < 1e-9);
        let us = channels(Service::Cb, 3);
        assert!((find_label(&us, "23").unwrap().mhz - 27.255).abs() < 1e-9);
        assert_eq!(channels(Service::Cb, 1).len(), 80);
        assert_eq!(channels(Service::Cb, 2).len(), 80);
        assert_eq!(channels(Service::Cb, 4).len(), 77);
        let frs = channels(Service::Frs, 0);
        assert!((frs[7].mhz - 467.5625).abs() < 1e-9 && (frs[14].mhz - 462.55).abs() < 1e-9);
        assert!((channels(Service::Pmr, 0)[15].mhz - 446.19375).abs() < 1e-9);
        assert_eq!(channels(Service::Ham, 0).len(), 50);
        assert_eq!(channels(Service::HfVoice, 0).len(), 20);
        assert!(mic_band_at(174.5, 0).unwrap().name.contains("173.8"));
        let g = channels(Service::HfVoice, 0)
            .into_iter()
            .find(|c| c.label == "Gander 6604")
            .unwrap();
        assert!(on_air_at_minute(&g, 22) && !on_air_at_minute(&g, 26) && on_air_at_minute(&g, 54));
    }
}
