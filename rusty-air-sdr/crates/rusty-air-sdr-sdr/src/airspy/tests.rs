// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::usb::fake::{ChanStream, Log, Req, log_of};
use std::sync::mpsc;
use std::time::Instant;

struct FakeAirspy {
    log: Log,
    rates: Vec<u32>,
    version: &'static str,
}

impl Control for FakeAirspy {
    fn vendor_in(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        len: usize,
    ) -> std::result::Result<Vec<u8>, String> {
        lock(&self.log).push(Req {
            dir_in: true,
            request,
            value,
            index,
            data: vec![],
        });
        Ok(match request {
            req::VERSION_STRING_READ => self.version.as_bytes().to_vec(),
            req::GET_SAMPLERATES if index == 0 => (self.rates.len() as u32).to_le_bytes().to_vec(),
            req::GET_SAMPLERATES => self
                .rates
                .iter()
                .take(index as usize)
                .flat_map(|r| r.to_le_bytes())
                .collect(),
            _ => vec![1; len.min(1)],
        })
    }
    fn vendor_out(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
    ) -> std::result::Result<(), String> {
        lock(&self.log).push(Req {
            dir_in: false,
            request,
            value,
            index,
            data: data.to_vec(),
        });
        Ok(())
    }
}

fn reqs(l: &[Req], r: u8) -> Vec<&Req> {
    l.iter().filter(|x| x.request == r).collect()
}

#[test]
fn tables_and_rates() {
    assert_eq!(stages_for(21, false), (14, 12, 13));
    assert_eq!(stages_for(0, false), (0, 0, 4));
    assert_eq!(stages_for(99, true), (14, 12, 13));
    assert_eq!(stages_for(10, true), (12, 4, 5));
    assert_eq!(
        pick_rate(&[10_000_000, 2_500_000], 2.4e6),
        Some((1, 2_500_000))
    );
    assert_eq!(
        pick_rate(&[10_000_000, 2_500_000], 3e6),
        Some((0, 10_000_000))
    );
    assert_eq!(
        pick_rate(&[6_000_000, 3_000_000], 20e6),
        Some((0, 6_000_000))
    );
    assert_eq!(pick_rate(&[], 1e6), None);
    let c = AirspyConfig::from_args(&Args::parse("gain=12,gainmode=sensitivity"), 1e6).unwrap();
    assert_eq!(
        c.gain,
        AirspyGain::Step {
            step: 12,
            sensitivity: true
        }
    );
    let c = AirspyConfig::from_args(&Args::parse("lna=20,vga=3"), 1e6).unwrap();
    assert_eq!(
        c.gain,
        AirspyGain::Stages {
            lna: 15,
            mixer: 8,
            vga: 3
        }
    );
    assert_eq!(
        AirspyConfig::from_args(&Args::parse(""), 1e6).unwrap().gain,
        AirspyGain::Auto
    );
}

#[test]
fn mini_setup_stream_and_shutdown() {
    let log = Log::default();
    let dev = Box::new(FakeAirspy {
        log: log.clone(),
        rates: vec![6_000_000, 3_000_000],
        version: "AirSpy MINI v1.0.0-rc10",
    });
    let (tx, rx) = mpsc::channel();
    let cfg = AirspyConfig::from_args(&Args::parse("gain=21,bias=on,freq=1090M"), 2.4e6).unwrap();
    let mut s =
        AirspySource::start(dev, Box::new(ChanStream(rx)), "Airspy 1234".into(), cfg).unwrap();
    assert_eq!(s.model(), "Mini");
    assert_eq!(s.sample_rate(), 3e6);
    assert!(
        s.describe()
            .starts_with("Airspy Mini 1234 (3 Msps, gain 21"),
        "{}",
        s.describe()
    );
    let l = log_of(&log);
    assert_eq!(reqs(&l, req::SET_SAMPLERATE)[0].index, 1);
    assert_eq!(
        reqs(&l, req::SET_FREQ)[0].data,
        1_090_000_000u32.to_le_bytes()
    );
    assert_eq!(reqs(&l, req::SET_LNA_GAIN)[0].index, 14);
    assert_eq!(reqs(&l, req::SET_MIXER_GAIN)[0].index, 12);
    assert_eq!(reqs(&l, req::SET_VGA_GAIN)[0].index, 13);
    let g = reqs(&l, req::GPIO_WRITE);
    assert_eq!((g[0].value, g[0].index), (1, 0x2d));
    assert_eq!(reqs(&l, req::RECEIVER_MODE).last().unwrap().value, 1);

    // a real tone at fs/4 - d of the 6 MHz ADC rate comes out at +2d of the IQ rate
    let n = 8000;
    let bytes: Vec<u8> = (0..n)
        .flat_map(|k| {
            let v = 2048.0 + 1000.0 * (2.0 * std::f64::consts::PI * 0.2 * k as f64).cos();
            (v.round() as u16).to_le_bytes()
        })
        .collect();
    for ch in bytes.chunks(1001) {
        tx.send(ch.to_vec()).unwrap();
    }
    let mut got = Vec::new();
    let mut buf = vec![Complex32::default(); 1024];
    let until = Instant::now() + Duration::from_secs(5);
    while got.len() < n / 2 && Instant::now() < until {
        let k = s.read(&mut buf).unwrap();
        got.extend_from_slice(&buf[..k]);
    }
    assert_eq!(got.len(), n / 2);
    let mut acc = Complex32::default();
    for w in got[500..].windows(2) {
        acc += w[1] * w[0].conj();
    }
    let f = acc.im.atan2(acc.re) / (2.0 * std::f32::consts::PI);
    assert!((f - 0.1).abs() < 1e-3, "{f}");

    s.set_center_frequency(137.5e6).unwrap();
    // one stage at a time: the two others keep their values
    s.set_gain(Some(10.0)).unwrap();
    let (lna, mixer, _) = stages_for(10, false);
    s.set_gain_stage("airspy.vga", 99.0).unwrap();
    assert_eq!(s.stage_values(), (lna, mixer, 15));
    s.set_gain_stage("airspy.lna", 3.0).unwrap();
    let st = s.gain_stages();
    assert_eq!(
        st.iter().map(|g| g.value).collect::<Vec<_>>(),
        [3.0, f32::from(mixer), 15.0]
    );
    let l = log_of(&log);
    assert_eq!(reqs(&l, req::SET_LNA_GAIN).last().unwrap().index, 3);
    assert_eq!(reqs(&l, req::SET_VGA_GAIN).last().unwrap().index, 15);
    assert!(s.set_gain_stage("hackrf.lna", 3.0).is_err());
    s.set_gain(None).unwrap();
    assert!(s.describe().contains("AGC"));
    drop(s);
    let l = log_of(&log);
    assert_eq!(reqs(&l, req::SET_LNA_AGC).last().unwrap().index, 1);
    assert_eq!(reqs(&l, req::RECEIVER_MODE).last().unwrap().value, 0);
    assert_eq!(reqs(&l, req::GPIO_WRITE).last().unwrap().value, 0);
}

#[test]
fn r2_picks_ten_msps() {
    let log = Log::default();
    let dev = Box::new(FakeAirspy {
        log: log.clone(),
        rates: vec![10_000_000, 2_500_000],
        version: "AirSpy NOS v1.0.0",
    });
    let (_tx, rx) = mpsc::channel();
    let cfg = AirspyConfig::from_args(&Args::parse(""), 8e6).unwrap();
    let s = AirspySource::start(dev, Box::new(ChanStream(rx)), "Airspy".into(), cfg).unwrap();
    assert_eq!((s.model(), s.sample_rate()), ("R2", 10e6));
    assert_eq!(reqs(&log_of(&log), req::SET_SAMPLERATE)[0].index, 0);
    let empty = Box::new(FakeAirspy {
        log,
        rates: vec![],
        version: "",
    });
    let (_tx, rx) = mpsc::channel();
    let cfg = AirspyConfig::from_args(&Args::parse(""), 8e6).unwrap();
    assert!(AirspySource::start(empty, Box::new(ChanStream(rx)), "Airspy".into(), cfg).is_err());
}
