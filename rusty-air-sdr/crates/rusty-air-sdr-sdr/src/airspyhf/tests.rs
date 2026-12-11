// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::usb::fake::{ChanStream, Log, Req, log_of};
use std::sync::mpsc;
use std::time::Instant;

struct FakeHf {
    log: Log,
    cal: i32,
}

const RATES: [u32; 4] = [912_000, 768_000, 384_000, 192_000];

impl Control for FakeHf {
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
            req::GET_SAMPLERATES if index == 0 => 4u32.to_le_bytes().to_vec(),
            req::GET_SAMPLERATES => RATES.iter().flat_map(|r| r.to_le_bytes()).collect(),
            req::GET_SAMPLERATE_ARCHITECTURES => vec![0, 1, 1, 1],
            req::CONFIG_READ => {
                let mut v = CALIBRATION_MAGIC.to_le_bytes().to_vec();
                v.extend_from_slice(&self.cal.to_le_bytes());
                v.resize(len, 0xff);
                v
            }
            req::GET_BIAS_TEE_COUNT => 1i32.to_le_bytes().to_vec(),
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
fn gain_and_tuning_words() {
    // full gain does not bring the preamp in: only the user's switch does
    assert_eq!(att_for(48.0, false), (0, false));
    assert_eq!(att_for(42.0, false), (1, false));
    assert_eq!(att_for(0.0, true), (8, true));
    assert_eq!(att_for(f32::NAN, false), (8, false));
    assert_eq!(tuning(7_100_000.0, 0, 768e3, false), (7100, 0.0));
    let (k, off) = tuning(7_100_300.0, 0, 768e3, true);
    assert_eq!(k, 7292);
    assert!((off - (7_100_300.0 - 7_292_000.0)).abs() < 1e-6);
    let (k, _) = tuning(10e6, 1000, 192e3, false);
    assert_eq!(k, 10_000);
    assert!(HfConfig::from_args(&Args::parse("agc=sometimes"), 1e6).is_err());
}

#[test]
fn setup_mixes_the_offset_and_shuts_down() {
    let log = Log::default();
    let (tx, rx) = mpsc::channel();
    let cfg = HfConfig::from_args(&Args::parse("freq=7.1003M,gain=30,bias=on"), 700e3).unwrap();
    let mut s = AirspyHfSource::start(
        Box::new(FakeHf {
            log: log.clone(),
            cal: 0,
        }),
        Box::new(ChanStream(rx)),
        "Airspy HF+ 1".into(),
        cfg,
    )
    .unwrap();
    assert_eq!(s.sample_rate(), 768e3);
    assert!(s.low_if());
    let l = log_of(&log);
    assert_eq!(reqs(&l, req::SET_SAMPLERATE)[0].index, 1);
    assert_eq!(reqs(&l, req::SET_FREQ)[0].data, 7292u32.to_be_bytes());
    assert_eq!(reqs(&l, req::SET_ATT)[0].value, 3);
    assert_eq!(reqs(&l, req::SET_LNA)[0].value, 0);
    assert_eq!(reqs(&l, req::SET_BIAS_TEE)[0].value, 1);
    // a carrier at the wanted centre: in the raw stream it is at the
    // offset; after the mixer at 0 Hz (constant phase)
    let off = 7_100_300.0 - 7_292_000.0;
    let bytes: Vec<u8> = (0..4000)
        .flat_map(|n| {
            let p = 2.0 * std::f64::consts::PI * off * n as f64 / 768e3;
            let i = (16000.0 * p.cos()) as i16;
            let q = (16000.0 * p.sin()) as i16;
            [i.to_le_bytes(), q.to_le_bytes()].concat()
        })
        .collect();
    tx.send(bytes).unwrap();
    let mut got = Vec::new();
    let mut buf = vec![Complex32::default(); 4096];
    let until = Instant::now() + Duration::from_secs(5);
    while got.len() < 4000 && Instant::now() < until {
        let k = s.read(&mut buf).unwrap();
        got.extend_from_slice(&buf[..k]);
    }
    assert_eq!(got.len(), 4000);
    for z in &got {
        assert!(
            (z.re - 16000.0 / 32768.0).abs() < 2e-3 && z.im.abs() < 2e-3,
            "{z}"
        );
    }
    s.set_center_frequency(14.074e6).unwrap();
    s.set_gain(None).unwrap();
    assert!(s.describe().contains("AGC low"));
    drop(s);
    let l = log_of(&log);
    assert_eq!(
        reqs(&l, req::SET_FREQ).last().unwrap().data,
        (14_074u32 + 192).to_be_bytes()
    );
    assert_eq!(reqs(&l, req::SET_AGC).last().unwrap().value, 1);
    assert_eq!(reqs(&l, req::RECEIVER_MODE).last().unwrap().value, 0);
    assert_eq!(reqs(&l, req::SET_BIAS_TEE).last().unwrap().value, 0);
}

#[test]
fn stored_calibration_is_used() {
    let log = Log::default();
    let (_tx, rx) = mpsc::channel();
    let cfg = HfConfig::from_args(&Args::parse("freq=10M"), 912e3).unwrap();
    let s = AirspyHfSource::start(
        Box::new(FakeHf {
            log: log.clone(),
            cal: 50_000,
        }),
        Box::new(ChanStream(rx)),
        "x".into(),
        cfg,
    )
    .unwrap();
    assert!(!s.low_if());
    // 10 MHz * (1 + 50 ppm) = 10.0005 MHz -> 10001 kHz (rounded)
    assert_eq!(
        reqs(&log_of(&log), req::SET_FREQ)[0].data,
        10_001u32.to_be_bytes()
    );
}
