// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::usb::fake::{ChanStream, Log, Req, log_of};
use std::collections::HashMap;
use std::sync::mpsc;

struct FakeFx3 {
    log: Log,
    model: u8,
    ram: HashMap<u32, Vec<u8>>,
}

impl Control for FakeFx3 {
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
            req::TEST_FX3 => vec![self.model, 2, 1, 0],
            req::EZUSB_RW => {
                let addr = u32::from(value) | u32::from(index) << 16;
                self.ram.get(&addr).cloned().unwrap_or_else(|| vec![0; len])
            }
            _ => vec![],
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
        if request == req::EZUSB_RW && !data.is_empty() {
            self.ram
                .insert(u32::from(value) | u32::from(index) << 16, data.to_vec());
        }
        Ok(())
    }
}

fn image(sections: &[(u32, Vec<u32>)], entry: u32) -> Vec<u8> {
    let mut v = b"CY\x1c\xb0".to_vec();
    let mut sum = 0u32;
    for (addr, words) in sections {
        v.extend((words.len() as u32).to_le_bytes());
        v.extend(addr.to_le_bytes());
        for w in words {
            v.extend(w.to_le_bytes());
            sum = sum.wrapping_add(*w);
        }
    }
    v.extend(0u32.to_le_bytes());
    v.extend(entry.to_le_bytes());
    v.extend(sum.to_le_bytes());
    v
}

#[test]
fn firmware_image_and_upload() {
    let words: Vec<u32> = (0..1500).collect(); // 6000 bytes: two chunks
    let im = image(&[(0x4000_0000, words), (0x1000, vec![7])], 0x4000_1234);
    assert_eq!(firmware_problem(&im), None);
    let mut bad = im.clone();
    bad[20] ^= 1;
    assert!(firmware_problem(&bad).unwrap().contains("checksum"));
    assert!(
        firmware_problem(b"MZ0000000000000000")
            .unwrap()
            .contains("CY")
    );
    assert!(firmware_problem(&im[..30]).is_some());
    let log: Log = Default::default();
    let mut fx3 = FakeFx3 {
        log: log.clone(),
        model: 0,
        ram: HashMap::new(),
    };
    load_firmware(&mut fx3, &im).unwrap();
    let l = log_of(&log);
    let writes: Vec<_> = l.iter().filter(|r| !r.dir_in).collect();
    assert_eq!(writes.len(), 4); // 4096 + 1904 + 4 bytes, then the jump
    assert_eq!((writes[1].value, writes[1].index), (0x1000, 0x4000));
    assert_eq!(
        (writes[3].value, writes[3].index, writes[3].data.len()),
        (0x1234, 0x4000, 0)
    );
    assert_eq!(l.iter().filter(|r| r.dir_in).count(), 3);
}

#[test]
fn rates_and_gains() {
    assert_eq!(
        rate_plan(8e6, "auto"),
        RatePlan {
            adc_hz: 64_000_000,
            decim: 8,
            out_hz: 8e6
        }
    );
    assert_eq!(rate_plan(0.0, "auto").decim, 8);
    assert_eq!(
        rate_plan(40e6, "auto"),
        RatePlan {
            adc_hz: 128_000_000,
            decim: 3,
            out_hz: 128e6 / 3.0
        }
    );
    assert_eq!(rate_plan(100e6, "auto").decim, 1);
    assert_eq!(rate_plan(64.5e6, "auto").adc_hz, 129_000_000);
    assert_eq!(
        rate_plan(10e6, "exact"),
        RatePlan {
            adc_hz: 70_000_000,
            decim: 7,
            out_hz: 10e6
        }
    );
    assert_eq!(rate_plan(10e6, "128").decim, 12);
    let g = gains(0.0, 0.0);
    assert_eq!((g.dat31, g.ad8340, g.lna, g.vga), (0, 1, 0, 0));
    assert_eq!(gains(-10.0, 3.0).dat31, 20);
    let g = gains(90.0, 0.0);
    assert_eq!((g.lna, g.ad8340 & 0x80), (28, 0x80));
    assert_eq!(g.if_index, 126); // the AD8340 range is about 58 dB
    assert!(product_is_mk2("RX888mk2") && !product_is_mk2("LimeSDR-USB"));
}

fn sine(adc: f64, f: f64, n: usize, start: usize) -> Vec<u8> {
    (start..start + n)
        .flat_map(|k| {
            (((2.0 * std::f64::consts::PI * f * k as f64 / adc).cos() * 16000.0) as i16)
                .to_le_bytes()
        })
        .collect()
}

#[test]
fn fake_radio_hf_then_vhf() {
    let log: Log = Default::default();
    let fx3 = FakeFx3 {
        log: log.clone(),
        model: MODEL_MK2,
        ram: HashMap::new(),
    };
    let (tx, rx) = mpsc::channel();
    let mut cfg = Config::from_args(&Args::parse("rate=2M,freq=7.1M,gain=0,bias=on"), 2e6).unwrap();
    assert_eq!(cfg.plan.decim, 32);
    cfg.center = 7.1e6;
    let mut src = Rx888Source::start(
        Box::new(fx3),
        Box::new(ChanStream(rx)),
        "RX888 MkII t".into(),
        cfg,
    )
    .unwrap();
    assert_eq!(src.firmware(), (2, 1));
    let l = log_of(&log);
    let reqs: Vec<u8> = l.iter().map(|r| r.request).collect();
    assert_eq!(
        reqs,
        [
            req::STOP_FX3,
            req::TEST_FX3,
            req::TUNER_STANDBY,
            req::GPIO_FX3,
            req::START_ADC,
            req::SET_ARG,
            req::SET_ARG,
            req::START_FX3
        ]
    );
    assert_eq!(l[4].data, 64_000_000u32.to_le_bytes());
    assert_eq!(l[3].data, GPIO_BIAS_HF.to_le_bytes());
    // a tone 100 kHz above the dial comes out at +100 kHz
    let adc = 64e6;
    let mut k = 0;
    for _ in 0..8 {
        tx.send(sine(adc, 7.2e6, 65536, k)).unwrap();
        k += 65536;
    }
    let mut got = Vec::new();
    let t = Instant::now();
    while got.len() < 12000 && t.elapsed() < Duration::from_secs(20) {
        let mut b = [Complex32::default(); 4096];
        let n = src.read(&mut b).unwrap();
        got.extend_from_slice(&b[..n]);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(got.len() >= 12000, "{}", got.len());
    let tail = &got[2000..12000];
    let step = tail
        .windows(2)
        .map(|w| (w[1] * w[0].conj()).arg())
        .sum::<f32>()
        / (tail.len() - 1) as f32;
    let want = (2.0 * std::f64::consts::PI * 100e3 / 2e6) as f32;
    assert!((step - want).abs() < 0.01, "{step} {want}");
    let amp = tail.iter().map(|c| c.norm()).sum::<f32>() / tail.len() as f32;
    assert!((amp - 16000.0 / 32768.0).abs() < 0.02, "{amp}");
    // VHF: the input switch, the tuner, the R828D gains
    lock(&log).clear();
    src.set_center_frequency(145e6).unwrap();
    let reqs: Vec<(u8, u16, u16)> = log_of(&log)
        .iter()
        .map(|r| (r.request, r.value, r.index))
        .collect();
    assert_eq!(
        reqs,
        [
            (req::SET_ARG, 63, arg::DAT31),
            (req::SET_ARG, 1, arg::AD8340),
            (req::GPIO_FX3, 0, 0),
            (req::SET_ARG, 0x83, arg::AD8340),
            (req::TUNER_INIT, 0, 0),
            (req::TUNER_TUNE, 0, 0),
            (req::SET_ARG, 0, arg::R82XX_LNA),
            (req::SET_ARG, 0, arg::R82XX_VGA)
        ]
    );
    assert_eq!(log_of(&log)[5].data, 145_000_000u64.to_le_bytes());
    // same frequency again: nothing is sent
    lock(&log).clear();
    src.set_center_frequency(145e6).unwrap();
    assert!(log_of(&log).is_empty());
    // the VHF stages one at a time: only the changed one is sent
    let keys = |s: &Rx888Source| {
        s.gain_stages()
            .iter()
            .map(|g| g.key.clone())
            .collect::<Vec<_>>()
    };
    assert_eq!(keys(&src), ["rx888.lna", "rx888.vga"]);
    src.set_gain_stage("rx888.vga", 9.0).unwrap();
    let l = log_of(&log);
    assert_eq!(l.len(), 1);
    assert_eq!((l[0].value, l[0].index), (9, arg::R82XX_VGA));
    assert!(src.set_gain_stage("rx888.att", 10.0).is_err());
    // the HF input has the attenuator and the IF amplifier
    src.set_center_frequency(7.1e6).unwrap();
    assert_eq!(keys(&src), ["rx888.att", "rx888.if"]);
    lock(&log).clear();
    src.set_gain_stage("rx888.att", 10.2).unwrap();
    src.set_gain_stage("rx888.if", 40.0).unwrap();
    let sent: Vec<(u16, u16)> = log_of(&log).iter().map(|r| (r.value, r.index)).collect();
    assert_eq!(sent, [(20, arg::DAT31), (0x80 | 25, arg::AD8340)]);
    assert_eq!(src.gain_stages()[1].value, 40.0);
    drop(tx);
    drop(src);
    assert_eq!(log_of(&log).last().unwrap().request, req::STOP_FX3);
}

#[test]
fn other_sddc_model_is_refused() {
    let fx3 = FakeFx3 {
        log: Default::default(),
        model: 3,
        ram: HashMap::new(),
    };
    let (_tx, rx) = mpsc::channel();
    let cfg = Config::from_args(&Args::parse(""), 8e6).unwrap();
    assert!(matches!(
        Rx888Source::start(Box::new(fx3), Box::new(ChanStream(rx)), "x".into(), cfg),
        Err(Error::Unsupported(_))
    ));
}
