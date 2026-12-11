// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::usb::fake::{ChanStream, Log, Req, VecSink, log_of};
use std::sync::mpsc;
use std::time::Instant;

/// A fake HackRF: answers the board id and gain requests, logs everything.
pub struct FakeHackRf {
    pub log: Log,
    pub board: u8,
    pub refuse_gain: bool,
}

impl Control for FakeHackRf {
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
            req::BOARD_ID_READ => vec![self.board],
            req::VERSION_STRING_READ => b"2024.02.1".to_vec(),
            req::SET_LNA_GAIN | req::SET_VGA_GAIN | req::SET_TXVGA_GAIN => {
                vec![u8::from(!self.refuse_gain)]
            }
            _ => vec![0; len.min(1)],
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

fn fake(board: u8) -> (Box<FakeHackRf>, Log) {
    let log = Log::default();
    (
        Box::new(FakeHackRf {
            log: log.clone(),
            board,
            refuse_gain: false,
        }),
        log,
    )
}

fn find(log: &[Req], r: u8) -> Vec<&Req> {
    log.iter().filter(|x| x.request == r).collect()
}

#[test]
fn filters_rates_and_packing() {
    assert_eq!(filter_below(5_000_000), 5_000_000);
    assert_eq!(filter_below(4_999_999), 3_500_000);
    assert_eq!(filter_below(1), 1_750_000);
    assert_eq!(filter_above(29e6), 28_000_000);
    assert_eq!(auto_filter_hz(10e6, 0.0), 5_000_000);
    assert_eq!(auto_filter_hz(8e6, 6.0), 5_000_000);
    assert_eq!(auto_filter_hz(8e6, 0.0), 3_500_000);
    assert_eq!(auto_filter_hz(2e6, 8.0), 1_750_000);
    assert_eq!(rate_fraction(10e6), (10_000_000, 1));
    assert_eq!(rate_fraction(8e6 / 3.0), (8_000_000, 3));
    assert_eq!(ppm_corrected(100e6, 0.0), 100e6);
    assert!((ppm_corrected(100e6, 10.0) - 99_999_000.01).abs() < 0.1);
    let mut v = Vec::new();
    tx_pack(
        &[
            Complex32::new(1.0, -1.0),
            Complex32::new(2.0, f32::NAN),
            Complex32::new(0.5, -0.003),
        ],
        &mut v,
    );
    assert_eq!(v, vec![127, 129, 127, 0, 64, 0]);
    assert_eq!(board_name(4), "HackRF One");
    assert_eq!(board_range(3), (50e6, 4e9));
    assert!(board_has_bias_tee(5) && !board_has_bias_tee(3));
}

#[test]
fn args_to_config() {
    let c = RxConfig::from_args(
        &Args::parse("lna=24,vga=30,amp=on,bias=1,bbfilter=7e6"),
        2.4e6,
    )
    .unwrap();
    assert_eq!(
        c.gain,
        Some(GainSetting {
            lna: 24,
            vga: 30,
            amp: true
        })
    );
    assert!(c.bias);
    assert_eq!(c.filter, Some(7_000_000));
    assert_eq!(c.rate, 2.4e6);
    let c = RxConfig::from_args(&Args::parse("gain=70,amp=off"), 48e3).unwrap();
    assert_eq!(c.rate, 2e6);
    assert!(!c.gain.unwrap().amp);
    let c = RxConfig::from_args(&Args::parse("gain=100"), 2e6).unwrap();
    assert!(!c.amp && !c.gain.unwrap().amp);
    let c = RxConfig::from_args(&Args::parse("amp=on"), 2e6).unwrap();
    assert!(c.amp && c.gain.is_none());
    assert_eq!(
        RxConfig::from_args(&Args::parse(""), 30e6).unwrap().gain,
        None
    );
    assert!(TxConfig::from_args(&Args::parse(""), 1e6).is_err());
    let t = TxConfig::from_args(&Args::parse("txvga=20,amp=1,freq=433.92M"), 2e6).unwrap();
    assert_eq!((t.txvga, t.amp, t.center), (20.0, true, 433.92e6));
}

#[test]
fn receive_setup_stream_and_shutdown() {
    let (dev, log) = fake(2);
    let (tx, rx) = mpsc::channel();
    let cfg =
        RxConfig::from_args(&Args::parse("lna=37,vga=33,bias=on,freq=433.92M"), 10e6).unwrap();
    let mut s =
        HackRfSource::start(dev, Box::new(ChanStream(rx)), "HackRF 925f".into(), cfg).unwrap();
    assert_eq!(s.board(), 2);
    assert!(
        s.describe()
            .starts_with("HackRF One 925f (10.0 Msps, LNA 37 VGA 33"),
        "{}",
        s.describe()
    );
    let l = log_of(&log);
    let rate = find(&l, req::SAMPLE_RATE_SET);
    assert_eq!(rate[0].data, [0x80, 0x96, 0x98, 0, 1, 0, 0, 0]);
    let filt = find(&l, req::BASEBAND_FILTER_SET);
    assert_eq!(
        (filt[0].value, filt[0].index),
        ((5_000_000u32 & 0xffff) as u16, (5_000_000u32 >> 16) as u16)
    );
    let f = find(&l, req::SET_FREQ);
    assert_eq!(f[0].data, [0xb1, 1, 0, 0, 192, 9, 14, 0]);
    assert_eq!(find(&l, req::SET_LNA_GAIN)[0].index, 32);
    assert_eq!(find(&l, req::SET_VGA_GAIN)[0].index, 32);
    assert_eq!(find(&l, req::ANTENNA_ENABLE)[0].value, 1);
    assert_eq!(
        find(&l, req::SET_TRANSCEIVER_MODE).last().unwrap().value,
        MODE_RX
    );

    tx.send(vec![0x7f, 0x80, 0x00, 0x40]).unwrap();
    let mut buf = vec![Complex32::default(); 16];
    let until = Instant::now() + Duration::from_secs(5);
    let mut got = Vec::new();
    while got.len() < 2 && Instant::now() < until {
        let n = s.read(&mut buf).unwrap();
        got.extend_from_slice(&buf[..n]);
    }
    assert_eq!(
        got,
        vec![
            Complex32::new(127.0 / 128.0, -1.0),
            Complex32::new(0.0, 0.5)
        ]
    );

    assert_eq!(
        s.set_center_frequency(1_090_000_000.5).unwrap(),
        1_090_000_000.0
    );
    s.set_gain(Some(70.0)).unwrap();
    // a high gain does not bring the amplifier in: only the user's switch does
    assert_eq!(s.gains(), gain_for_total(70, false));
    assert!(
        find(&log_of(&log), req::AMP_ENABLE)
            .iter()
            .all(|r| r.value == 0)
    );
    assert!(s.controls().amp);
    s.set_amp(true).unwrap();
    assert_eq!(
        find(&log_of(&log), req::AMP_ENABLE).last().unwrap().value,
        1
    );
    s.set_gain(Some(20.0)).unwrap();
    assert_eq!(s.gains(), gain_for_total(20, true));
    s.set_gain(None).unwrap();
    assert!(s.describe().contains("auto"));
    // one stage at a time: on a step, the other stage and the amplifier are not touched
    let before = log_of(&log);
    let count = |l: &[Req], r: u8| find(l, r).len();
    s.set_gain_stage("hackrf.lna", 21.0).unwrap();
    let l = log_of(&log);
    assert_eq!(find(&l, req::SET_LNA_GAIN).last().unwrap().index, 24);
    assert_eq!(
        count(&l, req::SET_VGA_GAIN),
        count(&before, req::SET_VGA_GAIN)
    );
    s.set_gain_stage("hackrf.vga", 30.0).unwrap();
    let l = log_of(&log);
    assert_eq!(find(&l, req::SET_VGA_GAIN).last().unwrap().index, 30);
    assert_eq!(count(&l, req::AMP_ENABLE), count(&before, req::AMP_ENABLE));
    let st = s.gain_stages();
    assert_eq!((st[0].key.as_str(), st[0].value), ("hackrf.lna", 24.0));
    assert_eq!((st[1].key.as_str(), st[1].value), ("hackrf.vga", 30.0));
    assert!(!s.describe().contains("auto"));
    assert!(s.set_gain_stage("hackrf.amp", 1.0).is_err());
    drop(s);
    let l = log_of(&log);
    let modes = find(&l, req::SET_TRANSCEIVER_MODE);
    assert_eq!(modes.last().unwrap().value, MODE_OFF);
    assert_eq!(find(&l, req::ANTENNA_ENABLE).last().unwrap().value, 0);
}

#[test]
fn rad1o_has_no_antenna_power_and_refused_gain_is_an_error() {
    let (dev, log) = fake(3);
    let (_tx, rx) = mpsc::channel();
    let cfg = RxConfig::from_args(&Args::parse("bias=on,gain=30"), 2e6).unwrap();
    let mut s = HackRfSource::start(dev, Box::new(ChanStream(rx)), "HackRF x".into(), cfg).unwrap();
    assert!(find(&log_of(&log), req::ANTENNA_ENABLE).is_empty());
    assert!(matches!(s.set_bias_tee(true), Err(Error::Unsupported(_))));
    drop(s);
    let (mut dev, _log) = fake(2);
    dev.refuse_gain = true;
    let (_tx, rx) = mpsc::channel();
    let cfg = RxConfig::from_args(&Args::parse("gain=30"), 2e6).unwrap();
    assert!(HackRfSource::start(dev, Box::new(ChanStream(rx)), "HackRF".into(), cfg).is_err());
}

#[test]
fn unplug_is_a_device_error() {
    let (dev, _log) = fake(2);
    let (tx, rx) = mpsc::channel::<Vec<u8>>();
    let cfg = RxConfig::from_args(&Args::parse("gain=30"), 2e6).unwrap();
    let mut s = HackRfSource::start(dev, Box::new(ChanStream(rx)), "HackRF".into(), cfg).unwrap();
    drop(tx);
    let mut buf = vec![Complex32::default(); 16];
    let until = Instant::now() + Duration::from_secs(5);
    loop {
        match s.read(&mut buf) {
            Err(Error::Device(m)) => {
                assert!(m.contains("unplugged"));
                break;
            }
            _ if Instant::now() > until => panic!("no error"),
            _ => std::thread::sleep(Duration::from_millis(5)),
        }
    }
}

#[test]
fn transmit_through_sink() {
    let (dev, log) = fake(2);
    let got = Arc::new(Mutex::new(Vec::new()));
    let out = VecSink {
        got: got.clone(),
        cap: 10,
    };
    let cfg = TxConfig::from_args(&Args::parse("txvga=30,amp=on,freq=433.92M"), 2e6).unwrap();
    let mut s = HackRfSink::start(dev, Box::new(out), "HackRF (TX)".into(), cfg).unwrap();
    let l = log_of(&log);
    assert_eq!(find(&l, req::SET_TXVGA_GAIN)[0].index, 30);
    assert_eq!(find(&l, req::AMP_ENABLE)[0].value, 1);
    assert_eq!(find(&l, req::SET_TRANSCEIVER_MODE)[0].value, MODE_TX);
    assert_eq!(s.center_frequency(), 433.92e6);
    // the fake takes 10 bytes: 5 samples, then nothing
    let x = vec![Complex32::new(0.5, -0.5); 8];
    assert_eq!(s.write(&x).unwrap(), 5);
    assert_eq!(s.write(&x).unwrap(), 0);
    assert_eq!(lock(&got).len(), 10);
    assert_eq!(lock(&got)[..2], [64, 192]);
    s.set_gain(40.0).unwrap();
    s.finish().unwrap();
    assert!(s.write(&x).is_err());
    let l = log_of(&log);
    assert_eq!(
        find(&l, req::SET_TRANSCEIVER_MODE).last().unwrap().value,
        MODE_OFF
    );
    assert_eq!(find(&l, req::AMP_ENABLE).last().unwrap().value, 0);
}
