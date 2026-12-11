// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;
use crate::feed::lock;
use crate::usb::fake::{ChanStream, Log, Req, log_of};
use std::sync::mpsc;
use std::time::Instant;

struct FakeBridge(Log);

impl Control for FakeBridge {
    fn vendor_in(
        &mut self,
        _: u8,
        _: u16,
        _: u16,
        _: usize,
    ) -> std::result::Result<Vec<u8>, String> {
        Err("no reads".into())
    }
    fn vendor_out(
        &mut self,
        request: u8,
        value: u16,
        index: u16,
        data: &[u8],
    ) -> std::result::Result<(), String> {
        lock(&self.0).push(Req {
            dir_in: false,
            request,
            value,
            index,
            data: data.to_vec(),
        });
        Ok(())
    }
}

fn regs(l: &[Req]) -> Vec<Write> {
    l.iter()
        .filter(|r| r.request == REQ_WRITE_REG)
        .map(|r| {
            w(
                (r.value & 0xff) as u8,
                u32::from(r.index) << 8 | u32::from(r.value >> 8),
            )
        })
        .collect()
}

#[test]
fn register_maths() {
    assert_eq!(write_setup(w(9, 0x123456)), (0x5609, 0x1234));
    assert_eq!(format_for(2e6, "auto"), Format::S14);
    assert_eq!(format_for(7e6, "14"), Format::S12);
    assert_eq!(format_for(7e6, "8"), Format::S8);
    assert_eq!(format_for(20e6, "auto"), Format::S8);
    let r = rate_regs(2e6, Format::S14);
    assert!((r.rate_hz - 2e6).abs() < 1.0, "{}", r.rate_hz);
    assert_eq!(r.reg3 & 0xf000, 0x1000);
    assert_eq!((r.reg3 >> 2) & 7, 4); // div 10: 2 MHz x 10 x 12 = 240 MHz
    assert_eq!(filter_for(2e6, 0), 1_536_000);
    assert_eq!(filter_for(10e6, 0), 8_000_000);
    assert_eq!(filter_for(2e6, 600_000), 600_000);
    // exact frequencies on a 1 kHz grid
    for f in [100e6, 145.5e6, 433.92e6, 7.1e6, 1296.001e6] {
        let t = tune_regs(f, 1_536_000, Flavour::Rsp1);
        assert!((t.tuned_hz - f).abs() < 1.0, "{f} -> {}", t.tuned_hz);
    }
    assert_eq!(tune_regs(7.1e6, 0, Flavour::Rsp1).band, Band::Am);
    assert_eq!(tune_regs(7.1e6, 0, Flavour::Rsp1).writes[0], w(8, 0xf580));
    assert_eq!(tune_regs(110e6, 0, Flavour::Generic).band, Band::B3);
    assert_eq!(tune_regs(110e6, 0, Flavour::Rsp1).band, Band::Vhf);
    assert_eq!(
        gain_for(40.0, "auto", "auto"),
        Gain {
            lna: false,
            mixer: true,
            if_db: 21
        }
    );
    assert_eq!(
        gain_for(102.0, "auto", "auto"),
        Gain {
            lna: true,
            mixer: true,
            if_db: 59
        }
    );
    assert_eq!(
        gain_for(30.0, "on", "auto"),
        Gain {
            lna: true,
            mixer: false,
            if_db: 6
        }
    );
    assert_eq!(
        gain_regs(
            Gain {
                lna: false,
                mixer: false,
                if_db: 59
            },
            Band::Vhf
        )[0]
        .value,
        1 | 1 << 13 | 1 << 12 | 2 << 14
    );
}

fn block(ctr: u32, f: Format, val: u8) -> Vec<u8> {
    let mut b = vec![0u8; BLOCK];
    b[..4].copy_from_slice(&ctr.to_le_bytes());
    b[16..].iter_mut().for_each(|x| *x = val);
    if f == Format::S14 {
        // first pair: I = 0x1000 << 2, Q = -(0x1000 << 2)
        let i = 0x1000u16 << 2;
        let q = (-(0x4000i16)) as u16;
        b[16..20].copy_from_slice(&[
            (i >> 2) as u8,
            (i >> 10) as u8,
            (q >> 2) as u8,
            (q >> 10) as u8,
        ]);
    }
    b
}

#[test]
fn unpacking() {
    let mut u = Unpacker::new(Format::S14);
    let mut out = Vec::new();
    let b = block(0, Format::S14, 0);
    u.feed(&b[..500], &mut out);
    assert!(out.is_empty());
    u.feed(&b[500..], &mut out);
    assert_eq!(out.len(), 252);
    assert_eq!(out[0], Complex32::new(0.5, -0.5));
    // a gap of one block is lost
    u.feed(&block(504, Format::S14, 0), &mut out);
    assert_eq!(u.lost, 252);
    for (f, n) in [(Format::S12, 336), (Format::S10, 384), (Format::S8, 504)] {
        let mut out = Vec::new();
        unpack_block(f, &block(0, f, 0xff), &mut out);
        assert_eq!(out.len(), n);
    }
    let mut out = Vec::new();
    unpack_block(Format::S8, &block(0, Format::S8, 0x40), &mut out);
    assert_eq!(out[3], Complex32::new(0.5, 0.5));
}

#[test]
fn fake_bridge_start_retune_stop() {
    let log: Log = Default::default();
    let (tx, rx) = mpsc::channel();
    let cfg = Config::from_args(
        &Args::parse("rate=2M,freq=145M,gain=50"),
        2e6,
        Flavour::Rsp1,
    )
    .unwrap();
    let mut src = MiricsSource::start(
        Box::new(FakeBridge(log.clone())),
        Box::new(ChanStream(rx)),
        "SDRplay RSP1".into(),
        cfg,
    )
    .unwrap();
    assert!((src.sample_rate() - 2e6).abs() < 1.0);
    let l = log_of(&log);
    assert_eq!(l.last().unwrap().request, REQ_START);
    let r = regs(&l);
    assert_eq!(r[0], ADC_STOP);
    assert_eq!(&r[1..6], &INIT_REGS);
    assert_eq!(r[6], w(7, 0x94));
    assert_eq!(
        &r[9..15],
        &tune_regs(145e6, 1_536_000, Flavour::Rsp1).writes[..]
    );
    assert_eq!(
        &r[15..],
        &gain_regs(gain_for(50.0, "auto", "auto"), Band::Vhf)
    );
    // samples
    let mut all = block(0, Format::S14, 0);
    all.extend(block(252, Format::S14, 0));
    tx.send(all[..1500].to_vec()).unwrap();
    tx.send(all[1500..].to_vec()).unwrap();
    let mut got = Vec::new();
    let t = Instant::now();
    while got.len() < 504 && t.elapsed() < Duration::from_secs(5) {
        let mut b = [Complex32::default(); 1024];
        let n = src.read(&mut b).unwrap();
        got.extend_from_slice(&b[..n]);
        std::thread::sleep(Duration::from_millis(5));
    }
    assert_eq!(got.len(), 504);
    assert_eq!(got[252], Complex32::new(0.5, -0.5));
    // retune to HF: AM band words, the gain follows
    lock(&log).clear();
    src.set_center_frequency(7.1e6).unwrap();
    let r = regs(&log_of(&log));
    assert_eq!(r.len(), 8);
    assert_eq!(r[0], w(8, 0xf580));
    assert!(src.set_center_frequency(5e9).is_err());
    // one stage at a time (50 dB is LNA 24 + mixer 19 + IF 7): the others keep their values
    let values = |s: &MiricsSource| s.gain_stages().iter().map(|g| g.value).collect::<Vec<_>>();
    assert_eq!(values(&src), [24.0, 19.0, 7.0]);
    lock(&log).clear();
    src.set_gain_stage("mirics.lna", 0.0).unwrap();
    src.set_gain_stage("mirics.if", 35.4).unwrap();
    assert_eq!(values(&src), [0.0, 19.0, 35.0]);
    let want = Gain { lna: false, mixer: true, if_db: 35 };
    assert_eq!(regs(&log_of(&log))[14..], gain_regs(want, Band::Am));
    assert!(src.set_gain_stage("mirics.vga", 1.0).is_err());
    // the overall gain rules all stages again
    src.set_gain(Some(50.0)).unwrap();
    assert_eq!(values(&src), [24.0, 19.0, 7.0]);
    // unplugged: the read reports it
    drop(tx);
    let t = Instant::now();
    let mut b = [Complex32::default(); 16];
    while src.read(&mut b).is_ok() && t.elapsed() < Duration::from_secs(5) {
        std::thread::sleep(Duration::from_millis(5));
    }
    assert!(src.read(&mut b).is_err());
    lock(&log).clear();
    drop(src);
    let l = log_of(&log);
    assert_eq!(l[0].request, REQ_STOP);
    assert_eq!(regs(&l), [ADC_STOP]);
}

#[test]
fn other_sdrplay_models_are_named() {
    assert_eq!(device::unsupported_name(0x1df7, 0x2500), None);
    assert_eq!(device::unsupported_name(0x1df7, 0x3000), Some("SDRplay RSP1A"));
    assert_eq!(device::unsupported_name(0x1df7, 0x3030), Some("SDRplay RSPdx"));
    assert!(device::unsupported_name(0x1df7, 0x9999).is_some());
    assert_eq!(device::unsupported_name(0x1d50, 0x3000), None);
    let t = unsupported_note("SDRplay RSP1A");
    assert!(t.contains("RSP1A") && t.contains("1df7:2500") && t.contains("sdrpp"), "{t}");
}
