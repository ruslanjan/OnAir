// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::proto::Kind;
use super::rx::{GoesReceiver, RATE};
use super::signal::*;
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

fn run(g: &mut GoesGen, sec: f64, block: usize) -> (GoesReceiver, RxOutput) {
    let mut rx = GoesReceiver::new(RATE);
    let mut out = RxOutput::default();
    let mut buf = vec![Complex32::new(0.0, 0.0); block];
    let mut left = (sec * RATE) as usize;
    while left > 0 {
        let n = left.min(block);
        g.fill(&mut buf[..n]);
        rx.process(&buf[..n], &mut out);
        left -= n;
    }
    rx.flush(&mut out);
    (rx, out)
}

fn make_gen(snr: f64, cfo: f64, ppm: f64) -> GoesGen {
    let mut g = GoesGen::new(RATE, snr, cfo, ppm, 3);
    g.set_fill_frames(30);
    g
}

fn check_products(rx: &GoesReceiver, out: &RxOutput) {
    let a = rx.assembler();
    let fd = a
        .products()
        .find(|p| p.kind == Kind::FullDisk && p.complete)
        .expect("full disk");
    assert_eq!((fd.w, fd.h), (FD_W, FD_H));
    assert_eq!(fd.pix, test_full_disk(), "full disk pixels");
    assert!(!fd.errors);
    let meso = a
        .products()
        .find(|p| p.kind == Kind::Meso && p.complete)
        .expect("meso");
    assert_eq!(meso.pix, test_meso());
    let admin = a.products().find(|p| p.kind == Kind::Admin).expect("admin");
    assert_eq!(admin.text, ADMIN_TEXT);
    let emwin = a.products().find(|p| p.kind == Kind::Emwin).expect("emwin");
    assert_eq!(emwin.text, EMWIN_TEXT);
    assert_eq!(emwin.inner_name, "ZFPOUNOK.TXT");
    assert!(
        out.images
            .iter()
            .any(|i| i.title.contains("himawari9") && i.width == 64 && i.height == 48),
        "relayed JPEG"
    );
    assert!(
        out.decodes
            .iter()
            .any(|d| d.summary.starts_with("Full disk"))
    );
    assert!(out.text.iter().any(|t| t.text.contains("ZONE FORECAST")));
}

#[test]
fn files_through_noise_and_offsets() {
    let mut g = make_gen(2.0, 40_000.0, 40.0);
    let (rx, out) = run(&mut g, 2.0, 8192);
    assert!(rx.ok > 20, "{}", rx.status().text);
    check_products(&rx, &out);
    // one decode a product
    let done = rx.assembler().products().filter(|p| p.complete).count();
    assert_eq!(out.decodes.len(), done);
}

#[test]
fn nrzm_plain_g2_and_conventional_rs() {
    let mut g = make_gen(6.0, -25_000.0, -20.0);
    g.nrzm = true;
    g.invert_g2 = false;
    g.dual = false;
    let (rx, out) = run(&mut g, 2.0, 8192);
    check_products(&rx, &out);
}

#[test]
fn block_sizes_agree() {
    let r: Vec<(u64, usize)> = [1usize, 37, 4096]
        .iter()
        .map(|&b| {
            let (rx, out) = run(&mut make_gen(8.0, 1000.0, 0.0), 1.0, b);
            (rx.ok, out.decodes.len())
        })
        .collect();
    assert!(r[0].0 > 0);
    assert!(r.iter().all(|x| *x == r[0]), "{r:?}");
}

#[test]
fn junk_does_not_panic() {
    let mut rx = GoesReceiver::new(RATE);
    let mut out = RxOutput::default();
    let mut r = Rng::new(4);
    let mut v: Vec<Complex32> = (0..600_000).map(|_| r.cgauss(1.0)).collect();
    v[7] = Complex32::new(f32::NAN, 0.0);
    v[8] = Complex32::new(f32::INFINITY, 1.0);
    rx.process(&v, &mut out);
    rx.process(&[], &mut out);
    assert!(out.decodes.is_empty());
    rx.set_param("clear", "true").unwrap();
    rx.reset();
    let _ = rx.status();
}

#[test]
fn mux_to_assembler() {
    use super::proto::*;
    let files = test_files();
    let mut mux = Mux::new(0x7E);
    let mut a = Assembler::new();
    for round in 0..2u16 {
        for (i, f) in files.iter().enumerate() {
            mux.add_file(f.vcid, &file_out(f, round * 10 + i as u16));
        }
        while let Some(v) = mux.next() {
            a.push(&v);
        }
        for _ in 0..3 {
            let v = mux.fill();
            a.push(&v);
        }
    }
    assert_eq!(a.files_done, 12);
}
