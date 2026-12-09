// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn md5_and_base64_vectors() {
    assert_eq!(md5_base64(b""), "1B2M2Y8AsgTpgAmY7PhCfg==");
    let h = md5(b"The quick brown fox jumps over the lazy dog");
    assert_eq!(h[..4], [0x9e, 0x10, 0x7d, 0x9d]);
    assert_eq!(base64(b"foob"), "Zm9vYg==");
    let long: Vec<u8> = (0..1000u32).map(|i| i as u8).collect();
    assert_eq!(md5(&long).len(), 16);
}

fn sender() -> FluteSender {
    let mut s = FluteSender::new(AlcParams {
        tsi: 5,
        ..Default::default()
    });
    for k in 0..4u64 {
        s.files.push(AlcFile {
            location: format!("file{k}.bin"),
            ty: "application/octet-stream".into(),
            toi: k + 1,
            data: (0..(3000 + 7919 * k as usize))
                .map(|i| (i * 13 + k as usize) as u8)
                .collect(),
            e: if k == 3 { 1000 } else { 0 },
            b: if k == 3 { 9 } else { 0 },
            md5: true,
        });
    }
    s
}

#[test]
fn files_in_any_order_with_losses() {
    let s = sender();
    // the files first, the FDT last; a third of the packets lost in the first cycle; shuffled
    let mut pk = s.cycle(false);
    let mut x = 12345u32;
    let mut rnd = move || {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        x
    };
    for i in (1..pk.len()).rev() {
        let j = rnd() as usize % (i + 1);
        pk.swap(i, j);
    }
    let mut r = FluteReceiver::new(Some(5));
    for p in &pk {
        if rnd() % 3 != 0 {
            r.push(p);
        }
    }
    for p in &s.cycle(true) {
        r.push(p);
    }
    let got = r.take_files();
    assert_eq!(got.len(), 4);
    for f in &s.files {
        assert_eq!(r.file_data(&f.location), Some(&f.data[..]));
    }
    assert!(got.iter().all(|g| g.info.md5 == Some(true)));
    // a third cycle: nothing new
    for p in &s.cycle(true) {
        r.push(p);
    }
    assert!(r.take_files().is_empty());
    // garbage
    for n in [0usize, 1, 7, 8, 30, 2000] {
        let v: Vec<u8> = (0..n).map(|_| rnd() as u8).collect();
        r.push(&v);
        let mut w = v.clone();
        if w.len() > 3 {
            w[0] = 0x10;
            w[2] = 3;
        }
        r.push(&w);
    }
}
