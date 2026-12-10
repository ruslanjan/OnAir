// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GK-2A (GEO-KOMPSAT-2A, KMA, 128.2 E) LRIT and HRIT: port of core/src/gk2a (receiver, test signal) on
//! the xRIT chain of core/src/goes in its GK-2A dialect.
//!
//! LRIT: BPSK 128 ksym/s on 1692.14 MHz. HRIT: QPSK 3 Msym/s on 1695.4 MHz. Both: K = 7 rate 1/2
//! Viterbi, Reed-Solomon (255,223) x 4, CCSDS frames, xRIT files. Pictures are JPEG 2000 segments,
//! put together per channel. KMA encrypts the picture data fields with DES: the user imports a KMA key
//! file through the `key_file` setting (a path, or the key lines themselves); none are built in. Without
//! the key the segments wait (at most 96) and are decoded when a key file with their key arrives.
//!
//! The test signal (as in the C++): two 128 x 96 full-disk pictures (IR105 and VI006, 10 bit) in four
//! JPEG 2000 segments each, and two text files. The `encrypt` generator option encrypts VI006 with the
//! C++ app's own test key (`OnAirGK2`, key number 1); it is a test key only, not a KMA key.

use crate::xrit::proto::{Dialect, FileOut, Headers, build_headers, make_file, parse_key_file};
use crate::xrit::rx::XritReceiver;
use crate::xrit::signal::{TestFile, XritGen};
use rusty_air_sdr_core::{
    Complex32, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};

pub const LRIT_ID: ModeId = ModeId("gk_2a_lrit");
pub const HRIT_ID: ModeId = ModeId("gk_2a_hrit");
pub const LRIT_SYM: f64 = 128e3;
pub const HRIT_SYM: f64 = 3e6;
pub const LRIT_RATE: f64 = 1_024_000.0;
pub const HRIT_RATE: f64 = 8_000_000.0;
pub const TEST_SEGMENTS: usize = 4;
const SCID: u32 = 0x68;

/// The C++ app's test key (gk2a_gen.cpp): used only by the test signal, never by the receiver itself.
pub const TEST_KEY: [u8; 8] = *b"OnAirGK2";

/// The test key as a key file line (key number 1).
pub fn test_key_line() -> String {
    let hex: String = TEST_KEY.iter().map(|b| format!("{b:02X}")).collect();
    format!("0001: {hex}\n")
}

/// The test picture of channel 0 (infrared) or 1 (visible): 128 x 96, 10 bit.
pub fn test_picture(ch: usize) -> (Vec<u16>, usize, usize) {
    let (w, h) = (128usize, 96usize);
    let mut p = vec![0u16; w * h];
    for y in 0..h {
        for x in 0..w {
            let dx = (x as f64 - w as f64 / 2.0) / (h as f64 / 2.0 - 2.0);
            let dy = (y as f64 - h as f64 / 2.0) / (h as f64 / 2.0 - 2.0);
            let r = (dx * dx + dy * dy).sqrt();
            let (xf, yf) = (x as f64, y as f64);
            let cloud = 0.5
                + 0.5 * (xf * 0.21 + (yf * 0.13).sin() * 2.0).sin() * (yf * 0.17 - xf * 0.05).cos();
            let mut v = if r > 1.0 {
                12.0
            } else if ch == 0 {
                220.0 + 520.0 * cloud * (1.0 - 0.4 * r) + 90.0 * (1.0 - r * r).sqrt()
            } else {
                140.0 + 420.0 * cloud * (1.0 - r * r).sqrt() + 120.0 * (1.0 - r * r).sqrt()
            };
            if ch == 0 && (dx - 0.35).abs() < 0.06 && (dy + 0.2).abs() < 0.25 {
                v = 1000.0;
            }
            p[y * w + x] = v.clamp(0.0, 1023.0) as u16;
        }
    }
    (p, w, h)
}

/// The test files; `encrypt_visible`: VI006 encrypted with the test key.
pub fn test_files(encrypt_visible: bool) -> Vec<TestFile> {
    let mut v = Vec::new();
    const CHAN: [usize; 2] = [12, 2]; // IR105, VI006
    for (c, &chan) in CHAN.iter().enumerate() {
        let (pic, w, h) = test_picture(c);
        let seg_lines = h / TEST_SEGMENTS;
        for s in 0..TEST_SEGMENTS {
            let cs = crate::j2k::encode_lossless(
                &pic[s * seg_lines * w..(s + 1) * seg_lines * w],
                w,
                seg_lines,
                10,
                3,
            );
            let mut hd = Headers {
                file_type: 0,
                annotation: format!(
                    "IMG_FD_143_{}_20261101_030000_{:02}.lrit",
                    crate::xrit::proto::GK2A_CHANNELS[chan],
                    s + 1
                ),
                has_time: true,
                days: 25141,
                ms_of_day: 10_800_000,
                has_image: true,
                bpp: 10,
                columns: w as i32,
                lines: seg_lines as i32,
                compression: 1,
                has_nav: true,
                projection: "GEOS(128.2)".into(),
                cfac: 4,
                lfac: 4,
                coff: w as i32 / 2,
                loff: (h / 2) as i32 - (s * seg_lines) as i32,
                has_seg: true,
                seg_seq: s as i32 + 1,
                max_seg: TEST_SEGMENTS as i32,
                start_line: (s * seg_lines) as i32,
                ..Default::default()
            };
            let mut data = cs;
            if c == 1 && encrypt_visible {
                hd.key_no = 1;
                // 64 bit alignment of DES, counted in the data field length
                while !data.len().is_multiple_of(8) {
                    data.push(0);
                }
                crate::des::Des::new(&TEST_KEY).ecb(&mut data, false);
            }
            hd.data_bits = data.len() as u64 * 8;
            let chunks = data.chunks(60_000).map(|c| c.to_vec()).collect();
            let file = make_file(&hd, &data, Dialect::Gk2a);
            v.push(TestFile {
                vcid: 0,
                apid: chan as u16,
                h: hd,
                chunks,
                file,
                dialect: Dialect::Gk2a,
            });
        }
    }
    let text = |vc: usize, apid: u16, name: &str, body: &str| {
        let d = body.as_bytes().to_vec();
        let hd = Headers {
            file_type: 2,
            annotation: name.into(),
            has_time: true,
            days: 25141,
            ms_of_day: 10_800_000,
            data_bits: d.len() as u64 * 8,
            ..Default::default()
        };
        TestFile {
            vcid: vc,
            apid,
            file: make_file(&hd, &d, Dialect::Gk2a),
            h: hd,
            chunks: vec![d],
            dialect: Dialect::Gk2a,
        }
    };
    v.push(text(
        4,
        128,
        "ADD_ANT_143_20261101_030000_01.lrit",
        "RustyAirSDR GK-2A LRIT test signal\r\nOBSERVATION SCHEDULE (synthetic)\r\nFD every 10 min, nothing is transmitted.\r\n",
    ));
    v.push(text(
        5,
        160,
        "ADD_SEA_007_20261101_030000_01.lrit",
        "RustyAirSDR GK-2A additional data test file\r\nSEA STATE: SYNTHETIC\r\n",
    ));
    v
}

/// The packets of a test file (transport header and headers first).
pub fn file_out(f: &TestFile, counter: u16) -> FileOut {
    let mut first = counter.to_be_bytes().to_vec();
    first.extend_from_slice(&(f.file.len() as u64 * 8).to_be_bytes());
    first.extend_from_slice(&build_headers(&f.h, f.dialect));
    let mut chunks = vec![first];
    chunks.extend(f.chunks.iter().cloned());
    FileOut {
        apid: f.apid,
        chunks,
    }
}

/// The GK-2A test signal of `link` (0 LRIT, 1 HRIT).
#[allow(clippy::too_many_arguments)]
pub fn generator(
    link: u8,
    rate: f64,
    encrypt: bool,
    snr_db: f64,
    cfo_hz: f64,
    ppm: f64,
    seed: u64,
) -> XritGen {
    let (id, sym, qpsk) = if link == 1 {
        (HRIT_ID, HRIT_SYM, true)
    } else {
        (LRIT_ID, LRIT_SYM, false)
    };
    let mut g = XritGen::with(
        id,
        test_files(encrypt),
        SCID,
        sym,
        qpsk,
        rate,
        snr_db,
        cfo_hz,
        ppm,
        seed,
    );
    g.set_fill_frames(if link == 1 { 3000 } else { 60 });
    g
}

pub fn lrit_gen() -> Box<dyn Generator> {
    Box::new(generator(0, LRIT_RATE, false, 12.0, 0.0, 0.0, 1))
}
pub fn hrit_gen() -> Box<dyn Generator> {
    let mut g = generator(1, HRIT_RATE, false, 12.0, 0.0, 0.0, 1);
    g.set_fill_frames(300);
    Box::new(g)
}

/// The GK-2A receiver: the xRIT chain in the GK-2A dialect, with the key file setting.
pub struct Gk2aReceiver {
    x: XritReceiver,
    key_source: String,
    key_msg: String,
}

impl Gk2aReceiver {
    pub fn new(hrit: bool) -> Self {
        let x = if hrit {
            XritReceiver::new(
                HRIT_ID,
                "GK-2A HRIT",
                HRIT_RATE,
                HRIT_SYM,
                true,
                Dialect::Gk2a,
            )
        } else {
            XritReceiver::new(
                LRIT_ID,
                "GK-2A LRIT",
                LRIT_RATE,
                LRIT_SYM,
                false,
                Dialect::Gk2a,
            )
        };
        Gk2aReceiver {
            x,
            key_source: String::new(),
            key_msg: "no key file".into(),
        }
    }

    pub fn xrit(&self) -> &XritReceiver {
        &self.x
    }

    /// Loads keys from `v`: a path to a key file, or the key lines themselves. The number of keys.
    pub fn load_keys(&mut self, v: &str) -> Result<usize> {
        let v = v.trim();
        if v.is_empty() {
            self.x.asmb.set_keys(&[]);
            self.key_source.clear();
            self.key_msg = "no key file".into();
            return Ok(0);
        }
        let keys = match std::fs::metadata(v) {
            Ok(m) if m.is_file() && m.len() <= 1 << 20 => match std::fs::read(v) {
                Ok(d) => parse_key_file(&d),
                Err(e) => return Err(Error::Format(format!("key file: {e}"))),
            },
            Ok(_) => return Err(Error::Format("key file: not a small file".into())),
            Err(_) => parse_key_file(v.replace(';', "\n").as_bytes()),
        };
        if keys.is_empty() {
            return Err(Error::Format(
                "no keys found (a key file path, or lines like \"0001: 0123456789ABCDEF\")".into(),
            ));
        }
        self.x.asmb.set_keys(&keys);
        self.x.collect();
        self.key_source = v.to_string();
        self.key_msg = format!("{} keys loaded", keys.len());
        Ok(keys.len())
    }

    fn hint(&self) -> &'static str {
        let locked: i32 = self.x.products().map(|p| p.segs_locked).sum();
        if self.x.ok == 0 {
            return "";
        }
        if self.x.asmb.keys_loaded() == 0 && locked > 0 {
            "pictures are DES-encrypted by KMA: import your KMA key file (setting \"KMA key file\") to see them"
        } else if locked > 0 {
            "some pictures use a key that is not in the imported key file"
        } else {
            ""
        }
    }
}

impl Receiver for Gk2aReceiver {
    fn mode(&self) -> ModeId {
        self.x.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        self.x.process(iq, out);
    }
    fn status(&self) -> RxStatus {
        let mut s = self.x.status();
        let locked: i32 = self.x.products().map(|p| p.segs_locked).sum();
        s.text.push_str(&format!(
            ", {}, {} segments waiting for a key",
            self.key_msg, locked
        ));
        let h = self.hint();
        if !h.is_empty() {
            s.text.push_str("; ");
            s.text.push_str(h);
        }
        s
    }
    fn reset(&mut self) {
        self.x.reset();
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::text("key_file", "KMA key file", &self.key_source),
            Param::bool("clear", "Clear products", false),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "key_file" => self.load_keys(value).map(|_| ()),
            "clear" => {
                if crate::parse_bool(value)? {
                    self.x.clear();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::xrit::proto::Kind;

    fn run(g: &mut XritGen, rx: &mut Gk2aReceiver, sec: f64, rate: f64, block: usize) -> RxOutput {
        let mut out = RxOutput::default();
        let mut buf = vec![Complex32::default(); block];
        let mut left = (sec * rate) as usize;
        while left > 0 {
            let n = left.min(block);
            g.generate(&mut buf[..n]);
            rx.process(&buf[..n], &mut out);
            left -= n;
        }
        rx.x.flush(&mut out);
        out
    }

    fn check_pictures(rx: &Gk2aReceiver, want_locked: bool) {
        let pics: Vec<_> = rx.x.products().filter(|p| p.w > 0).collect();
        for c in 0..2 {
            let (pic, w, h) = test_picture(c);
            let chan = if c == 0 { "IR105" } else { "VI006" };
            let p = pics
                .iter()
                .filter(|p| p.name.contains(chan))
                .max_by_key(|p| (p.complete, p.segs_locked, p.segs_done))
                .unwrap_or_else(|| panic!("no {chan} picture"));
            assert_eq!((p.w, p.h), (w, h));
            assert_eq!(p.kind, Kind::FullDisk);
            if c == 1 && want_locked {
                assert_eq!(p.segs_locked, TEST_SEGMENTS as i32);
                assert!(!p.complete);
                continue;
            }
            assert!(p.complete, "{chan} not complete");
            for i in 0..w * h {
                assert_eq!(p.pix[i], (pic[i] >> 2) as u8, "{chan} pixel {i}");
            }
        }
    }

    #[test]
    fn lrit_through_noise_and_offsets() {
        let mut g = generator(0, LRIT_RATE, false, 7.0, 3000.0, 40.0, 3);
        g.set_fill_frames(5);
        let mut rx = Gk2aReceiver::new(false);
        let out = run(&mut g, &mut rx, 9.0, LRIT_RATE, 4096);
        check_pictures(&rx, false);
        assert!(
            out.text
                .iter()
                .any(|t| t.text.contains("OBSERVATION SCHEDULE"))
        );
        assert!(out.decodes.iter().any(|d| d.summary.contains("ADD_SEA")));
        assert!(out.images.iter().any(|i| i.is_valid() && !i.partial));
    }

    #[test]
    fn encrypted_pictures_wait_for_the_key() {
        let mut g = generator(0, LRIT_RATE, true, 15.0, 0.0, 0.0, 5);
        g.set_fill_frames(5);
        let mut rx = Gk2aReceiver::new(false);
        run(&mut g, &mut rx, 9.0, LRIT_RATE, 4096);
        check_pictures(&rx, true);
        assert!(rx.status().text.contains("import your KMA key file"));
        assert!(rx.set_param("key_file", "garbage").is_err());
        // the key file from disk
        let path = std::env::temp_dir().join(format!("fygeo_gk2a_test_{}.txt", std::process::id()));
        std::fs::write(&path, test_key_line()).unwrap();
        rx.set_param("key_file", path.to_str().unwrap()).unwrap();
        let _ = std::fs::remove_file(&path);
        check_pictures(&rx, false);
        // binary layout too
        let mut b = vec![0, 1, 0, 1];
        b.extend_from_slice(&TEST_KEY);
        assert_eq!(parse_key_file(&b), vec![(1, TEST_KEY)]);
    }

    #[test]
    fn hrit_qpsk() {
        let mut g = generator(1, HRIT_RATE, false, 9.0, 20_000.0, -20.0, 7);
        g.set_fill_frames(5);
        let mut rx = Gk2aReceiver::new(true);
        run(&mut g, &mut rx, 0.6, HRIT_RATE, 65536);
        check_pictures(&rx, false);
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for block in [1usize, 37, 4096] {
            let mut g = generator(0, LRIT_RATE, false, 12.0, 0.0, 0.0, 9);
            g.set_fill_frames(5);
            let mut rx = Gk2aReceiver::new(false);
            let out = run(&mut g, &mut rx, 6.0, LRIT_RATE, block);
            let mut s: Vec<String> = out.decodes.iter().map(|d| d.summary.clone()).collect();
            s.sort();
            assert!(s.len() >= 4, "{s:?}");
            res.push(s);
        }
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }
}
