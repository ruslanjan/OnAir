// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// FengYun-4 LRIT (FY-4A: DVB-S2 QPSK 2/5 at 90 ksym/s; FY-4B: QPSK 8/9 at 120 ksym/s) and FY-4A
// HRIT-II/III (QPSK 5/6 at 1 Msym/s): port of the FY-4 parts of core/src/fygeo (fygeo_proto.cpp,
// fygeo_rx.cpp, fygeo_gen.cpp; the layouts follow SatDump, GPL-3.0, see THIRD_PARTY.md).

use super::*;

impl Receiver for Fy4Receiver {
    fn mode(&self) -> ModeId {
        self.link.id()
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for chunk in iq.chunks(16384) {
            self.dem.process(chunk, &mut self.chain);
            self.files();
            self.n_in += chunk.len() as u64;
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + (0.5 * self.rate) as u64;
                self.publish(out, false);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let st = self.dem.status();
        let mut text = format!(
            "{}: {} {}, {} LDPC frames ({} bad), {} CADUs, {} products, carrier {:+.0} Hz",
            self.link.name(),
            st.state,
            st.modcod,
            st.frames_ok,
            st.frames_bad,
            self.chain.ts.cadus,
            self.products.len(),
            st.carrier_hz
        );
        let h = self.hint();
        if !h.is_empty() {
            text.push_str("; ");
            text.push_str(h);
        }
        RxStatus {
            locked: st.locked && self.chain.ts.cadus > 0,
            level_db: 0.0,
            snr_db: st.snr_db,
            text,
            decodes: self.chain.asmb.files_done,
        }
    }
    fn reset(&mut self) {
        self.setup_demod();
        self.chain.asmb.reset();
        self.chain.ts = TsCadus::default();
    }
    fn params(&self) -> Vec<Param> {
        let mut v = Vec::new();
        if self.link != Link::Fy4aHrit {
            v.push(Param::choice(
                "satellite",
                "Satellite",
                if self.link == Link::Fy4bLrit {
                    "FY-4B"
                } else {
                    "FY-4A"
                },
                &["FY-4A", "FY-4B"],
            ));
        }
        v.push(Param::float(
            "symbol_rate",
            "Symbol rate override (Hz, 0 = the link's)",
            self.sym_override.unwrap_or(0.0),
            0.0,
            5e6,
        ));
        v.push(Param::bool("clear", "Clear products", false));
        v
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "satellite" if self.link != Link::Fy4aHrit => {
                let l = match value {
                    "FY-4A" => Link::Fy4aLrit,
                    "FY-4B" => Link::Fy4bLrit,
                    _ => return Err(Error::Format(format!("\"{value}\": FY-4A or FY-4B"))),
                };
                if l != self.link {
                    self.link = l;
                    self.reset();
                }
                Ok(())
            }
            "symbol_rate" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !v.is_finite() || !(0.0..=5e6).contains(&v) {
                    return Err(Error::Format(format!("\"{value}\": not in 0 ..= 5e6")));
                }
                self.sym_override = (v > 1000.0).then_some(v);
                self.reset();
                Ok(())
            }
            "clear" => {
                if crate::parse_bool(value)? {
                    self.products.clear();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

/// The 12 bit test picture of channel `ch` (TEST_W x TEST_H * TEST_SEGS).
pub fn test_picture(ch: usize) -> Vec<u16> {
    let (w, h) = (TEST_W, TEST_H * TEST_SEGS);
    let mut p = vec![0u16; w * h];
    for y in 0..h {
        for x in 0..w {
            let dx = (x as f64 - w as f64 / 2.0) / (h as f64 / 2.0 - 1.0);
            let dy = (y as f64 - h as f64 / 2.0) / (h as f64 / 2.0 - 1.0);
            let r = (dx * dx + dy * dy).sqrt();
            let mut v = if r > 1.0 {
                0.03
            } else {
                0.2 + 0.6
                    * (1.0 - r * r).sqrt()
                    * (1.0 + 0.15 * (x as f64 * 0.3 + ch as f64).sin() * (y as f64 * 0.2).cos())
            };
            if ch > 2 && y > 40 && y < 56 && x > 30 && x < 70 {
                v = 0.98;
            }
            let noise = ((x * 7 + y * 13 + ch * 31) % 5) as i32 - 2;
            p[y * w + x] = ((v * 4095.0) as i32 + noise).clamp(0, 4095) as u16;
        }
    }
    p
}

pub fn test_image_headers(round: usize, ch: usize, seg: usize, sat: &str) -> Fy4Headers {
    let minute = round % 60;
    let tag = format!("FY4{}-", sat.chars().nth(4).unwrap_or('A'));
    Fy4Headers {
        file_type: 0,
        has_image: true,
        sat_name: sat.into(),
        inst_name: "AGRI".into(),
        bpp: 12,
        columns: TEST_W as i32,
        lines: TEST_H as i32,
        compression: 2,
        channel: ch as i32,
        total_seg: TEST_SEGS as i32,
        seg_no: seg as i32 + 1,
        seg_pos: seg as i32 + 1,
        seg_line: (seg * TEST_H) as i32,
        algo: 1,
        lossless: 1,
        has_nav: true,
        projection: "GEOS(104.7)".into(),
        cfac: 40932548.0,
        lfac: 40932548.0,
        coff: 1374.5,
        loff: 1374.5,
        annotation: format!(
            "{tag}_AGRI--_N_DISK_1047E_L1-_FDI-_C{ch:03}_NOM_2026110112{minute:02}00_2026110112{minute:02}17_4000M_V0001.HDF"
        ),
        has_time: true,
        days: 25141,
        ms_of_day: 43_200_000 + minute as u32 * 60_000,
        ..Default::default()
    }
}

/// The test files of one round: channels 2 and 12 in two JPEG 2000 segments each, and a text.
pub fn test_files(round: usize, sat: &str) -> Vec<Fy4TestFile> {
    static CACHE: std::sync::OnceLock<Vec<Vec<u8>>> = std::sync::OnceLock::new();
    let cache = CACHE.get_or_init(|| {
        let mut v = Vec::new();
        for ch in [2usize, 12] {
            let pic = test_picture(ch);
            for s in 0..TEST_SEGS {
                v.push(crate::j2k::encode_lossless(
                    &pic[s * TEST_W * TEST_H..(s + 1) * TEST_W * TEST_H],
                    TEST_W,
                    TEST_H,
                    12,
                    2,
                ));
            }
        }
        v
    });
    let mut v = Vec::new();
    for (ci, ch) in [2usize, 12].into_iter().enumerate() {
        for s in 0..TEST_SEGS {
            let mut h = test_image_headers(round, ch, s, sat);
            // a few bytes of other data in front of the code stream, as the real files have
            let mut body = vec![0u8; 6];
            body.extend_from_slice(&cache[ci * TEST_SEGS + s]);
            h.data_bits = body.len() as u64 * 8;
            let mut file = build_headers(&h);
            file.extend_from_slice(&body);
            v.push(Fy4TestFile {
                vcid: 1,
                apid: 0x101 + ch as u16,
                h,
                chunks: body.chunks(900).map(|c| c.to_vec()).collect(),
                file,
            });
        }
    }
    let t = TEST_TEXT.as_bytes();
    let h = Fy4Headers {
        file_type: 2,
        annotation: "FY4_MESSAGE.TXT".into(),
        has_time: true,
        days: 25141,
        ms_of_day: 43_200_000,
        data_bits: t.len() as u64 * 8,
        ..Default::default()
    };
    let mut file = build_headers(&h);
    file.extend_from_slice(t);
    v.push(Fy4TestFile {
        vcid: 2,
        apid: 0x200,
        h,
        chunks: vec![t.to_vec()],
        file,
    });
    v
}

pub fn file_out(f: &Fy4TestFile, counter: u16) -> FileOut {
    let mut first = counter.to_be_bytes().to_vec();
    first.extend_from_slice(&(f.file.len() as u64 * 8).to_be_bytes());
    first.extend_from_slice(&build_headers(&f.h));
    let mut chunks = vec![first];
    chunks.extend(f.chunks.iter().cloned());
    FileOut {
        apid: f.apid,
        chunks,
    }
}

impl TsSource {
    pub(super) fn add_round(&mut self) {
        for f in test_files(self.round, self.sat) {
            let fo = file_out(&f, self.counter);
            self.counter = self.counter.wrapping_add(1);
            self.mux.add_file(f.vcid, &fo);
        }
        self.round += 1;
    }
    pub(super) fn next_cadu(&mut self) {
        let v = match self.mux.next() {
            Some(v) => v,
            None if self.fill_left > 0 => {
                self.fill_left -= 1;
                self.mux.fill()
            }
            None => {
                self.add_round();
                self.fill_left = self.fill;
                self.mux.next().unwrap_or_else(|| self.mux.fill())
            }
        };
        let mut cadu = ASM.to_be_bytes().to_vec();
        cadu.extend_from_slice(&v);
        self.q.clear();
        self.qpos = 0;
        cadu_to_ts(&cadu, PID, &mut self.cc, &mut self.q);
    }
    pub(super) fn packet(&mut self) -> [u8; 188] {
        if self.qpos >= self.q.len() {
            self.next_cadu();
        }
        let mut p = [0u8; 188];
        p.copy_from_slice(&self.q[self.qpos..self.qpos + 188]);
        self.qpos += 188;
        p
    }
}

impl Fy4Gen {
    pub fn new(
        link: Link,
        rate: f64,
        snr_db: f64,
        cfo_hz: f64,
        ppm: f64,
        seed: u64,
        fill: usize,
    ) -> Self {
        let mut src = TsSource {
            mux: Mux::new(SCID, ZONE),
            sat: if link == Link::Fy4bLrit {
                "FY-4B"
            } else {
                "FY-4A"
            },
            counter: 0,
            round: 0,
            fill,
            fill_left: fill,
            cc: 0,
            q: Vec::new(),
            qpos: 0,
        };
        src.add_round();
        let mut tx = S2Tx::new(
            S2TxConfig {
                step: Step {
                    modulation: 0,
                    rate: link.code_rate(),
                    short: false,
                    pilots: false,
                },
                roll_off: 0.25,
                ..Default::default()
            },
            Some(Box::new(move || src.packet())),
            None,
        );
        let sig = Signal::new(
            SignalConfig {
                sample_rate: rate,
                symbol_rate: link.symbol_rate(),
                roll_off: 0.25,
                esn0_db: if snr_db >= 99.0 { 200.0 } else { snr_db },
                cfo_hz,
                clock_ppm: ppm,
                seed,
                ..Default::default()
            },
            Box::new(move |s| tx.generate(s)),
        );
        Fy4Gen { id: link.id(), sig }
    }
}

impl Generator for Fy4Gen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}

pub fn lrit_gen() -> Box<dyn Generator> {
    Box::new(Fy4Gen::new(
        Link::Fy4aLrit,
        LRIT_RATE,
        10.0,
        0.0,
        0.0,
        1,
        40,
    ))
}

pub fn hrit_gen() -> Box<dyn Generator> {
    Box::new(Fy4Gen::new(
        Link::Fy4aHrit,
        HRIT_RATE,
        12.0,
        0.0,
        0.0,
        1,
        40,
    ))
}
