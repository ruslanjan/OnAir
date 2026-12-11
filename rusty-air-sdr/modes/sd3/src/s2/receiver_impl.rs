// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Formats from SatDump's goes_support and gk2a_support plugins (GPL-3.0, Copyright Aang23 and contributors).

use super::*;

impl Receiver for S2Receiver {
    fn mode(&self) -> ModeId {
        self.id
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.dem.process(iq, &mut self.sink);
        self.n_in += iq.len() as u64;
        let cadus = std::mem::take(&mut self.sink.out);
        for c in &cadus {
            self.cadus += 1;
            self.last_good = self.now();
            if let Some((s, v)) = frame_ids(c) {
                self.vcid[v as usize & 63] += 1;
                self.last = Some((s, v));
            }
            if self.profile == Profile::Grb {
                self.grb.push_cadu(c, self.id);
            } else {
                self.uhrit.push_cadu(c);
            }
        }
        for d in std::mem::take(&mut self.grb.events) {
            // a data product is always listed; picture blocks within the budget
            if d.summary.contains("block at") && !self.take_budget() {
                continue;
            }
            out.decodes.push(d);
        }
        for (f, vc, apid) in std::mem::take(&mut self.uhrit.done) {
            let name = xrit_annotation(&f)
                .unwrap_or_else(|| format!("vc{vc}_apid{apid}_{}.lrit", self.uhrit.files));
            let name: String = name
                .chars()
                .map(|c| {
                    if c == '/' || c == '\\' || c == ':' || (c as u32) < 32 {
                        '_'
                    } else {
                        c
                    }
                })
                .collect();
            self.log.push_back(format!("{name} ({} bytes)", f.len()));
            while self.log.len() > 32 {
                self.log.pop_front();
            }
            out.decodes.push(
                Decode::new(self.id, format!("xRIT file {name}, {} bytes", f.len()))
                    .field("file", &name)
                    .field("bytes", f.len())
                    .field("vcid", vc)
                    .field("apid", apid)
                    .field("file_type", f.get(3).copied().unwrap_or(0)),
            );
        }
        let now = self.now();
        if now >= self.next_img {
            self.next_img = now + 1.0;
            self.grb.images(out);
        }
        if now >= self.next_tab && self.cadus > 0 {
            self.next_tab = now + 1.0;
            let apids = if self.profile == Profile::Grb {
                &self.grb.apids
            } else {
                &self.uhrit.apids
            };
            let mut rows: Vec<(u16, u64)> = apids.iter().map(|(&a, &n)| (a, n)).collect();
            rows.sort_by_key(|r| std::cmp::Reverse(r.1));
            rows.truncate(32);
            out.tables.push(TableOut {
                key: "apids".into(),
                title: "APIDs".into(),
                columns: vec!["APID".into(), "product".into(), "packets".into()],
                rows: rows
                    .iter()
                    .map(|(a, n)| vec![format!("0x{a:03X}"), product_name(*a), n.to_string()])
                    .collect(),
            });
            out.tables.push(TableOut {
                key: "vcids".into(),
                title: "Virtual channels".into(),
                columns: vec!["VCID".into(), "frames".into()],
                rows: self
                    .vcid
                    .iter()
                    .enumerate()
                    .filter(|(_, n)| **n > 0)
                    .map(|(v, n)| vec![v.to_string(), n.to_string()])
                    .collect(),
            });
        }
    }

    fn status(&self) -> RxStatus {
        let st = self.dem.status();
        let locked = self.cadus > 0 && self.now() - self.last_good < 3.0;
        let name = if self.profile == Profile::Grb {
            "GOES GRB"
        } else {
            "GK-2A UHRIT"
        };
        let text = if locked {
            if self.profile == Profile::Grb {
                format!(
                    "{name}, {} frames, {} packets, {} picture blocks{}{} ({})",
                    self.cadus,
                    self.grb.packets,
                    self.grb.blocks,
                    if self.grb.crc_bad > 0 {
                        format!(", {} packet CRC failed", self.grb.crc_bad)
                    } else {
                        String::new()
                    },
                    if self.grb.j2k_bad > 0 {
                        format!(", {} JPEG 2000 blocks failed", self.grb.j2k_bad)
                    } else {
                        String::new()
                    },
                    st.modcod
                )
            } else {
                format!(
                    "{name}, {} frames ({} CRC failed), {} packets, {} files ({})",
                    self.cadus,
                    self.uhrit.frame_crc_bad,
                    self.uhrit.packets,
                    self.uhrit.files,
                    st.modcod
                )
            }
        } else {
            format!("{name}, DVB-S2 {}", st.state)
        };
        RxStatus {
            locked,
            level_db: -200.0,
            snr_db: st.snr_db,
            text,
            decodes: self.cadus,
        }
    }

    fn reset(&mut self) {
        *self = S2Receiver::with_symbol_rate(self.id, self.profile, self.rate, self.sym);
    }

    fn params(&self) -> Vec<Param> {
        Vec::new()
    }

    fn set_param(&mut self, key: &str, _value: &str) -> Result<()> {
        Err(rusty_air_sdr_core::Error::Unsupported(format!(
            "no setting \"{key}\""
        )))
    }
}

// ------------------------------------------------------------------ test signal

pub(super) fn split(
    apid: u16,
    seq: &mut u16,
    variant: u8,
    payload: &[u8],
    chunk: usize,
) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    let mut at = 0;
    let mut first = true;
    loop {
        let n = chunk.min(payload.len() - at);
        let last = at + n == payload.len();
        let flag = match (first, last) {
            (true, true) => 3,
            (true, false) => 1,
            (false, true) => 2,
            _ => 0,
        };
        let mut raw = vec![0u8; 14];
        raw[0] = 0x08 | (apid >> 8) as u8;
        raw[1] = apid as u8;
        raw[2] = (flag << 6) | ((*seq >> 8) & 0x3F) as u8;
        raw[3] = *seq as u8;
        *seq = (*seq + 1) & 0x3FFF;
        raw[12] = (variant >> 2) & 7;
        raw[13] = (variant & 3) << 6;
        raw.extend_from_slice(&payload[at..at + n]);
        let len = raw.len() + 4 - 7;
        raw[4] = (len >> 8) as u8;
        raw[5] = len as u8;
        let crc = crc32_hdlc(&raw);
        raw.extend_from_slice(&crc.to_be_bytes());
        out.push(raw);
        at += n;
        first = false;
        if at >= payload.len() {
            break;
        }
    }
    out
}

/// The packets of one GRB image block.
#[allow(clippy::too_many_arguments)]
pub fn grb_image_packets(
    apid: u16,
    seq: &mut u16,
    secs: u32,
    code: &[u8],
    lx: u32,
    ly: u32,
    row: u32,
    h: u32,
    w: u32,
) -> Vec<Vec<u8>> {
    let mut p = vec![1u8];
    p.extend_from_slice(&secs.to_be_bytes());
    p.extend_from_slice(&[0; 4]);
    p.extend_from_slice(&[0, 0]);
    p.extend_from_slice(&[(row >> 16) as u8, (row >> 8) as u8, row as u8]);
    for v in [lx, ly, h, w, code.len() as u32] {
        p.extend_from_slice(&v.to_be_bytes());
    }
    p.extend_from_slice(code);
    split(apid, seq, 2, &p, 7000)
}

/// The packets of a generic GRB payload.
pub fn grb_generic_packets(apid: u16, seq: &mut u16, secs: u32, data: &[u8]) -> Vec<Vec<u8>> {
    let mut p = vec![0u8; 21];
    p[1..5].copy_from_slice(&secs.to_be_bytes());
    p.extend_from_slice(data);
    split(apid, seq, 0, &p, 7000)
}

impl CaduSource {
    pub(super) fn add_packets(&mut self, pkts: &[Vec<u8>], vcid: u32) {
        let mut ps = Vec::new();
        let mut starts = Vec::new();
        for p in pkts {
            starts.push(ps.len());
            ps.extend_from_slice(p);
        }
        let mut pos = 0;
        let mut cadu = vec![0u8; CADU];
        while pos < ps.len() {
            build_aos_frame(
                0x12,
                vcid,
                self.counter,
                MPDU,
                &ps,
                &mut pos,
                &mut cadu,
                &starts,
            );
            self.counter = (self.counter + 1) & 0xFF_FFFF;
            if self.profile == Profile::Uhrit {
                let crc = crc16_ccitt(&cadu[4..2046], 0xFFFF);
                cadu[2046] = (crc >> 8) as u8;
                cadu[2047] = crc as u8;
            }
            self.stream.extend(cadu.iter());
        }
    }

    pub(super) fn grb_next(&mut self) {
        // a CONUS block of ABI channel 13 and a metadata payload, a new block row each time
        let (apid, w, h) = (0xBCu16, 64usize, 16usize);
        let px: Vec<u16> = (0..w * h)
            .map(|i| {
                let (x, y) = (i % w, i / w);
                (((x ^ (y + self.line as usize)) * 91) & 0xFFF) as u16
            })
            .collect();
        let code = j2kenc::encode_lossless(&px, w, h, 12, 3);
        let mut pk = grb_image_packets(
            apid,
            &mut self.seq,
            123_456,
            &code,
            0,
            0,
            self.line * h as u32,
            h as u32,
            w as u32,
        );
        let meta = b"<grb>GOES-R test product</grb>".repeat(2);
        pk.extend(grb_generic_packets(0x580, &mut self.seq, 123_456, &meta));
        self.add_packets(&pk, 5);
        self.line = (self.line + 1) % 40;
    }

    pub(super) fn uhrit_next(&mut self) {
        // one small xRIT file: primary header + annotation, then data
        let ann = format!("IMG_TEST_{:04}", self.line);
        let hdr = 16 + 3 + ann.len() as u32;
        let mut xrit = vec![0u8, 0, 16, 0];
        xrit.extend_from_slice(&hdr.to_be_bytes());
        xrit.extend_from_slice(&[0; 8]);
        xrit.extend_from_slice(&[4, 0, (3 + ann.len()) as u8]);
        xrit.extend_from_slice(ann.as_bytes());
        for i in 0..6000u32 {
            xrit.push((i * 37 + self.line) as u8);
        }
        let mut file = vec![0u8; 10];
        file.extend_from_slice(&xrit);
        let mut pk = Vec::new();
        let mut at = 0;
        let mut first = true;
        while at < file.len() {
            let n = 3000.min(file.len() - at);
            let last = at + n == file.len();
            let flag: u8 = match (first, last) {
                (true, true) => 3,
                (true, false) => 1,
                (false, true) => 2,
                _ => 0,
            };
            let mut r = vec![0u8; 14];
            r[0] = 0x08;
            r[1] = 0x20;
            r[2] = flag << 6 | ((self.seq >> 8) & 0x3F) as u8;
            r[3] = self.seq as u8;
            self.seq = (self.seq + 1) & 0x3FFF;
            r.extend_from_slice(&file[at..at + n]);
            // the secondary header flag extends the length by 8 on this link
            let len = r.len() + 4 - 6 - 8 - 1;
            r[0] |= 0x08;
            r[4] = (len >> 8) as u8;
            r[5] = len as u8;
            let crc = crc32_hdlc(&r);
            r.extend_from_slice(&crc.to_be_bytes());
            pk.push(r);
            at += n;
            first = false;
        }
        self.add_packets(&pk, 7);
        self.line += 1;
    }

    pub(super) fn bytes(&mut self, n: usize) -> Vec<u8> {
        while self.stream.len() < n {
            if self.profile == Profile::Grb {
                self.grb_next();
            } else {
                self.uhrit_next();
            }
        }
        self.stream.drain(..n).collect()
    }
}

impl S2Gen {
    pub fn new(id: ModeId, profile: Profile, rate: f64) -> Self {
        Self::with(id, profile, rate, profile.link(0).sym, 12.0, 0.0, 0.0)
    }

    /// `sym` symbols a second at `esn0_db`, `cfo_hz` off and the symbol clock `clock_ppm` fast.
    pub fn with(
        id: ModeId,
        profile: Profile,
        rate: f64,
        sym: f64,
        esn0_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
    ) -> Self {
        let l = profile.link(0);
        let step = if profile == Profile::Grb {
            Step {
                modulation: 0,
                rate: 10,
                short: false,
                pilots: false,
            }
        } else {
            Step {
                modulation: 1,
                rate: 5,
                short: false,
                pilots: true,
            }
        };
        let mut src = CaduSource {
            profile,
            stream: VecDeque::new(),
            counter: 0,
            seq: 0,
            line: 0,
        };
        let field: FieldSource = Box::new(move |n| src.bytes(n));
        let mut tx = S2Tx::new(
            S2TxConfig {
                step,
                roll_off: l.rrc,
                ..Default::default()
            },
            None,
            Some(field),
        );
        let sig = Signal::new(
            SignalConfig {
                sample_rate: rate,
                symbol_rate: sym,
                roll_off: l.rrc,
                esn0_db,
                cfo_hz,
                clock_ppm,
                level: 0.2,
                ..Default::default()
            },
            Box::new(move |o| tx.generate(o)),
        );
        S2Gen { id, sig }
    }
}

impl Generator for S2Gen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.sig.generate(out);
    }
}
