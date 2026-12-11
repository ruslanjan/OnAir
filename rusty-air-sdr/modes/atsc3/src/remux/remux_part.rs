// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Remux {
    pub fn new(program: u16, name: &str, provider: &str) -> Self {
        Self {
            program,
            name: name.into(),
            provider: provider.into(),
            streams: BTreeMap::new(),
            t0: None,
            cc_pat: 0,
            cc_pmt: 0,
            cc_sdt: 0,
            version: 0,
            out: Vec::new(),
            dropped_codecs: BTreeSet::new(),
            samples: 0,
            since_psi: 0,
        }
    }

    pub fn stream_count(&self) -> usize {
        self.streams
            .values()
            .filter(|s| s.info.codec != Codec::Other)
            .count()
    }

    pub(super) fn stream_type(c: Codec) -> u8 {
        match c {
            Codec::MpegAudio => 0x03,
            Codec::Aac => 0x0F,
            Codec::Avc => 0x1B,
            Codec::Hevc => 0x24,
            Codec::Other => 0,
        }
    }

    pub(super) fn pcr_pid(&self) -> u16 {
        let v = self
            .streams
            .values()
            .filter(|s| s.info.codec != Codec::Other);
        v.clone()
            .find(|s| matches!(s.info.codec, Codec::Avc | Codec::Hevc))
            .or_else(|| v.clone().next())
            .map(|s| s.pid)
            .unwrap_or(0x1FFF)
    }

    pub(super) fn psi(&mut self) {
        let ts_id = self.program;
        let mut s = vec![
            0x00,
            0xB0,
            0,
            (ts_id >> 8) as u8,
            ts_id as u8,
            0xC1 | (self.version << 1),
            0,
            0,
        ];
        s.extend_from_slice(&[
            (self.program >> 8) as u8,
            self.program as u8,
            0xE0 | (PMT_PID >> 8) as u8,
            PMT_PID as u8,
        ]);
        section_packets(0, &finish_section(s), &mut self.cc_pat, &mut self.out);
        let pcr = self.pcr_pid();
        let mut s = vec![
            0x02,
            0xB0,
            0,
            (self.program >> 8) as u8,
            self.program as u8,
            0xC1 | (self.version << 1),
            0,
            0,
            0xE0 | (pcr >> 8) as u8,
            pcr as u8,
            0xF0,
            0,
        ];
        let mut video = false;
        for st in self.streams.values() {
            let ty = Self::stream_type(st.info.codec);
            if ty == 0 {
                continue;
            }
            video |= matches!(st.info.codec, Codec::Avc | Codec::Hevc);
            let mut desc = Vec::new();
            if st.info.lang.len() == 3 {
                desc.extend_from_slice(&[0x0A, 4]);
                desc.extend_from_slice(st.info.lang.as_bytes());
                desc.push(0);
            }
            s.extend_from_slice(&[
                ty,
                0xE0 | (st.pid >> 8) as u8,
                st.pid as u8,
                0xF0,
                desc.len() as u8,
            ]);
            s.extend(desc);
        }
        section_packets(PMT_PID, &finish_section(s), &mut self.cc_pmt, &mut self.out);
        let mut s = vec![
            0x42,
            0xF0,
            0,
            (ts_id >> 8) as u8,
            ts_id as u8,
            0xC1 | (self.version << 1),
            0,
            0,
            0,
            0,
            0xFF,
        ];
        let p = &self.provider.as_bytes()[..self.provider.len().min(60)];
        let n = &self.name.as_bytes()[..self.name.len().min(60)];
        let mut d = vec![
            0x48,
            (3 + p.len() + n.len()) as u8,
            if video { 1 } else { 2 },
            p.len() as u8,
        ];
        d.extend_from_slice(p);
        d.push(n.len() as u8);
        d.extend_from_slice(n);
        s.extend_from_slice(&[
            (self.program >> 8) as u8,
            self.program as u8,
            0xFC,
            0x80,
            d.len() as u8,
        ]);
        s.extend(d);
        section_packets(0x11, &finish_section(s), &mut self.cc_sdt, &mut self.out);
    }

    /// An init or media segment of component `comp` (any order; init segments may repeat).
    pub fn push(&mut self, comp: u32, data: &[u8]) {
        if find_box(data, b"moov").is_some() {
            let Some(info) = parse_init(data) else { return };
            if info.codec == Codec::Other {
                self.dropped_codecs.insert(info.fourcc.clone());
            }
            let changed = self
                .streams
                .get(&comp)
                .is_none_or(|s| s.info.codec != info.codec);
            if changed && self.streams.len() < 16 {
                let pid = self
                    .streams
                    .get(&comp)
                    .map(|s| s.pid)
                    .unwrap_or(FIRST_ES_PID + self.streams.len() as u16);
                self.streams.insert(comp, Stream { info, pid, cc: 0 });
                self.version = (self.version + 1) & 31;
                self.psi();
                self.since_psi = 0;
            } else if let Some(s) = self.streams.get_mut(&comp) {
                s.info = info;
            }
        }
        if find_box(data, b"moof").is_none() {
            return;
        }
        let pcr_pid = self.pcr_pid();
        let Some(st) = self.streams.get(&comp) else {
            return;
        };
        if st.info.codec == Codec::Other {
            return;
        }
        let samples = parse_media(data, &st.info);
        if samples.is_empty() {
            return;
        }
        self.since_psi += 1;
        if self.since_psi >= 2 {
            self.since_psi = 0;
            self.psi();
        }
        let Some(st) = self.streams.get_mut(&comp) else {
            return;
        };
        let ts = st.info.timescale as f64;
        let t0 = *self.t0.get_or_insert(samples[0].dts as f64 / ts - 1.0);
        for s in samples {
            let dts = s.dts as f64 / ts - t0;
            let pts = dts + s.cto as f64 / ts;
            let (sid, payload, video) = match st.info.codec {
                Codec::MpegAudio => (0xC0, s.data, false),
                Codec::Aac => {
                    let mut v = adts(&st.info.asc, s.data.len()).to_vec();
                    v.extend_from_slice(&s.data);
                    (0xC0, v, false)
                }
                Codec::Avc | Codec::Hevc => {
                    let mut v = Vec::with_capacity(s.data.len() + 64);
                    if st.info.codec == Codec::Avc {
                        v.extend_from_slice(&[0, 0, 0, 1, 0x09, 0xF0]);
                    } else {
                        v.extend_from_slice(&[0, 0, 0, 1, 0x46, 0x01, 0x50]);
                    }
                    if s.sync {
                        v.extend_from_slice(&st.info.param_sets);
                    }
                    let nl = st.info.nal_len;
                    let mut p = 0;
                    while p + nl <= s.data.len() {
                        let l = s.data[p..p + nl]
                            .iter()
                            .fold(0usize, |a, &x| (a << 8) | x as usize);
                        p += nl;
                        if l > s.data.len() - p {
                            break;
                        }
                        annexb(&mut v, &s.data[p..p + l]);
                        p += l;
                    }
                    (0xE0, v, true)
                }
                Codec::Other => continue,
            };
            let pes = pes_ptsdts(sid, pts, dts, &payload, video);
            let pcr = (st.pid == pcr_pid).then(|| ts_time(dts - 0.2));
            pes_packets(st.pid, &pes, &mut st.cc, pcr, &mut self.out);
            self.samples += 1;
        }
    }

    pub fn take(&mut self) -> Vec<[u8; TS_PACKET]> {
        std::mem::take(&mut self.out)
    }
}
