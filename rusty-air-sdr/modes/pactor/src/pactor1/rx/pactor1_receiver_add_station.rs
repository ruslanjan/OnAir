// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Pactor1Receiver {
    pub(super) fn add_station(&mut self, call: &str, how: &'static str) {
        if let Some(st) = self.stations.iter_mut().find(|s| s.call == call) {
            st.count += 1;
            if how.starts_with("called") {
                st.how = how;
            }
            return;
        }
        self.stations.insert(
            0,
            Station {
                call: call.to_owned(),
                count: 1,
                how,
            },
        );
        self.stations.truncate(STATIONS_MAX);
    }

    pub(super) fn append_text(&mut self, t: &str) {
        if t.is_empty() {
            return;
        }
        if self.last_text_sender != self.sender {
            if self.last_text_sender != 0 {
                self.out_text.push('\n');
            }
            self.out_text.push_str(&format!("[{}] ", self.sender));
            self.last_text_sender = self.sender;
        }
        self.out_text.push_str(t);
    }

    pub(super) fn got_packet(&mut self, h: PktHit, mem: bool) {
        let ts = Self::time_of(h.pos);
        let st = proto::status_parse(h.p.status);
        let mut f = FrameLog {
            time_sec: ts,
            baud: if h.fast { 200 } else { 100 },
            header: Some(h.p.header),
            count: Some(st.count),
            huffman: st.huffman,
            break_in: st.break_in,
            crc_ok: true,
            mem_arq: mem,
            inverted: h.inverted,
            snr_db: h.snr,
            sender: self.sender,
            hex: h
                .p
                .data
                .iter()
                .map(|b| format!("{b:02X}"))
                .collect::<Vec<_>>()
                .join(" "),
            ..FrameLog::default()
        };
        let mut key = h.p.data.clone();
        key.push(h.p.header);
        key.push(h.p.status);
        let same = self.have_last && key == self.last_key && ts - self.last_pkt_time < 12.0;
        let mut call = None;
        if let Some(c) =
            proto::call_parse(&h.p.data).filter(|_| h.p.header == proto::HEADER_A && !h.fast)
        {
            f.kind = if st.qrt { "QRT" } else { "connect" }.into();
            f.text = c.clone();
            if !same {
                self.connects += 1;
                self.add_station(&c, "called in a connect packet");
            }
            call = Some(c);
        } else {
            f.kind = if st.qrt { "QRT" } else { "data" }.into();
            f.text = if st.huffman {
                proto::huff_decode(&proto::bytes_to_bits(&h.p.data))
                    .trim_end()
                    .to_owned()
            } else {
                proto::ascii_text(&h.p.data)
                    .trim_end_matches([' ', '\0'])
                    .to_owned()
            };
        }
        if same {
            f.repeat = true;
            self.repeats += 1;
            f.fec = !self.cs_since_last;
        } else {
            if f.kind == "data" {
                self.append_text(&f.text.clone());
                let mut tok = String::new();
                for c in f.text.chars().chain(std::iter::once(' ')) {
                    if c.is_ascii_uppercase() || c.is_ascii_digit() {
                        tok.push(c);
                    } else {
                        if looks_like_call(&tok) {
                            self.add_station(&tok.clone(), "named in text");
                        }
                        tok.clear();
                    }
                }
            }
            let summary = match &call {
                Some(c) if !st.qrt => format!("connect: calling {c}"),
                _ if st.qrt => format!("QRT from station {}", self.sender),
                _ => format!("[{}] {}", self.sender, f.text),
            };
            self.out_decodes.push(
                Decode::new(ID, summary)
                    .field("kind", &f.kind)
                    .field("baud", f.baud)
                    .field("header", format!("{:02X}", h.p.header))
                    .field("count", st.count)
                    .field("huffman", st.huffman)
                    .field("break_in", st.break_in)
                    .field("qrt", st.qrt)
                    .field("sender", self.sender)
                    .field("memory_arq", mem)
                    .field("text", &f.text)
                    .field("call", call.as_deref().unwrap_or(""))
                    .field("data_hex", &f.hex)
                    .field("snr_db", format!("{:.1}", h.snr)),
            );
        }
        if !self.cs_since_last {
            self.no_cs_run += 1;
            if self.no_cs_run >= 3 {
                self.fec_mode = true;
            }
        } else {
            self.no_cs_run = 0;
        }
        self.ok_pk += 1;
        self.have_last = true;
        self.last_key = key;
        self.last_pkt_time = ts;
        self.cs_since_last = false;
        self.last_frame_sec = ts;
        self.bad_soft.clear();
        self.add_frame(f);
    }

    pub(super) fn got_cs(&mut self, c: &CsHit) {
        const MEAN: [&str; 4] = ["acknowledge", "reject / busy", "changeover", "speed change"];
        let ts = Self::time_of(c.pos);
        let mut f = FrameLog {
            time_sec: ts,
            baud: 100,
            kind: format!("CS{}", c.n),
            crc_ok: c.dist == 0,
            inverted: c.inverted,
            sender: self.sender,
            text: MEAN[c.n - 1].to_owned(),
            ..FrameLog::default()
        };
        if c.n == 3 {
            self.changeovers += 1;
            self.sender = if self.sender == 1 { 2 } else { 1 };
            f.text.push_str(" (the other side sends next)");
        }
        self.cs_count += 1;
        self.cs_since_last = true;
        self.fec_mode = false;
        self.no_cs_run = 0;
        self.last_frame_sec = ts;
        self.add_frame(f);
    }

    pub(super) fn got_bad(&mut self, pos: i64, soft: Option<Vec<f32>>) {
        let ts = Self::time_of(pos);
        let fast = soft.as_ref().is_some_and(|s| s.len() == proto::BITS_FAST);
        if let Some(s) = soft.as_ref()
            && !self.bad_soft.is_empty()
            && self.bad_soft.len() == s.len()
            && ts - self.bad_time < 8.0
        {
            let corr: f32 = (0..8).map(|i| self.bad_soft[i] * s[i]).sum();
            // the header decides how the two copies line up (the polarity swaps every cycle); both ways, the CRC decides
            let mut keep = Vec::new();
            for pass in 0..2 {
                let sg = if (pass == 0) == (corr > 0.0) {
                    1.0
                } else {
                    -1.0
                };
                let c: Vec<f32> = self
                    .bad_soft
                    .iter()
                    .zip(s)
                    .map(|(a, b)| a + sg * b)
                    .collect();
                for pol in 0..2u8 {
                    let bits: Vec<u8> = c.iter().map(|&v| (v > 0.0) as u8 ^ pol).collect();
                    if let Some(r) = proto::packet_parse(&bits)
                        && r.header_err <= 1
                    {
                        self.mem_saves += 1;
                        self.bad_time = -1e9;
                        self.got_packet(
                            PktHit {
                                p: r.packet,
                                pos,
                                fast: c.len() == proto::BITS_FAST,
                                inverted: false,
                                snr: 0.0,
                            },
                            true,
                        );
                        return;
                    }
                }
                if pass == 0 {
                    keep = c;
                }
            }
            self.bad_soft = keep;
            self.bad_time = ts;
        } else if let Some(s) = soft {
            self.bad_soft = s;
            self.bad_time = ts;
        } else {
            self.bad_soft.clear();
        }
        self.bad_pk += 1;
        let f = FrameLog {
            time_sec: ts,
            kind: "bad packet".into(),
            baud: if fast { 200 } else { 100 },
            sender: self.sender,
            ..FrameLog::default()
        };
        self.add_frame(f);
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        let rows = self
            .frames
            .iter()
            .map(|f| {
                let mut flags = Vec::new();
                if f.huffman {
                    flags.push("Huffman");
                }
                if f.break_in {
                    flags.push("break-in");
                }
                if f.mem_arq {
                    flags.push("memory ARQ");
                }
                if f.repeat {
                    flags.push(if f.fec { "FEC repeat" } else { "repeat" });
                }
                if f.inverted {
                    flags.push("inverted");
                }
                if !f.crc_ok && f.kind.starts_with("CS") {
                    flags.push("1 bit error");
                }
                vec![
                    format!("{:.2}", f.time_sec),
                    f.kind.clone(),
                    f.baud.to_string(),
                    f.header.map(|h| format!("{h:02X}")).unwrap_or_default(),
                    f.count.map(|c| c.to_string()).unwrap_or_default(),
                    f.sender.to_string(),
                    flags.join(", "),
                    f.text.clone(),
                    f.hex.clone(),
                    if f.kind.starts_with("CS") || f.kind == "bad packet" {
                        String::new()
                    } else {
                        format!("{:.1}", f.snr_db)
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "frames".into(),
            title: "PACTOR-I packets and control signals (newest first)".into(),
            columns: [
                "time s", "kind", "baud", "header", "count", "station", "flags", "text", "data",
                "SNR dB",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        out.tables.push(TableOut {
            key: "stations".into(),
            title: "Stations".into(),
            columns: ["call", "count", "how"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .stations
                .iter()
                .map(|s| vec![s.call.clone(), s.count.to_string(), s.how.to_owned()])
                .collect(),
        });
    }

    pub(super) fn summary(&self) -> String {
        if self.ok_pk > 0 {
            format!(
                "PACTOR-I: {} packets, {}, {} control signals, {} memory ARQ, {} changeovers",
                self.ok_pk,
                if self.fec_mode {
                    "unproto / FEC"
                } else {
                    "ARQ"
                },
                self.cs_count,
                self.mem_saves,
                self.changeovers
            )
        } else if self.locked {
            format!(
                "PACTOR-I: tone pair {:.0} / {:.0} Hz, no packet yet",
                self.lock_low,
                self.lock_low + 200.0
            )
        } else {
            "PACTOR-I: no signal".into()
        }
    }
}

impl Receiver for Pactor1Receiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        let mut aud = std::mem::take(&mut self.aud);
        for chunk in iq.chunks(4096) {
            let c: Vec<Complex32> = chunk.iter().map(|v| clean(*v)).collect();
            aud.clear();
            self.usb.process(&c, &mut aud);
            self.audio(&aud);
        }
        self.aud = aud;
        out.decodes.append(&mut self.out_decodes);
        if !self.out_text.is_empty() {
            push_text(out, "rx", &std::mem::take(&mut self.out_text));
        }
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let secs = self.na as f64 / FS;
        RxStatus {
            locked: secs - self.last_frame_sec < 30.0,
            level_db: self.level,
            snr_db: self.locked.then_some(self.last_snr),
            text: self.summary(),
            decodes: self.ok_pk,
        }
    }

    fn reset(&mut self) {
        // after a retune: the frames, stations and counters stay
        let keep = std::mem::take(self);
        *self = Pactor1Receiver {
            frames: keep.frames,
            stations: keep.stations,
            ok_pk: keep.ok_pk,
            bad_pk: keep.bad_pk,
            cs_count: keep.cs_count,
            mem_saves: keep.mem_saves,
            repeats: keep.repeats,
            changeovers: keep.changeovers,
            connects: keep.connects,
            ..Pactor1Receiver::new()
        };
    }
}
