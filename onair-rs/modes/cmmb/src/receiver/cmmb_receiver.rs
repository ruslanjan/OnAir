// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl CmmbReceiver {
    pub fn new() -> Self {
        CmmbReceiver {
            fe: {
                let mut f = FrontEnd::new();
                f.search_scrambler = true;
                f
            },
            chain: Chain::new(TxConfig {
                rs: RS_TRY[0],
                ..TxConfig::default()
            }),
            tv: TvFrontEnd::new(ID),
            framer: Framer::default(),
            remux: MfsToTs::new(),
            set_mod: None,
            set_rate: None,
            set_rs: None,
            set_scr: None,
            rs_try: 0,
            clean: Vec::new(),
            slots: Vec::new(),
            chain_out: Vec::new(),
            framed: Vec::new(),
            ts_out: Vec::new(),
            level: -120.0,
            locked: false,
            bad_slots: 0,
            slot_number: None,
            mer: 0.0,
            cfo: 0.0,
            drift: 0.0,
            announced: String::new(),
            decodes: 0,
            since_table: 0.0,
            since_image: 0.0,
            cells: Vec::new(),
            last_table: None,
            control_announced: false,
            ts_packets: 0,
            capture: None,
        }
    }

    /// The configuration the chain runs in now.
    pub fn config(&self) -> TxConfig {
        self.chain.cfg
    }

    pub fn locked(&self) -> bool {
        self.locked
    }

    pub fn ts_packets(&self) -> u64 {
        self.ts_packets
    }

    /// Keeps a copy of every TS packet handed to the TV front end (tests and tools; at most 2^20 kept).
    pub fn set_capture(&mut self, on: bool) {
        self.capture = on.then(Vec::new);
    }

    /// The packets captured since the last call.
    pub fn take_captured(&mut self) -> Vec<[u8; TS_PACKET]> {
        self.capture
            .as_mut()
            .map(std::mem::take)
            .unwrap_or_default()
    }

    pub(super) fn deliver(&mut self, p: &[u8; TS_PACKET]) {
        self.ts_packets += 1;
        self.tv.push_packet(p);
        if let Some(c) = &mut self.capture
            && c.len() < 1 << 20
        {
            c.push(*p);
        }
    }

    pub fn remux(&self) -> &MfsToTs {
        &self.remux
    }

    pub fn tv(&self) -> &TvFrontEnd {
        &self.tv
    }

    pub(super) fn set_config(&mut self, cfg: TxConfig) {
        if cfg != self.chain.cfg {
            self.chain = Chain::new(cfg);
            self.framer.clear();
            self.tv.mark_loss();
        }
    }

    pub(super) fn apply_settings(&mut self) {
        let mut c = self.chain.cfg;
        if let Some(m) = self.set_mod {
            c.modulation = m;
        }
        if let Some(r) = self.set_rate {
            c.rate = r;
        }
        c.rs = self.set_rs.unwrap_or(RS_TRY[self.rs_try % RS_TRY.len()]);
        if let Some(s) = self.set_scr {
            self.fe.scrambler = s;
        }
        self.fe.search_scrambler = self.set_scr.is_none();
        c.scrambler = self.fe.scrambler;
        self.set_config(c);
        self.locked = false;
    }

    /// Unlocked with something on "auto": the constellation and the rate whose first codewords decode.
    pub(super) fn detect(&mut self, s: &SlotOut) {
        if self.set_mod.is_some() && self.set_rate.is_some() {
            return;
        }
        let mods: Vec<Modulation> = self.set_mod.map_or(Modulation::ALL.to_vec(), |m| vec![m]);
        let rates: Vec<LdpcRate> = self
            .set_rate
            .map_or(vec![LdpcRate::Half, LdpcRate::ThreeQuarters], |r| vec![r]);
        let mut dec = crate::ldpc::LdpcDecoder::new();
        let mut bits = vec![0u8; LDPC_N];
        for &m in &mods {
            for &r in &rates {
                let cfg = TxConfig {
                    modulation: m,
                    rate: r,
                    ..self.chain.cfg
                };
                let llr = Chain::new(cfg).soft_bits(&s.carriers, &s.reliability);
                let code = crate::ldpc::LdpcCode::get(r);
                let ok = (0..2)
                    .all(|c| dec.decode(code, &llr[c * LDPC_N..(c + 1) * LDPC_N], &mut bits, 20));
                if ok {
                    self.set_config(cfg);
                    return;
                }
            }
        }
    }

    pub(super) fn slot(&mut self, s: SlotOut, out: &mut RxOutput) {
        self.slot_number = Some(s.txinfo.slot_number);
        self.cfo = s.cfo_hz;
        self.drift = s.drift;
        if self.fe.scrambler != self.chain.cfg.scrambler {
            let mut c = self.chain.cfg;
            c.scrambler = self.fe.scrambler;
            self.set_config(c);
            self.locked = false;
        }
        if !self.locked {
            self.detect(&s);
        }
        self.mer = slot_mer(&s.carriers, self.chain.cfg.modulation, &mut self.cells);
        let before = self.chain.stats;
        self.chain_out.clear();
        self.chain.push_slot(
            &s.carriers,
            &s.reliability,
            s.txinfo.byte_interleaver_sync,
            &mut self.chain_out,
        );
        let after = self.chain.stats;
        let ok = after.codewords_ok - before.codewords_ok;
        let bad = after.codewords_bad - before.codewords_bad;
        if ok > bad {
            self.bad_slots = 0;
            self.locked = true;
        } else {
            self.bad_slots += 1;
            if self.bad_slots >= 4 {
                self.locked = false;
            }
        }
        // RS on auto: a block lost with every codeword good means the RS code is wrong
        if self.set_rs.is_none()
            && bad == 0
            && after.blocks_bad > before.blocks_bad
            && after.blocks_ok == before.blocks_ok
        {
            self.rs_try = (self.rs_try + 1) % RS_TRY.len();
            let mut c = self.chain.cfg;
            c.rs = RS_TRY[self.rs_try];
            self.set_config(c);
        }
        let outs = std::mem::take(&mut self.chain_out);
        for o in &outs {
            match o {
                ChainOut::Loss => {
                    self.framer.clear();
                    self.tv.mark_loss();
                }
                ChainOut::Payload(p) => {
                    self.framed.clear();
                    self.framer.push(p, &mut self.framed);
                    for f in std::mem::take(&mut self.framed) {
                        match f {
                            Framed::Ts(p) => self.deliver(&p),
                            Framed::Mf(f) => {
                                self.ts_out.clear();
                                self.remux.feed(&f, &mut self.ts_out);
                                for p in std::mem::take(&mut self.ts_out) {
                                    self.deliver(&p);
                                }
                            }
                        }
                    }
                }
            }
        }
        self.chain_out = outs;
        if self.locked && self.chain.stats.blocks_ok > 0 {
            let d = format!("CMMB {}", self.chain.cfg.describe());
            if d != self.announced {
                self.announced = d.clone();
                self.decodes += 1;
                out.decodes.push(
                    Decode::new(ID, format!("{d}, slot {}", s.txinfo.slot_number))
                        .field("modulation", self.chain.cfg.modulation.name())
                        .field("ldpc_rate", self.chain.cfg.rate.name())
                        .field("rs", format!("RS(240,{})", self.chain.cfg.rs.info_bytes()))
                        .field("scrambler", self.chain.cfg.scrambler)
                        .field(
                            "net_kbps",
                            format!("{:.1}", self.chain.cfg.net_bitrate() / 1000.0),
                        )
                        .field("slot", s.txinfo.slot_number)
                        .field("cfo_hz", format!("{:.0}", s.cfo_hz))
                        .field("mer_db", format!("{:.1}", self.mer)),
                );
            }
        }
        if self.remux.control_seen && !self.control_announced {
            self.control_announced = true;
            let c = &self.remux.control;
            self.decodes += 1;
            out.decodes.push(
                Decode::new(
                    ID,
                    format!(
                        "CMMB network {}: {} services, {} multiplex frames",
                        c.network_name.clone().unwrap_or_default(),
                        c.services.len(),
                        c.multiplex.len()
                    ),
                )
                .field("network_id", c.network_id.unwrap_or(0))
                .field("frequency_hz", c.frequency_hz.unwrap_or(0))
                .field(
                    "services",
                    c.services
                        .iter()
                        .map(|s| format!("{s:#06x}"))
                        .collect::<Vec<_>>()
                        .join(" "),
                ),
            );
        }
    }

    pub(super) fn multiplex_table(&self) -> Option<TableOut> {
        let r = &self.remux;
        let mut rows = Vec::new();
        for (mf, st) in r.stats.iter().enumerate() {
            let cm = r.control.multiplex.iter().find(|e| e.mf_id as usize == mf);
            if st.frames == 0 && cm.is_none() {
                continue;
            }
            let algo = |a: Option<u8>, names: &[&str]| {
                a.map_or("-".to_owned(), |a| {
                    names.get(a as usize).copied().unwrap_or("?").to_owned()
                })
            };
            rows.push(vec![
                mf.to_string(),
                if mf == 0 {
                    "control".into()
                } else {
                    "service".into()
                },
                st.frames.to_string(),
                format!("{:.1}", st.bytes as f64 / 1000.0),
                algo(st.vid_algo, &["AVS", "H.264", "?", "?", "?", "?", "?", "?"]),
                algo(st.aud_algo, &["DRA", "HE-AAC", "AAC"]),
                cm.map_or("-".into(), |e| {
                    e.service_ids
                        .iter()
                        .map(|s| format!("{s:#06x}"))
                        .collect::<Vec<_>>()
                        .join(" ")
                }),
                cm.map_or("-".into(), |e| {
                    format!(
                        "{} {} {} slots",
                        ["BPSK", "QPSK", "16QAM", "?"][e.modulation as usize & 3],
                        ["1/2", "3/4", "?", "?"][e.ldpc as usize & 3],
                        e.slots.len()
                    )
                }),
            ]);
        }
        if rows.is_empty() {
            return None;
        }
        let net = r.control.network_name.clone().unwrap_or_default();
        Some(TableOut {
            key: "cmmb_multiplex".into(),
            title: if net.is_empty() {
                "CMMB multiplex frames".into()
            } else {
                format!("CMMB multiplex: {net}")
            },
            columns: [
                "MF",
                "kind",
                "frames",
                "kB",
                "video",
                "audio",
                "services",
                "configuration",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        })
    }

    /// The signal and decoder statistics.
    pub(super) fn signal_table(&self) -> TableOut {
        let st = &self.chain.stats;
        let c = self.chain.cfg;
        let row = |k: &str, v: String| vec![k.to_owned(), v];
        TableOut {
            key: "cmmb_signal".into(),
            title: "CMMB signal".into(),
            columns: vec!["".into(), "value".into()],
            rows: vec![
                row(
                    "lock",
                    if self.locked {
                        "decoding".into()
                    } else {
                        "no lock".into()
                    },
                ),
                row("configuration", c.describe()),
                row("net rate", format!("{:.3} Mbit/s", c.net_bitrate() / 1e6)),
                row(
                    "slot",
                    self.slot_number.map_or("-".into(), |n| n.to_string()),
                ),
                row("MER", format!("{:.1} dB", self.mer)),
                row("carrier offset", format!("{:.0} Hz", self.cfo)),
                row(
                    "clock offset",
                    format!("{:.1} ppm", self.drift / SLOT_SAMPLES as f64 * 1e6),
                ),
                row(
                    "LDPC codewords ok / failed",
                    format!("{} / {}", st.codewords_ok, st.codewords_bad),
                ),
                row("LDPC iterations (last)", st.iterations.to_string()),
                row(
                    "RS codewords ok / failed",
                    format!("{} / {}", st.rs_ok, st.rs_bad),
                ),
                row("RS bytes corrected", st.rs_corrected.to_string()),
                row("TS packets", self.ts_packets.to_string()),
            ],
        }
    }

    pub(super) fn constellation(&self) -> ImageOut {
        const W: usize = 160;
        let mut rgba = vec![0u8; W * W * 4];
        for p in rgba.chunks_exact_mut(4) {
            p.copy_from_slice(&[16, 16, 24, 255]);
        }
        for c in &self.cells {
            let x = ((c.re / 1.6 + 1.0) * 0.5 * W as f32) as isize;
            let y = ((1.0 - c.im / 1.6) * 0.5 * W as f32) as isize;
            if (0..W as isize).contains(&x) && (0..W as isize).contains(&y) {
                let i = (y as usize * W + x as usize) * 4;
                rgba[i..i + 4].copy_from_slice(&[120, 220, 140, 255]);
            }
        }
        ImageOut {
            key: "constellation".into(),
            title: format!("CMMB {} data carriers", self.chain.cfg.modulation.name()),
            width: W as u32,
            height: W as u32,
            rgba,
            partial: false,
        }
    }
}
