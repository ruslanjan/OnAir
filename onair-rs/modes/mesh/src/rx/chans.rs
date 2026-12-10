// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver: the channel plan, the keys, the demodulators and the frames.

use super::*;

impl MeshReceiver {
    pub fn new(cfg: ModeCfg) -> Self {
        MeshReceiver {
            cfg,
            tuned_hz: cfg.default_hz,
            region: primary_region(cfg.proto).to_owned(),
            preset: match cfg.proto {
                Proto::Meshtastic => "LongFast".to_owned(),
                _ => ALL.to_owned(),
            },
            all_presets: false,
            channels: String::new(),
            directory: false,
            keys: Keys::new(),
            dirty: true,
            chans: Vec::new(),
            plan_text: String::new(),
            pend: Vec::with_capacity(2 * BLOCK),
            n_proc: 0,
            frames: Vec::new(),
            nodes: Vec::new(),
            node_idx: HashMap::new(),
            msgs: VecDeque::new(),
            msg_seen: HashSet::new(),
            nodes_changed: false,
            msgs_changed: false,
            n_frames: 0,
            n_crc_bad: 0,
            n_good: 0,
            last_good_t: -1e9,
            last_snr: None,
            last_level: -120.0,
        }
    }

    /// The LoRa settings of the mode's plan, primary first.
    pub(super) fn plan(&self) -> Vec<Setting> {
        let mut v: Vec<Setting> = Vec::new();
        match self.cfg.proto {
            Proto::Meshtastic => {
                let mut names = vec![self.preset.clone()];
                if self.all_presets {
                    names.extend(
                        presets::meshtastic_presets()
                            .into_iter()
                            .filter(|n| *n != self.preset)
                            .map(str::to_owned),
                    );
                }
                v.extend(
                    names
                        .iter()
                        .filter_map(|n| presets::meshtastic_setting(&self.region, n)),
                );
            }
            Proto::MeshCore => {
                for p in CORE_PRESETS {
                    if (self.preset == ALL && p.region == self.region) || p.title == self.preset {
                        v.push(presets::core_setting(p));
                    }
                }
            }
            Proto::LoraAprs => v = presets::lora_aprs_presets(),
            Proto::MeshCom => v = presets::meshcom_presets(),
            Proto::Lorawan => v = presets::lorawan_plan(self.region == "US915"),
        }
        if matches!(self.cfg.proto, Proto::LoraAprs | Proto::MeshCom) && self.preset != ALL {
            v.retain(|s| s.name == self.preset);
        }
        // one demodulator per (frequency, bandwidth, SF): the coding rate comes from each frame's header
        let mut out: Vec<Setting> = Vec::new();
        for s in v {
            if !out.iter().any(|e| {
                (e.freq_hz - s.freq_hz).abs() < 1.0
                    && (e.bw_hz - s.bw_hz).abs() < 1.0
                    && e.sf == s.sf
                    && e.sync == s.sync
            }) {
                out.push(s);
            }
        }
        out
    }

    pub(super) fn rebuild_keys(&mut self) -> Result<()> {
        let mut k = Keys::new();
        for item in self
            .channels
            .split([';', '\n'])
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            let (name, key) = match item.split_once('=') {
                Some((n, k)) => (n.trim(), k.trim()),
                None => (item, ""),
            };
            let ok = match self.cfg.proto {
                Proto::Meshtastic => {
                    k.add_meshtastic(name, if key.is_empty() { "AQ==" } else { key })
                }
                Proto::MeshCore => k.add_meshcore(name, key),
                _ => true,
            };
            if !ok {
                return Err(Error::Format(format!("bad channel key for \"{name}\"")));
            }
        }
        if self.directory && self.cfg.proto == Proto::MeshCore {
            for (_, name) in DIRECTORY {
                k.add_meshcore(name, "");
            }
        }
        self.keys = k;
        Ok(())
    }

    pub(super) fn rebuild(&mut self) {
        self.dirty = false;
        self.chans.clear();
        let rate = self.cfg.rate;
        let plan = self.plan();
        let mut fits: Vec<(Setting, f64)> = plan
            .iter()
            .filter(|s| channel_fits(rate, s.freq_hz - self.tuned_hz, s.bw_hz))
            .map(|s| (s.clone(), s.freq_hz - self.tuned_hz))
            .collect();
        if fits.is_empty() {
            // nothing of the plan in the band: the radio is taken to be tuned to the primary setting itself
            if let Some(s) = plan.first().filter(|s| rate >= 2.2 * s.bw_hz) {
                fits.push((s.clone(), 0.0));
            }
        }
        let mut text = Vec::new();
        for (s, off) in fits {
            let p = Params {
                sf: s.sf,
                bw_hz: s.bw_hz,
                cr: s.cr,
                preamble: s.preamble,
                sync_word: s.sync,
                more_sync: Vec::new(),
                ldro: s.ldro,
                crc: true,
                implicit_len: None,
            };
            let ci = match self.chans.iter().position(|c| {
                (c.freq_hz - (self.tuned_hz + off)).abs() < 1.0 && c.decs[0].set.bw_hz == s.bw_hz
            }) {
                Some(i) => i,
                None => {
                    self.chans.push(Chan {
                        ch: Channelizer::new(rate, off, s.bw_hz),
                        buf: ChanBuf::default(),
                        freq_hz: self.tuned_hz + off,
                        base: self.n_proc,
                        decs: Vec::new(),
                    });
                    self.chans.len() - 1
                }
            };
            let fs = self.chans[ci].ch.out_rate();
            text.push(format!(
                "{} {:.4} MHz SF{} {} kHz",
                s.name,
                (self.tuned_hz + off) / 1e6,
                s.sf,
                s.bw_hz / 1e3
            ));
            self.chans[ci].decs.push(Dec {
                dm: Demod::new(p, fs),
                set: s,
            });
        }
        self.plan_text = if text.is_empty() {
            "nothing of the plan fits the band".into()
        } else {
            text.join(", ")
        };
    }

    pub(super) fn process_block(&mut self, x: &[Complex32], out: &mut RxOutput) {
        for ci in 0..self.chans.len() {
            let c = &mut self.chans[ci];
            c.ch.process(x, &mut c.buf);
            let mut keep = c.buf.end();
            for di in 0..c.decs.len() {
                let c = &mut self.chans[ci];
                self.frames.clear();
                c.decs[di].dm.process(&c.buf, &mut self.frames);
                keep = keep.min(c.decs[di].dm.oldest_needed());
                let frames = std::mem::take(&mut self.frames);
                for f in &frames {
                    self.on_frame(ci, di, f, out);
                }
                self.frames = frames;
            }
            self.chans[ci].buf.trim(keep);
        }
        self.n_proc += x.len() as i64;
    }

    pub(super) fn signal_time(&self, ci: usize, f: &RxFrame) -> f64 {
        let c = &self.chans[ci];
        (c.base as f64 + f.start_sample * c.ch.decim() as f64 - c.ch.delay_in()) / self.cfg.rate
    }

    pub(super) fn on_frame(&mut self, ci: usize, di: usize, f: &RxFrame, out: &mut RxOutput) {
        self.n_frames += 1;
        let t = self.signal_time(ci, f);
        let crc_bad = f.hdr.crc && !f.crc_ok;
        if crc_bad {
            self.n_crc_bad += 1;
            return;
        }
        let set = self.chans[ci].decs[di].set.clone();
        let freq = self.chans[ci].freq_hz + f.cfo_hz;
        let p: Packet = match self.cfg.proto {
            Proto::Meshtastic => self.keys.decode_meshtastic(&f.payload),
            Proto::MeshCore => self.keys.decode_meshcore(&f.payload),
            Proto::LoraAprs => proto::decode_lora_aprs(&f.payload),
            Proto::MeshCom => proto::decode_meshcom(&f.payload),
            Proto::Lorawan => proto::decode_lorawan(&f.payload),
        };
        self.last_snr = Some(f.snr_db as f32);
        self.last_level = f.level_db as f32;
        if !p.ok {
            return;
        }
        self.n_good += 1;
        self.last_good_t = t;
        let pn = self.cfg.proto.name();
        let mut summary = p.kind.clone();
        if !p.from.is_empty() {
            summary += &format!(" {}", p.from);
            if !p.to.is_empty() && p.to != "^all" {
                summary += &format!(" > {}", p.to);
            }
        }
        if !p.detail.is_empty() {
            summary += &format!(": {}", p.detail);
        } else if !p.note.is_empty() {
            summary += &format!(" ({})", p.note);
        }
        let mut d = Decode::new(self.cfg.id, summary)
            .field("protocol", pn)
            .field("setting", &set.name)
            .field("frequency MHz", format!("{:.4}", freq / 1e6))
            .field("SF", set.sf)
            .field("bandwidth kHz", set.bw_hz / 1e3)
            .field("CR", format!("4/{}", f.hdr.cr))
            .field("SNR dB", format!("{:.1}", f.snr_db))
            .field("carrier offset Hz", format!("{:.0}", f.cfo_hz))
            .field("time s", format!("{t:.3}"))
            .field("type", &p.kind)
            .field("bytes", f.payload.len());
        for (k, v) in [
            ("from", &p.from),
            ("to", &p.to),
            ("channel", &p.channel),
            ("note", &p.note),
            ("detail", &p.detail),
        ] {
            if !v.is_empty() {
                d = d.field(k, v);
            }
        }
        if p.hops >= 0 {
            d = d.field("hops", p.hops);
        }
        if !f.crc_ok {
            d = d.field("CRC", "none");
        }
        d = d.field("decrypted", p.decrypted);
        // the role that the sender gives in its node information (the mesh census of the Insights uses it)
        if let Some(n) = p.nodes.iter().find(|n| n.id == p.from && !n.role.is_empty()) {
            d = d.field("role", &n.role);
        }
        for (k, v) in &p.fields {
            d = d.field(k.as_str(), v);
        }
        if let Some((la, lo)) = p.position {
            d = d.at(la, lo);
        }
        out.decodes.push(d);
        self.update_tables(t, f, &p);
    }
}
