// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl CdrReceiver {
    pub(super) fn apply_smct(&mut self, t: Smct) {
        for f in &t.frames {
            for (i, &id) in f.services.iter().enumerate() {
                if !self.svc.contains_key(&id) {
                    if self.svc.len() >= 64 {
                        continue;
                    }
                    self.svc_order.push(id);
                    self.out_log.push(format!(
                        "CDR: service {id:04X} in multiplex frame {}",
                        f.smf_id
                    ));
                }
                let s = self.svc.entry(id).or_default();
                s.id = id;
                s.smf_id = f.smf_id;
                s.sub_index = i;
            }
        }
        self.smct = Some(t);
    }

    pub(super) fn apply_service_frame(&mut self, sf: &ServiceFrame) {
        let Some(smct) = &self.smct else { return };
        let Some(e) = smct
            .frames
            .iter()
            .find(|f| f.smf_id == sf.h.smf_id)
            .cloned()
        else {
            return;
        };
        for (i, ps) in sf.subs.iter().enumerate().take(e.services.len()) {
            let id = e.services[i];
            let Some(s) = self.svc.get_mut(&id) else {
                continue;
            };
            if !ps.header_ok {
                s.sub_bad += 1;
                continue;
            }
            s.sub_ok += 1;
            s.seen = true;
            s.audio = ps.sf.has_audio;
            s.data = ps.sf.has_data;
            s.kbps = ps.len as f64 * 8.0 / 0.64 / 1000.0;
            s.streams = ps.sf.streams.clone();
            s.audio_units = ps.sf.audio.len();
            s.units_total += ps.sf.audio.len() as u64;
            s.audio_bytes = ps.sf.audio.iter().map(|u| u.data.len()).sum();
            s.data_bytes = ps.sf.data.iter().map(|u| u.data.len()).sum();
            let mut texts = Vec::new();
            for u in &ps.sf.data {
                if !s.data_types.contains(&u.utype) && s.data_types.len() < 16 {
                    s.data_types.push(u.utype);
                }
                if u.utype == 160
                    && let Some(t) = printable_text(&u.data)
                    && t != s.text
                {
                    s.text = t.clone();
                    texts.push(t);
                }
            }
            for t in texts {
                self.out_decodes.push(
                    Decode::new(ID, format!("Service {id:04X} text: {t}"))
                        .field("type", "data broadcast text")
                        .field("service", format!("{id:04X}"))
                        .field("text", &t),
                );
                self.decodes += 1;
                self.out_log.push(format!("CDR text: {t}"));
            }
            self.service_decode(id);
        }
    }

    /// One decode per service, and again when its description changes.
    pub(super) fn service_decode(&mut self, id: u16) {
        let Some(s) = self.svc.get(&id) else { return };
        let mut what = Vec::new();
        if s.audio {
            for st in &s.streams {
                let mut a = String::from("audio");
                let sr = sample_rate_hz(st.sample_rate_code);
                if sr > 0 {
                    a += &format!(" {} kHz", sr as f64 / 1000.0);
                }
                if st.channels_code > 0 {
                    a += &format!(" {}", channels_text(st.channels_code));
                }
                if st.rate100 >= 0 {
                    a += &format!(" {:.1} kbit/s", st.rate100 as f64 / 10.0);
                }
                if !st.language.is_empty() {
                    a += &format!(" ({})", st.language);
                }
                what.push(a);
            }
        }
        if s.data {
            what.push(format!(
                "data ({})",
                s.data_types
                    .iter()
                    .map(|&t| data_unit_type_text(t))
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        let summary = format!("CDR service {id:04X}: {}", what.join("; "));
        if self.reported_services.get(&id) == Some(&summary) {
            return;
        }
        self.reported_services.insert(id, summary.clone());
        let mut d = Decode::new(ID, summary)
            .field("type", "service")
            .field("service", format!("{id:04X}"))
            .field("multiplex frame", s.smf_id)
            .field("sub-frame", s.sub_index);
        if s.audio {
            d = d
                .field("audio units per logical frame", s.audio_units)
                .field("audio codec", "DRA+ (not decoded: the units are counted)");
        }
        self.out_decodes.push(d);
        self.decodes += 1;
    }

    pub(super) fn work(&mut self) {
        if !self.locked {
            self.run_search();
        }
        while self.locked {
            let Some(lay) = self.lay.clone() else { break };
            let need = self.bs.round() as i64 + SUBFRAME_LEN as i64 + 2048;
            if self.buf_end() < need {
                break;
            }
            if (self.bs.round() as i64) + ((lay.tp.tbcp / 2) as i64) < self.buf0 {
                let slip = self.buf0 - (self.bs.round() as i64 + (lay.tp.tbcp / 2) as i64);
                if slip > SUBFRAME_LEN as i64 * 2 {
                    self.unlock("timing");
                    break;
                }
                self.bs = self.buf0 as f64 + (lay.tp.tbcp / 2) as f64 + 64.0;
                continue;
            }
            self.process_subframe();
            if !self.cfo.is_finite() || !self.bs.is_finite() {
                self.unlock("numeric error");
                break;
            }
            let si_lim = if self.si_seen {
                STALL_SI
            } else if self.probation {
                PROBATION_SI
            } else {
                FIRST_SI
            };
            if self.bad_beacons >= 12
                || self.bad_run >= 4
                || self.bad_si >= if self.si_seen { 24 } else { 12 }
                || self.no_si_run >= si_lim
                || self.no_data_run >= STALL_DATA
            {
                let why = if self.bad_beacons >= 12 || self.bad_run >= 4 {
                    "no beacon"
                } else if self.no_data_run >= STALL_DATA {
                    "no data"
                } else {
                    "no system information"
                };
                self.unlock(why);
                break;
            }
        }
        // keep what the next step still needs
        let mut keep = if self.locked {
            self.bs.round() as i64 - 4096
        } else {
            let p = self
                .pending
                .iter()
                .map(|c| c.d_start)
                .min()
                .unwrap_or(self.search_next);
            (self.search_next - SEARCH_HOP as i64).min(p) - 4096
        };
        for c in &self.pending {
            keep = keep.min(c.d_start - 4096);
        }
        let drop = (keep - self.buf0).min(self.buf.len() as i64);
        if drop > 65536 {
            self.buf.drain(..drop as usize);
            self.buf0 += drop;
        }
        // never more than about 2 s of samples (a stuck search must not grow without bound)
        let max = 2 * RATE as usize;
        if self.buf.len() > max {
            let d = self.buf.len() - max;
            self.buf.drain(..d);
            self.buf0 += d as i64;
            if !self.locked && self.search_next < self.buf0 {
                self.start_search(self.buf0);
            }
        }
    }

    pub(super) fn report(&mut self, out: &mut RxOutput) {
        let t = &mut self.tel;
        t.level_db = if self.n_power > 0 {
            (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.power = 0.0;
        self.n_power = 0;
        t.cfo_hz = if self.mirror { -self.cfo } else { self.cfo };
        if !self.locked {
            t.state = 0;
        }
        let services = self.services();
        let rows: Vec<Vec<String>> = services
            .iter()
            .map(|s| {
                let st = s.streams.first();
                vec![
                    format!("{:04X}", s.id),
                    if s.audio {
                        "audio".into()
                    } else if s.data {
                        "data".into()
                    } else {
                        "-".into()
                    },
                    format!("{:.1}", s.kbps),
                    st.map(|a| sample_rate_hz(a.sample_rate_code))
                        .filter(|&r| r > 0)
                        .map(|r| format!("{} kHz", r as f64 / 1000.0))
                        .unwrap_or_default(),
                    st.map(|a| channels_text(a.channels_code).to_string())
                        .unwrap_or_default(),
                    format!("{}", s.units_total),
                    s.text.clone(),
                    format!("{} / {}", s.sub_ok, s.sub_bad),
                ]
            })
            .collect();
        let sig = format!("{rows:?}");
        if sig != self.tables_sig {
            self.tables_sig = sig;
            let cols = [
                "Service",
                "Kind",
                "kbit/s",
                "Sample rate",
                "Channels",
                "Audio units",
                "Text",
                "Sub-frames ok / bad",
            ];
            out.tables.push(TableOut {
                key: "cdr_services".into(),
                title: "CDR services".into(),
                columns: cols.iter().map(|s| s.to_string()).collect(),
                rows,
            });
        }
        let t = &self.tel;
        if t.state > 0 {
            let si = t.si;
            let mut rows = vec![
                vec!["Transmission mode".into(), t.tm.to_string()],
                vec![
                    "Spectrum mode".into(),
                    format!("{} ({})", t.sm, spectrum_mode(t.sm).map_or("", |s| s.text)),
                ],
                vec!["SNR (dB)".into(), format!("{:.1}", t.snr_db)],
                vec!["Carrier offset (Hz)".into(), format!("{:.1}", t.cfo_hz)],
                vec![
                    "Sample clock (ppm)".into(),
                    format!("{:.1}", t.timing_drift_ppm),
                ],
                vec![
                    "System information ok / bad".into(),
                    format!("{} / {}", t.si_ok, t.si_bad),
                ],
                vec![
                    "Service description ok / bad".into(),
                    format!("{} / {}", t.sdc_ok, t.sdc_bad),
                ],
                vec![
                    "LDPC code words ok / bad".into(),
                    format!("{} / {}", t.blocks_ok, t.blocks_bad),
                ],
                vec![
                    "LDPC iterations".into(),
                    format!("{:.1}", t.ldpc_iterations),
                ],
                vec![
                    "Multiplex frames ok / bad".into(),
                    format!("{} / {}", t.mux_ok, t.mux_bad),
                ],
                vec![
                    "Spectrum mirrored".into(),
                    if t.mirrored {
                        "yes".into()
                    } else {
                        "no".into()
                    },
                ],
            ];
            if let Some(si) = si {
                rows.push(vec![
                    "Service data".into(),
                    format!(
                        "{}, LDPC rate {}",
                        mod_text(si.msd_mod as i32),
                        rate_text(si.rate_hi as i32)
                    ),
                ]);
                rows.push(vec![
                    "Service description".into(),
                    mod_text(si.sdi_mod as i32).to_string(),
                ]);
                rows.push(vec!["Sub-frame allocation".into(), si.alloc.to_string()]);
            }
            for n in &t.notes {
                rows.push(vec!["Note".into(), n.clone()]);
            }
            out.tables.push(TableOut {
                key: "cdr_signal".into(),
                title: "CDR signal".into(),
                columns: vec![String::new(), String::new()],
                rows,
            });
        }
    }

    pub(super) fn piece(&mut self, x: &[C], out: &mut RxOutput) {
        let start = self.buf.len();
        for &v in x {
            let v = clean(v);
            self.power += v.norm_sqr() as f64;
            self.buf.push(v);
        }
        self.n_power += x.len() as u64;
        self.n_in += x.len() as i64;
        // the analogue FM programme in the middle of the hybrid modes (or of a plain FM station while searching)
        let hybrid = self.lay.as_ref().is_some_and(|l| l.spec.inner_khz > 0);
        if self.analog_on && (hybrid || !self.locked) {
            self.a_rs.process(&self.buf[start..], &mut self.a_bb);
            if self.mirror {
                for v in self.a_bb.iter_mut() {
                    *v = v.conj();
                }
            }
            self.a_fm.process(&self.a_bb, &mut self.a_x);
            self.a_de.process_in_place(&mut self.a_x);
            self.a_out.process(&self.a_x, &mut self.a_y);
            self.pcm
                .extend(self.a_y.iter().map(|v| (v * 0.8).clamp(-1.0, 1.0)));
        }
        self.work();
        while self.n_in >= self.next_report {
            self.next_report += (0.25 * RATE) as i64;
            self.report(out);
        }
    }

    pub(super) fn clear(&mut self) {
        let a = self.analog_on;
        *self = Self::new();
        self.analog_on = a;
    }
}

impl Receiver for CdrReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let k = (PIECE - self.inbuf.len()).min(iq.len() - i);
            self.inbuf.extend_from_slice(&iq[i..i + k]);
            i += k;
            if self.inbuf.len() == PIECE {
                let b = std::mem::take(&mut self.inbuf);
                self.piece(&b, out);
                self.inbuf = b;
                self.inbuf.clear();
            }
        }
        out.decodes.append(&mut self.out_decodes);
        for l in self.out_log.drain(..) {
            out.text.push(TextOut {
                channel: "log".into(),
                text: l + "\n",
            });
        }
        if !self.pcm.is_empty() {
            push_audio(out, 48_000, 1, &self.pcm);
            self.pcm.clear();
        }
    }

    fn status(&self) -> RxStatus {
        let t = &self.tel;
        let text = if t.state == 0 {
            format!("CDR: searching, level {:.1} dBFS", t.level_db)
        } else {
            format!(
                "CDR: {}, mode {}, spectrum {}, SNR {:.1} dB, {} services, LDPC {} ok {} bad",
                state_text(t.state),
                t.tm,
                t.sm,
                t.snr_db,
                self.svc.len(),
                t.blocks_ok,
                t.blocks_bad
            )
        };
        RxStatus {
            locked: t.state >= 2,
            level_db: t.level_db,
            snr_db: (t.state >= 1).then_some(t.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "analog",
            "Analogue FM programme (hybrid modes)",
            self.analog_on,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "analog" => {
                Param::bool("analog", "", false).kind.check(value)?;
                self.analog_on = value == "true";
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
