// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Events of the slots, the slot that plays and the table.

use super::*;

impl ChvRx {
    pub(super) fn event_decode(
        &mut self,
        key: Option<usize>,
        label: &str,
        mhz: f64,
        born_s: f64,
        e: ChanEvent,
    ) {
        let sname = self.svc.name();
        let d = match e {
            ChanEvent::Call {
                start_s,
                dur_s,
                peak_db,
                mean_db,
                demod,
                tone,
            } => {
                if dur_s < 0.2 {
                    return;
                }
                let tl = tone_label(&tone);
                if let Some(st) = key.and_then(|k| self.stats.get_mut(k)) {
                    st.calls += 1;
                    st.total_s += dur_s;
                    st.peak_db = if st.calls == 1 {
                        peak_db
                    } else {
                        st.peak_db.max(peak_db)
                    };
                    if !tl.is_empty() {
                        st.last_tone = tl.clone();
                    }
                }
                let summary = format!(
                    "{sname} {label} ({mhz:.4} MHz, {}{}{}): {dur_s:.1} s, peak {peak_db:.0} dB",
                    demod.name(),
                    if tl.is_empty() { "" } else { ", tone " },
                    tl
                );
                Decode::new(self.id, summary)
                    .field("type", "call")
                    .field("channel", label)
                    .field("mhz", format!("{mhz:.5}"))
                    .field("demod", demod.name())
                    .field("start_s", format!("{:.2}", born_s + start_s))
                    .field("duration_s", format!("{dur_s:.2}"))
                    .field("peak_db", format!("{peak_db:.1}"))
                    .field("mean_db", format!("{mean_db:.1}"))
                    .field("tone", tl)
            }
            ChanEvent::Mdc(p) => Decode::new(
                self.id,
                format!(
                    "MDC-1200 {mhz:.4} MHz: unit {:04X}, {}",
                    p.unit,
                    p.op_text()
                ),
            )
            .field("type", "mdc1200")
            .field("mhz", format!("{mhz:.5}"))
            .field("unit", format!("{:04X}", p.unit))
            .field("op", format!("{:02X}", p.op))
            .field("arg", format!("{:02X}", p.arg))
            .field("double", p.dbl)
            .field(
                "extra",
                format!(
                    "{:02X}{:02X}{:02X}{:02X}",
                    p.extra[0], p.extra[1], p.extra[2], p.extra[3]
                ),
            ),
            ChanEvent::Fsync(m) => Decode::new(
                self.id,
                format!(
                    "FleetSync {mhz:.4} MHz: fleet {} unit {}{}",
                    m.fleet,
                    m.unit,
                    if m.fs2 { " (FleetSync II)" } else { "" }
                ),
            )
            .field("type", "fleetsync")
            .field("mhz", format!("{mhz:.5}"))
            .field("fleet", m.fleet)
            .field("unit", m.unit)
            .field("fleetsync2", m.fs2)
            .field("word1", format!("{:08X}", m.word1))
            .field("word2", format!("{:08X}", m.word2)),
        };
        self.decodes += 1;
        self.pending_decodes.push(d);
    }

    pub(super) fn drain_events(&mut self) {
        let mut evs = Vec::new();
        for s in &mut self.slots {
            if let Some(rx) = &mut s.rx {
                for e in rx.events.drain(..) {
                    evs.push((s.key, s.label.clone(), s.mhz, s.born_s, e));
                }
            }
        }
        for (k, l, m, b, e) in evs {
            self.event_decode(k, &l, m, b, e);
        }
    }

    /// The key of the channel to play: the one picked, else the strongest open one (sticky).
    pub(super) fn decide_play(&mut self) -> Option<usize> {
        if self.is_mic() {
            return self
                .slots
                .iter()
                .enumerate()
                .filter(|(_, s)| s.active)
                .map(|(i, _)| i)
                .next();
        }
        let now = self.samples as f64 / self.rate;
        let open: Vec<(usize, f64)> = self
            .slots
            .iter()
            .enumerate()
            .filter_map(|(i, s)| s.rx.as_ref().filter(|r| r.open).map(|r| (i, r.level_db)))
            .collect();
        if let Some(k) = self.listen {
            return self.slots.iter().position(|s| s.key == Some(k));
        }
        let best = open.iter().copied().max_by(|a, b| a.1.total_cmp(&b.1));
        let cell_of = |i: usize| self.slots[i].cell;
        let cur = self
            .auto_key
            .and_then(|c| self.slots.iter().position(|s| s.cell == c));
        let cur_open = cur.and_then(|i| open.iter().find(|o| o.0 == i).copied());
        if let Some((ci, lvl)) = cur_open {
            self.last_auto_open = now;
            if let Some((bi, bl)) = best
                && bl > lvl + 6.0
            {
                self.auto_key = Some(cell_of(bi));
                return Some(bi);
            }
            return Some(ci);
        }
        if cur.is_none() || now - self.last_auto_open >= 1.0 {
            self.auto_key = best.map(|b| cell_of(b.0));
            if best.is_some() {
                self.last_auto_open = now;
            }
            return best.map(|b| b.0);
        }
        cur
    }

    pub(super) fn chunk(&mut self) {
        let n = self.n;
        // the spectrum
        for i in 0..n {
            self.fbuf[i] = self.pend[i] * self.win[i];
        }
        self.fft
            .process_with_scratch(&mut self.fbuf, &mut self.scratch);
        for (a, x) in self.acc.iter_mut().zip(&self.fbuf) {
            *a += x.norm_sqr() as f64;
        }
        self.acc_frames += 1;
        if self.acc_frames >= self.avg_frames {
            self.update_cells();
            self.acc.iter_mut().for_each(|a| *a = 0.0);
            self.acc_frames = 0;
        }
        // the carriers
        let x: Vec<Complex32> = self.pend[..n].to_vec();
        for s in &mut self.slots {
            if let Some(rx) = &mut s.rx {
                rx.set_finder(s.active);
                rx.squelch = self.squelch;
                rx.deemph = self.deemph;
                rx.demod_override = self.demod_override;
            }
            if let Some(m) = &mut s.mic {
                m.active = s.active;
                m.snr_db = self.cells[s.cell].snr_db;
            }
            feed_slot(s, &x);
        }
        self.samples += n as u64;
        // the history for the pre-roll
        for &v in &x {
            if self.hist.len() >= self.hist_cap {
                self.hist.pop_front();
            }
            self.hist.push_back(v);
        }
        self.drain_events();
        // microphones: one decode per candidate once it was measured
        for i in 0..self.slots.len() {
            let s = &self.slots[i];
            if let Some(m) = &s.mic
                && !s.mic_reported
                && m.dev_khz > 0.0
            {
                let mhz = (self.centre_hz + self.cells[s.cell].off + m.mean_hz) / 1e6;
                let band = mic_band_at(mhz, self.region)
                    .map(|b| b.name)
                    .unwrap_or("outside the microphone bands");
                let d = Decode::new(
                    self.id,
                    format!(
                        "Wireless mic candidate {mhz:.4} MHz: {}, deviation {:.0} kHz, {band}",
                        if m.fm_like {
                            "analog FM"
                        } else {
                            "not analog FM"
                        },
                        m.dev_khz
                    ),
                )
                .field("type", "mic")
                .field("mhz", format!("{mhz:.4}"))
                .field("fm", m.fm_like)
                .field("deviation_khz", format!("{:.1}", m.dev_khz))
                .field("snr_db", format!("{:.1}", self.cells[s.cell].snr_db))
                .field("band", band);
                self.pending_decodes.push(d);
                self.decodes += 1;
                self.slots[i].mic_reported = true;
            }
        }
        // the sound
        let play = self.decide_play();
        let mut got = false;
        for (i, s) in self.slots.iter_mut().enumerate() {
            let a: &mut Vec<f32> = match (&mut s.rx, &mut s.mic) {
                (Some(r), _) => &mut r.audio,
                (_, Some(m)) => &mut m.audio,
                _ => continue,
            };
            if Some(i) == play {
                self.audio.extend_from_slice(a);
                got = true;
            }
            a.clear();
        }
        self.audio_frac += n as f64 * RATE / self.rate;
        let due = self.audio_frac.floor();
        self.audio_frac -= due;
        if !got {
            self.audio.extend(std::iter::repeat_n(0.0, due as usize));
        }
        if self.audio.len() > 48_000 * 2 {
            let cut = self.audio.len() - 48_000;
            self.audio.drain(..cut);
        }
    }

    pub(super) fn table(&self) -> TableOut {
        if self.is_mic() {
            let mut rows: Vec<(f64, Vec<String>)> = self
                .slots
                .iter()
                .filter_map(|s| {
                    let m = s.mic.as_ref()?;
                    let mhz = (self.centre_hz + self.cells[s.cell].off + m.mean_hz) / 1e6;
                    let c = &self.cells[s.cell];
                    Some((
                        mhz,
                        vec![
                            format!("{mhz:.4}"),
                            mic_band_at(mhz, self.region)
                                .map(|b| b.name)
                                .unwrap_or("")
                                .to_owned(),
                            format!("{:.0}", c.level_db),
                            format!("{:.0}", c.snr_db),
                            format!("{:.0}", m.dev_khz),
                            if m.fm_like { "FM" } else { "-" }.to_owned(),
                            if s.active { "on" } else { "gone" }.to_owned(),
                        ],
                    ))
                })
                .collect();
            rows.sort_by(|a, b| a.0.total_cmp(&b.0));
            return TableOut {
                key: "mics".into(),
                title: "Wireless microphone candidates".into(),
                columns: [
                    "MHz",
                    "Band",
                    "Level dB",
                    "SNR dB",
                    "Deviation kHz",
                    "Analog FM",
                    "State",
                ]
                .map(String::from)
                .to_vec(),
                rows: rows.into_iter().map(|r| r.1).collect(),
            };
        }
        let mut rows = Vec::new();
        let row = |label: &str, mhz: f64, s: Option<&Slot>, st: Option<&Stat>| -> Vec<String> {
            let rx = s.and_then(|s| s.rx.as_ref());
            let open = rx.is_some_and(|r| r.open);
            vec![
                label.to_owned(),
                format!("{mhz:.5}"),
                rx.map(|r| r.cur.name()).unwrap_or("").to_owned(),
                if open {
                    "open".into()
                } else if s.is_some_and(|s| s.active) {
                    "carrier".into()
                } else {
                    String::new()
                },
                s.map(|s| format!("{:.0}", self.cells[s.cell].level_db))
                    .unwrap_or_default(),
                rx.map(|r| tone_label(&r.tone()))
                    .filter(|t| !t.is_empty())
                    .or_else(|| st.map(|s| s.last_tone.clone()))
                    .unwrap_or_default(),
                st.map(|s| s.calls.to_string()).unwrap_or_default(),
                st.map(|s| format!("{:.1}", s.total_s)).unwrap_or_default(),
            ]
        };
        if !self.svc.is_id() {
            for (k, c) in self.plan.iter().enumerate() {
                let s = self.slots.iter().find(|s| s.key == Some(k));
                rows.push(row(&c.label, c.mhz, s, self.stats.get(k)));
            }
        }
        for s in self.slots.iter().filter(|s| s.key.is_none()) {
            rows.push(row(&s.label, s.mhz, Some(s), None));
        }
        TableOut {
            key: "channels".into(),
            title: format!("{} channels", self.svc.name()),
            columns: [
                "Channel", "MHz", "Demod", "State", "Level dB", "Tone", "Calls", "Time s",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        }
    }
}
