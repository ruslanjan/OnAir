// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SameRx {
    pub fn new() -> SameRx {
        SameRx {
            // the 520 baud tones need much less than the 9 kHz channel: a 4.5 kHz channel of their own
            fe: FmFront::new(9000.0, 17000.0, Some((4500.0, 8100.0)), 8000.0, 12000.0),
            dec: FirDecimator::with_taps(
                2,
                lowpass_taps_with(
                    ((3300.0 + 8000.0) / 2.0 / RATE) as f32,
                    ((8000.0 - 3300.0) / RATE) as f32,
                    Window::Kaiser { atten_db: 50.0 },
                ),
            ),
            a48: Vec::new(),
            dem: BitDemod::new(),
            country: Country::Us,
            st: St::Idle,
            reg: 0,
            since_ab: 100,
            pre_run: 0,
            bits_in_byte: 0,
            n_pre: 0,
            invalid_run: 0,
            cur: Vec::new(),
            n48: 0,
            burst_start: 0.0,
            group: Vec::new(),
            tn: 0,
            ts1: 0.0,
            ts2: 0.0,
            tsum: 0.0,
            tone_present: 0,
            tone_absent: 0,
            tone_on: false,
            tone_start: 0.0,
            tone_last: 0.0,
            tone_level: -200.0,
            alerts: VecDeque::new(),
            tones: 0,
            ok: 0,
            bad: 0,
            bursts: 0,
            last_alert_sec: -1e9,
            next_report: 0,
            pending: Vec::new(),
            table_due: false,
            level_db: -200.0,
        }
    }

    pub(super) fn now(&self) -> f64 {
        self.n48 as f64 / AUDIO_RATE
    }

    /// The alerts heard, oldest first.
    pub fn alerts(&self) -> impl Iterator<Item = &Alert> {
        self.alerts.iter()
    }
    /// Attention tones heard.
    pub fn tones(&self) -> u64 {
        self.tones
    }

    pub(super) fn end_burst(&mut self) {
        let raw = std::mem::take(&mut self.cur);
        self.st = St::Idle;
        self.pre_run = 0;
        self.since_ab = 100;
        self.bits_in_byte = 0;
        self.n_pre = 0;
        self.invalid_run = 0;
        self.dem.locked = false;
        if raw.len() < 4 {
            return;
        }
        let m4 = |r: &[u8]| raw.iter().zip(r).filter(|(a, b)| a == b).count();
        let (mz, mn) = (m4(b"ZCZC"), m4(b"NNNN"));
        let (bytes, eom) = if mn >= 2 && mn > mz {
            (raw[..4].to_vec(), true)
        } else if mz >= 2 {
            let mut b = trim(&raw);
            if b.is_empty() || !b.starts_with(b"ZCZC") {
                // damaged start or structure: the raw bytes without the noise at the end
                b = raw.clone();
                while b.last().is_some_and(|&c| !valid_char(c)) {
                    b.pop();
                }
            }
            (b, false)
        } else {
            return;
        };
        let b = Burst {
            bytes,
            eom,
            start: self.burst_start,
            end: self.now(),
            snr: self.fe.snr_ema as f32,
        };
        self.bursts += 1;
        if self
            .group
            .last()
            .is_some_and(|last| last.eom != b.eom || b.start - last.end > GROUP_GAP_SEC)
        {
            self.finish_group();
        }
        self.group.push(b);
        if self.group.len() >= 3 {
            self.finish_group();
        }
    }

    pub(super) fn on_byte(&mut self, c: u8) {
        if self.st == St::Pre {
            if (c ^ 0xAB).count_ones() <= 1 && self.n_pre < 40 {
                self.n_pre += 1;
                return;
            }
            self.st = St::Msg;
            self.cur.clear();
            self.invalid_run = 0;
            self.dem.locked = true;
        }
        self.cur.push(c);
        if valid_char(c) {
            self.invalid_run = 0;
        } else {
            self.invalid_run += 1;
        }
        if self.invalid_run >= 4 || self.cur.len() >= MAX_BURST {
            while self.cur.last().is_some_and(|&c| !valid_char(c)) {
                self.cur.pop();
            }
            self.end_burst();
        }
    }

    pub(super) fn on_bit(&mut self, bit: u8) {
        self.reg = (self.reg >> 1) | (bit << 7);
        if self.st == St::Idle {
            self.since_ab += 1;
            if self.reg == 0xAB {
                self.pre_run = if self.since_ab == 8 {
                    self.pre_run + 1
                } else {
                    1
                };
                self.since_ab = 0;
                if self.pre_run >= PREAMBLE_MIN {
                    self.st = St::Pre;
                    self.bits_in_byte = 0;
                    self.n_pre = self.pre_run;
                    self.burst_start = self.now() - self.pre_run as f64 * 8.0 / BAUD;
                }
            }
            return;
        }
        self.bits_in_byte += 1;
        if self.bits_in_byte == 8 {
            self.bits_in_byte = 0;
            self.on_byte(self.reg);
        }
    }

    pub(super) fn add_alert(&mut self, mut a: Alert) {
        a.time_sec = self.now();
        if a.valid {
            self.ok += 1;
        } else {
            self.bad += 1;
        }
        self.last_alert_sec = a.time_sec;
        let d = self.alert_decode(&a);
        self.pending.push(d);
        self.alerts.push_back(a);
        while self.alerts.len() > ALERTS_MAX {
            self.alerts.pop_front();
        }
        self.table_due = true;
    }

    pub(super) fn alert_decode(&self, a: &Alert) -> Decode {
        let m = &a.msg;
        if a.eom {
            return Decode::new(
                ID,
                if a.valid {
                    "End of message (NNNN)"
                } else {
                    "Damaged end of message"
                },
            )
            .field("raw", &a.raw)
            .field("repeats", format!("{} of {}", a.agreeing, a.bursts));
        }
        if !a.valid {
            return Decode::new(ID, format!("Damaged SAME header ({})", a.err))
                .field("raw", &a.raw)
                .field("error", &a.err)
                .field("repeats", a.bursts);
        }
        let ev = if m.event_name.is_empty() {
            m.event.clone()
        } else {
            m.event_name.clone()
        };
        let locs: Vec<&str> = m.locs.iter().map(|l| l.text.as_str()).collect();
        let issue =
            buf_text(|b| issue_text(current_year(), m.issue_day, m.issue_hour, m.issue_min, b));
        let purge = buf_text(|b| purge_text(m.purge_min, b));
        let mut d = Decode::new(
            ID,
            format!(
                "{} ({}) from {}: {}; valid {}, issued {}, by {}",
                ev,
                m.event,
                if m.org_name.is_empty() {
                    &m.org
                } else {
                    &m.org_name
                },
                locs.join("; "),
                purge,
                issue,
                m.callsign
            ),
        )
        .field("raw", &a.raw)
        .field(
            "originator",
            format!(
                "{} ({})",
                m.org,
                strip_nul(originator_name(m.org.as_bytes()))
            ),
        )
        .field(
            "event",
            format!(
                "{} ({})",
                m.event,
                strip_nul(event_name(m.event.as_bytes()))
            ),
        )
        .field("kind", &m.event_kind);
        for (i, l) in m.locs.iter().enumerate() {
            d = d.field(
                format!("location {}", i + 1),
                format!("{} = {}", l.code, l.text),
            );
        }
        d = d
            .field("valid_for", purge)
            .field("issued", issue)
            .field("sender", &m.callsign)
            .field("repeats", format!("{} of {} agree", a.agreeing, a.bursts))
            .field("bits_fixed", a.bits_fixed)
            .field("snr_db", format!("{:.1}", a.snr_db));
        if let Some((lat, lon)) = m.locs.iter().find_map(|l| l.pos) {
            d = d.at(lat, lon);
        }
        d
    }

    pub(super) fn finish_group(&mut self) {
        if self.group.is_empty() {
            return;
        }
        let g = std::mem::take(&mut self.group);
        let snr = g.last().map_or(0.0, |b| b.snr);
        if g[0].eom {
            let ok = g.iter().filter(|b| b.bytes == b"NNNN").count();
            let valid = ok >= 1 || g.len() >= 2;
            let a = Alert {
                msg: explain(b"NNNN", self.country),
                raw: "NNNN".into(),
                valid,
                eom: true,
                err: if valid {
                    String::new()
                } else {
                    "damaged end of message".into()
                },
                bursts: g.len(),
                agreeing: ok,
                bits_fixed: 0,
                time_sec: 0.0,
                tone_sec: 0.0,
                snr_db: snr,
            };
            self.add_alert(a);
            return;
        }
        let v: Vec<Vec<u8>> = g.iter().map(|b| b.bytes.clone()).collect();
        let (voted, fixed, agree) = vote(&v);
        let mut m = if voted.is_empty() {
            None
        } else {
            Some(explain(&voted, self.country))
        };
        let (mut raw, mut agreeing, mut bits_fixed) = (Vec::new(), 0, 0);
        if m.as_ref().is_some_and(|m| m.valid) {
            raw = voted.clone();
            agreeing = agree;
            bits_fixed = fixed;
        } else {
            // the vote did not give a message: a repeat that is whole by itself is better than nothing
            let mut found = false;
            for b in &g {
                let x = explain(&b.bytes, self.country);
                if x.valid {
                    raw = b.bytes.clone();
                    agreeing = g.iter().filter(|c| c.bytes == b.bytes).count();
                    m = Some(x);
                    found = true;
                    break;
                }
            }
            if !found {
                raw = if voted.is_empty() {
                    v.iter()
                        .max_by_key(|s| s.len())
                        .cloned()
                        .unwrap_or_default()
                } else {
                    voted
                };
                m = Some(explain(&raw, self.country));
            }
        }
        let m = m.unwrap_or_else(|| explain(&raw, self.country));
        let a = Alert {
            raw: String::from_utf8_lossy(&raw).into_owned(),
            valid: m.valid,
            eom: false,
            err: m.err.clone(),
            msg: m,
            bursts: g.len(),
            agreeing,
            bits_fixed,
            time_sec: 0.0,
            tone_sec: 0.0,
            snr_db: snr,
        };
        self.add_alert(a);
    }

    pub(super) fn tone_block(&mut self) {
        let n = TONE_BLOCK as f64;
        let p = self.ts1 * self.ts1 + self.ts2 * self.ts2
            - 2.0 * (2.0 * PI * TONE_HZ / AUDIO_RATE).cos() * self.ts1 * self.ts2;
        let msq = self.tsum / n;
        let rho = if self.tsum > 0.0 {
            2.0 * p / (n * self.tsum)
        } else {
            0.0
        };
        let present = rho > 0.5 && msq > 1e5;
        let t = self.now();
        if present {
            self.tone_absent = 0;
            self.tone_present += 1;
            if self.tone_present >= 3 && !self.tone_on {
                self.tone_on = true;
                self.tone_start = t - 3.0 * 0.05;
            }
            if self.tone_on {
                self.tone_last = t;
                self.tone_level = (10.0 * (msq / 1e12 + 1e-20).log10()) as f32;
            }
        } else {
            self.tone_present = 0;
            if self.tone_on {
                self.tone_absent += 1;
                if self.tone_absent >= 3 {
                    self.end_tone();
                }
            }
        }
        self.tn = 0;
        self.ts1 = 0.0;
        self.ts2 = 0.0;
        self.tsum = 0.0;
    }

    pub(super) fn end_tone(&mut self) {
        self.tone_on = false;
        self.tone_absent = 0;
        let dur = self.tone_last - self.tone_start;
        if dur < 0.5 {
            return;
        }
        self.tones += 1;
        // the tone follows the header within about twenty seconds: it belongs to the newest alert
        let start = self.tone_start;
        let mut of = String::new();
        if let Some(a) = self.alerts.back_mut().filter(|a| {
            !a.eom && a.tone_sec == 0.0 && start - a.time_sec < 25.0 && start >= a.time_sec - 3.0
        }) {
            a.tone_sec = dur;
            of = a.msg.event.clone();
        }
        let mut d = Decode::new(ID, format!("1050 Hz attention tone, {dur:.1} s"))
            .field("duration_s", format!("{dur:.2}"))
            .field("level_db", format!("{:.1}", self.tone_level));
        if !of.is_empty() {
            d = d.field("follows", of);
        }
        self.pending.push(d);
        self.table_due = true;
    }

    pub(super) fn table(&self) -> TableOut {
        TableOut {
            key: "same.alerts".into(),
            title: "SAME alerts (newest first)".into(),
            columns: [
                "Time s",
                "Event",
                "Originator",
                "Locations",
                "Valid for",
                "Sender",
                "Repeats",
                "Tone s",
                "Raw",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .alerts
                .iter()
                .rev()
                .map(|a| {
                    let m = &a.msg;
                    vec![
                        format!("{:.1}", a.time_sec),
                        if a.eom {
                            "end of message".into()
                        } else if !a.valid {
                            format!("damaged: {}", a.err)
                        } else {
                            format!("{} ({})", m.event_name, m.event)
                        },
                        m.org_name.clone(),
                        m.locs
                            .iter()
                            .map(|l| l.text.as_str())
                            .collect::<Vec<_>>()
                            .join("; "),
                        if a.valid && !a.eom {
                            buf_text(|b| purge_text(m.purge_min, b))
                        } else {
                            String::new()
                        },
                        m.callsign.clone(),
                        format!("{}/{}", a.agreeing, a.bursts),
                        if a.tone_sec > 0.0 {
                            format!("{:.1}", a.tone_sec)
                        } else {
                            String::new()
                        },
                        a.raw.clone(),
                    ]
                })
                .collect(),
        }
    }
}
