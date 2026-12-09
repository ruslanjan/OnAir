// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mode S uplink receiver (C++ `uplink_rx.cpp`): the interrogations ground radars and ACAS aircraft send on 1030 MHz.
//
// Pulses are cut from the envelope (runs over a threshold 3.5 sigma over the noise, short dips merged, edges at half
// amplitude), then grouped from each candidate P1:
// * Mode A/C: P3 8 us (A) or 21 us (C) after P1 at the same level; P2 2 us after P1 is the sidelobe suppression
//   pulse: none or well below P1 is the main beam, P2 at P1 or above a sidelobe. A P4 2 us after P3 makes it an
//   intermode all-call (1.6 us: A/C/S, 0.8 us: A/C only).
// * Mode S: P2 2 us after P1 at P1's level, then P6 from 3.5 us, 16.25 or 30.25 us long. The sync phase reversal
//   1.25 us into P6 is found to a fraction of a sample, every 0.25 us chip after it is compared in phase with the
//   one before (DPSK, 4 Mchip/s) with the carrier offset taken out (squared chip products), 56 or 112 bits. A P5
//   over the sync reversal (sidelobe) hides it: counted, not decoded.

use super::*;

impl UplinkRx {
    pub(super) fn hit(&mut self, key: i32, sec: f64, level: f32, main_beam: bool, what: i32) {
        let s = self.ints.entry(key).or_default();
        let p = &mut s.pub_;
        if p.count == 0 {
            p.ii = -1;
            p.si = -1;
            p.level_db = -200.0;
            if (0..100).contains(&key) {
                p.ii = key;
            } else if key >= 100 {
                p.si = key - 100;
            }
            p.kind = match key {
                -1 => 1,
                -3 => 2,
                _ => 0,
            };
            let line = match key {
                -1 => "Mode A/C interrogations".to_owned(),
                -3 => "intermode all-calls".to_owned(),
                _ => format!("interrogator {}", key_text(key)),
            };
            self.out_text.push_str(&format!("{sec:.3} heard {line}\n"));
        }
        p.count += 1;
        match what {
            0 => p.all_calls += 1,
            1 => p.roll_calls += 1,
            2 => p.mode_a += 1,
            3 => p.mode_c += 1,
            _ => p.intermode += 1,
        }
        p.last_sec = sec;
        s.recent.push_back(sec);
        while s.recent.front().is_some_and(|&t| t < sec - 10.0) {
            s.recent.pop_front();
        }
        if !main_beam {
            s.pub_.sidelobe += 1;
            return;
        }
        if level < s.pub_.level_db - 6.0 {
            return; // a roll-call to an aircraft elsewhere, a sidelobe: not our main beam
        }
        s.pub_.level_db = s.pub_.level_db.max(level);
        close_burst(s, sec);
        s.burst.push(sec);
    }

    pub(super) fn record(&mut self, e: UplinkEvent) {
        if self.keep_events && self.events.len() < 100_000 {
            self.events.push(e.clone());
        }
        let c = &mut self.counts;
        match e.kind {
            3 => {
                c.mode_s_sidelobe += 1;
                c.bad += 1;
                return;
            }
            4 => {
                c.bad += 1;
                return;
            }
            _ => {}
        }
        c.ok += 1;
        self.snr_db = e.level_db - db(self.noise_rms);
        self.last_decode = e.sec;
        if e.kind == 0 || e.kind == 1 {
            if e.kind == 1 {
                if e.p4 == 2 {
                    c.intermode_acs += 1;
                } else {
                    c.intermode_ac += 1;
                }
            } else {
                if e.ac_mode == 'A' {
                    c.mode_a += 1;
                } else {
                    c.mode_c += 1;
                }
                if e.sidelobe {
                    c.mode_ac_sidelobe += 1;
                }
            }
            let what = if e.kind == 1 {
                4
            } else if e.ac_mode == 'A' {
                2
            } else {
                3
            };
            self.hit(
                if e.kind == 1 { -3 } else { -1 },
                e.sec,
                e.level_db,
                !e.sidelobe,
                what,
            );
            return;
        }
        let Some(u) = e.msg else { return };
        c.mode_s += 1;
        c.uf[(u.uf & 31) as usize] += 1;
        self.cfo_acc += e.cfo_hz;
        self.cfo_n += 1;
        let text = msg::describe(&u);
        let key = if u.ii >= 0 {
            u.ii
        } else if u.si >= 0 {
            100 + u.si
        } else {
            -2
        };
        if key != -2 {
            self.hit(key, e.sec, e.level_db, true, if u.uf == 11 { 0 } else { 1 });
        }
        let mut d = Decode::new(
            super::super::ID,
            if u.uf == 11 {
                format!("UF11 {text}")
            } else {
                format!("UF{} {:06X}: {text}", u.uf, u.addr)
            },
        )
        .field("uf", u.uf)
        .field("time_s", format!("{:.6}", e.sec))
        .field("level_dbfs", format!("{:.1}", e.level_db))
        .field("cfo_hz", format!("{:.0}", e.cfo_hz));
        if u.uf != 11 {
            d = d.field("address", format!("{:06X}", u.addr));
        }
        let ic = msg::ic_text(&u);
        if !ic.is_empty() {
            d = d.field("interrogator", ic);
        }
        if u.bds1 > 0 {
            d = d.field("bds", msg::bds_text(u.bds1, u.bds2));
        }
        if u.ra {
            d = d
                .field("ra_from", format!("{:06X}", u.mid))
                .field("vrc", msg::vrc_text(u.vrc))
                .field("cvc", msg::cvc_text(u.cvc));
        }
        let hex: String = u.b[..u.nbits / 8]
            .iter()
            .map(|b| format!("{b:02X}"))
            .collect();
        d = d.field("hex", hex);
        self.out_decodes.push(d);
        self.push_log(format!("{:.3} UF{} {}", e.sec, u.uf, text));
        if u.uf == 11 {
            return;
        }
        if !self.acs.contains_key(&u.addr)
            && self.acs.len() >= AIRCRAFT_KEEP
            && let Some((&old, _)) = self
                .acs
                .iter()
                .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
        {
            self.acs.remove(&old);
        }
        let p = self.acs.entry(u.addr).or_default();
        if p.count == 0 {
            p.addr = u.addr;
            p.first_sec = e.sec;
        }
        p.count += 1;
        p.confirmed = p.count >= 2;
        p.uf[(u.uf & 31) as usize] += 1;
        p.last_sec = e.sec;
        p.level_db = e.level_db;
        if u.bds1 >= 0 {
            let r = if u.bds1 == 0 {
                "AICB".to_owned()
            } else {
                msg::bds_text(u.bds1, u.bds2)
            };
            if !p.registers.contains(&r) && p.registers.len() < 64 {
                p.registers.push(r);
            }
        }
        if key != -2 && !p.codes.contains(&key) {
            p.codes.push(key);
            p.interrogators = p
                .codes
                .iter()
                .map(|&c| key_text(c))
                .collect::<Vec<_>>()
                .join(", ");
        }
        if u.uf == 0 || u.uf == 16 {
            let text = if u.uf == 0 {
                format!(
                    "ACAS surveillance of {:06X}{}",
                    u.addr,
                    if u.aq != 0 { " (acquisition)" } else { "" }
                )
            } else if u.ra {
                format!(
                    "RA coordination {:06X} -> {:06X}: {}, {}",
                    u.mid,
                    u.addr,
                    msg::vrc_text(u.vrc),
                    msg::cvc_text(u.cvc)
                )
            } else {
                text
            };
            self.tcas.push_back(Tcas {
                sec: e.sec,
                uf: u.uf,
                from: if u.ra { u.mid } else { 0 },
                to: u.addr,
                text,
            });
            if self.tcas.len() > TCAS_KEEP {
                self.tcas.pop_front();
            }
        }
    }

    pub(super) fn push_log(&mut self, l: String) {
        self.out_text.push_str(&l);
        self.out_text.push('\n');
        self.log.push_back(l);
        if self.log.len() > LOG_KEEP {
            self.log.pop_front();
        }
    }
}

pub(super) fn close_burst(s: &mut IntState, now: f64) {
    let Some(&last) = s.burst.last() else { return };
    if now - last <= 0.3 {
        return;
    }
    let c = s.burst.iter().sum::<f64>() / s.burst.len() as f64;
    s.centres.push_back(c);
    if s.centres.len() > 24 {
        s.centres.pop_front();
    }
    s.pub_.bursts += 1;
    s.pub_.last_burst_sec = c;
    s.burst.clear();
    let mut dif: Vec<f64> = s
        .centres
        .iter()
        .zip(s.centres.iter().skip(1))
        .map(|(a, b)| b - a)
        .filter(|x| *x > 0.8 && *x < 30.0)
        .collect();
    if !dif.is_empty() {
        let h = dif.len() / 2;
        dif.select_nth_unstable_by(h, |a, b| a.total_cmp(b));
        s.pub_.period_sec = dif[h] as f32;
    }
}
