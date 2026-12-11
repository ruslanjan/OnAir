// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl TimeRx {
    pub(super) fn read_second(&mut self, s: f64) {
        let sym = self.classify(s);
        self.syms.push_back(sym);
        if self.syms.len() > 120 {
            self.syms.pop_front();
        }
        self.sec_count += 1;
        let n = self.st.frame_len();
        if self.syms.len() < n {
            return;
        }
        let frame: Vec<u8> = self
            .syms
            .iter()
            .skip(self.syms.len() - n)
            .copied()
            .collect();
        let Some(f) = decode_minute(self.st, &frame, self.hint()) else {
            return;
        };
        self.anchor = Some((self.sec_count - n as i64, f.utc_minute));
        if f.utc_minute == self.last_utc {
            return;
        }
        self.last_utc = f.utc_minute;
        self.frames_ok += 1;
        let text = fields_text(&f, self.st);
        self.last_text = format!("{}: {text}", self.st.name());
        let line: String = frame.iter().map(|&s| sym_char(s, self.st)).collect();
        let (lat, lon) = self.st.site(false);
        let mut d = Decode::new(ID, self.last_text.clone())
            .field("Station", self.st.name())
            .field("Time", text)
            .field(
                "UTC",
                fmt_unix(
                    f.utc_minute
                        + if matches!(self.st, Station::Dcf77 | Station::Msf) {
                            60
                        } else {
                            0
                        },
                ),
            )
            .field("Day of year", f.doy)
            .field(
                "Weekday",
                [
                    "",
                    "Monday",
                    "Tuesday",
                    "Wednesday",
                    "Thursday",
                    "Friday",
                    "Saturday",
                    "Sunday",
                ][f.weekday.clamp(0, 7) as usize],
            );
        if f.dst >= 0 {
            d = d.field("Summer time", if f.dst == 1 { "yes" } else { "no" });
        }
        if f.dst_code >= 0 {
            d = d.field(
                "DST code",
                [
                    "standard time",
                    "DST ends today",
                    "DST begins today",
                    "DST in effect",
                ][f.dst_code.clamp(0, 3) as usize],
            );
        }
        if f.dst_announce {
            d = d.field("Summer time change", "announced for the next hour");
        }
        if f.leap_announce {
            d = d.field(
                "Leap second",
                if f.leap_sign < 0 {
                    "announced (negative)"
                } else {
                    "announced"
                },
            );
        }
        if let Some(du) = f.dut1 {
            d = d.field("DUT1", format!("{:+.1} s", f64::from(du) / 10.0));
        }
        if f.call_bit {
            d = d.field("Call bit", "set");
        }
        d = d
            .field("Symbols", line)
            .field("SNR", format!("{:.0} dB", self.snr_db))
            .at(lat, lon);
        self.pending.push(d);
    }
}

pub(super) fn fmt_unix(t: i64) -> String {
    let c = civil(t);
    format!(
        "{:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z",
        c.y, c.mo, c.d, c.h, c.mi, c.s
    )
}

impl Receiver for TimeRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            self.sample(clean(x));
        }
        out.decodes.append(&mut self.pending);
    }

    fn status(&self) -> RxStatus {
        let text = if !self.locked {
            format!("{}: looking for the seconds", self.st.name())
        } else if let Some((c0, utc)) = self.anchor {
            let now = utc + (self.sec_count - c0);
            let tail: String = self
                .syms
                .iter()
                .skip(self.syms.len().saturating_sub(20))
                .map(|&s| sym_char(s, self.st))
                .collect();
            format!(
                "{} {} UTC  {tail}",
                self.st.name(),
                fmt_unix(now)[..19].replace('T', " ")
            )
        } else {
            let tail: String = self
                .syms
                .iter()
                .skip(self.syms.len().saturating_sub(20))
                .map(|&s| sym_char(s, self.st))
                .collect();
            format!(
                "{}: seconds locked, waiting for a whole minute  {tail}",
                self.st.name()
            )
        };
        RxStatus {
            locked: self.locked,
            level_db: self.level_db,
            snr_db: self.locked.then_some(self.snr_db),
            text,
            decodes: self.frames_ok,
        }
    }

    fn reset(&mut self) {
        self.restart();
    }

    fn params(&self) -> Vec<Param> {
        let mut names = vec!["auto"];
        names.extend(Station::ALL.iter().map(|s| s.name()));
        vec![Param::choice(
            "station",
            "Station",
            self.req.map_or("auto", |s| s.name()),
            &names,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "station" {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        }
        self.req = if value == "auto" {
            None
        } else {
            Some(
                Station::from_name(value)
                    .ok_or_else(|| Error::Format(format!("unknown station {value}")))?,
            )
        };
        self.restart();
        Ok(())
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        self.dial_hz = if f.is_finite() { f } else { 0.0 };
        if self.resolve() != self.st {
            self.restart();
        }
    }
}
