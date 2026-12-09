// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// HRPT / AHRPT receiver (port of core/src/hrpt/hrpt_rx.cpp). MetOp AHRPT: QPSK, the phase
// ambiguity from the encoded sync word (two hits a frame apart under one of the 8 symmetries), soft
// Viterbi, CADUs, Reed-Solomon, space packets, AVHRR lines of APID 103 / 104. NOAA HRPT: BPSK,
// Manchester chips (both chip phases tried), 60-bit sync, minor frames. In the automatic setting the
// two are tried in turn (NOAA, retired, one time in three).

use super::*;

impl HrptReceiver {
    pub(super) fn tables(&self) -> Vec<TableOut> {
        let kv = |k: &str, v: String| vec![k.to_string(), v];
        let state = [
            "searching",
            "carrier and symbols",
            "frame sync",
            "frames good",
        ][self.state() as usize];
        let mut rows = vec![
            kv("state", state.into()),
            kv(
                "link",
                format!(
                    "{}{}",
                    self.var.name(),
                    if self.setting.is_none() {
                        " (automatic)"
                    } else {
                        ""
                    }
                ),
            ),
            kv(
                "satellite",
                match (self.sat, self.scid) {
                    (Some(s), Some(id)) => format!("{s} (spacecraft {id})"),
                    (None, Some(id)) => format!("unknown (spacecraft {id})"),
                    _ => "-".into(),
                },
            ),
            kv(
                "symbol rate",
                format!("{:.4} Msym/s", self.var.symbol_rate() / 1e6),
            ),
            kv(
                "carrier offset",
                format!("{:+.0} Hz", self.dem.current_cfo()),
            ),
            kv("Es/N0", format!("{:.1} dB", self.dem.snr_db())),
            kv("carrier lock", format!("{:.2}", self.dem.carrier_lock)),
            kv(
                "ambiguity",
                match self.var {
                    Variant::Metop if self.search_lock => format!("{}", self.xt),
                    Variant::Noaa => self
                        .def_use
                        .map(|p| format!("Manchester phase {p}"))
                        .unwrap_or_else(|| "-".into()),
                    _ => "searching".into(),
                },
            ),
            kv("sync words", self.asm_hits.to_string()),
            kv("frames good", self.frames_ok.to_string()),
            kv("frames failed", self.frames_bad.to_string()),
            kv("RS bytes corrected", self.rs_corrected.to_string()),
            kv(
                "packets",
                format!("{} ({} lost)", self.packets, self.packets_lost),
            ),
            kv("AVHRR lines", self.lines.to_string()),
        ];
        if let Some(ms) = self.onboard_ms {
            let s = ms / 1000;
            rows.push(kv(
                "on board",
                format!("{:02}:{:02}:{:02}", s / 3600 % 24, s / 60 % 60, s % 60),
            ));
        }
        let link = TableOut {
            key: "hrpt_link".into(),
            title: "HRPT / AHRPT link".into(),
            columns: vec!["item".into(), "value".into()],
            rows,
        };
        let mut srows = vec![
            vec!["APID 103 (AVHRR, 3A)".into(), self.apid[0].to_string()],
            vec!["APID 104 (AVHRR, 3B)".into(), self.apid[1].to_string()],
            vec!["NOAA minor frames".into(), self.apid[2].to_string()],
            vec!["other packets".into(), self.apid[3].to_string()],
        ];
        for (v, n) in &self.vc_frames {
            srows.push(vec![format!("virtual channel {v}"), n.to_string()]);
        }
        let stats = TableOut {
            key: "hrpt_frames".into(),
            title: "Frames and packets".into(),
            columns: vec!["what".into(), "count".into()],
            rows: srows,
        };
        vec![link, stats]
    }

    pub(super) fn publish(&mut self, out: &mut RxOutput) {
        out.decodes.append(&mut self.pending);
        if self.pic.dirty && self.pic.height() > 0 {
            self.pic.dirty = false;
            out.images.push(self.image());
        }
        out.tables.extend(self.tables());
    }

    /// Everything received so far into `out` (tests, end of a recording).
    pub fn flush(&mut self, out: &mut RxOutput) {
        self.publish(out);
    }
}

impl Receiver for HrptReceiver {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let step = self.sec(SUP_SEC).clamp(1, 1 << 16);
        let mut syms: Vec<(f32, f32)> = Vec::new();
        let mut at = 0;
        while at < iq.len() {
            let k = (self.next_sup.saturating_sub(self.n_in) as usize)
                .max(1)
                .min(iq.len() - at);
            syms.clear();
            self.dem
                .feed(&iq[at..at + k], &mut |i, q| syms.push((i, q)));
            for &(i, q) in &syms {
                self.symbol(i, q);
            }
            self.n_in += k as u64;
            at += k;
            if self.n_in >= self.next_sup {
                self.next_sup = self.n_in + step;
                self.supervise();
            }
            if self.n_in >= self.next_pub {
                self.next_pub = self.n_in + self.sec(PUB_SEC).max(1);
                self.publish(out);
            }
        }
    }
    fn status(&self) -> RxStatus {
        let name = self.sat.unwrap_or(self.var.name());
        let text = match self.state() {
            3 => format!(
                "{name}: {} lines, {} frames ({} failed)",
                self.lines, self.frames_ok, self.frames_bad
            ),
            2 => format!("{}: frame sync, frames failing", self.var.name()),
            1 => format!("{}: symbols, no frame sync", self.var.name()),
            _ => format!("searching ({})", self.var.name()),
        };
        RxStatus {
            locked: self.state() >= 2,
            level_db: 20.0 * self.dem.agc.max(1e-6).log10(),
            snr_db: self.dem.acquired.then(|| self.dem.snr_db()),
            text,
            decodes: self.frames_ok,
        }
    }
    fn reset(&mut self) {
        self.n_in = 0;
        self.next_pub = 0;
        self.next_sup = 0;
        self.last_good = None;
        self.auto_idx = 0;
        self.set_variant(self.setting.unwrap_or(AUTO_SEQ[0]));
    }
    fn params(&self) -> Vec<Param> {
        let link = match self.setting {
            None => "Automatic",
            Some(v) => v.name(),
        };
        vec![
            Param::choice(
                "link",
                "Link",
                link,
                &["Automatic", Variant::Metop.name(), Variant::Noaa.name()],
            ),
            Param::choice(
                "view",
                "Picture view",
                &self.view,
                &["colour", "1", "2", "3", "4", "5"],
            ),
            Param::bool("clear", "New picture", false),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "link" => {
                let s = match value {
                    "Automatic" => None,
                    v if v == Variant::Metop.name() => Some(Variant::Metop),
                    v if v == Variant::Noaa.name() => Some(Variant::Noaa),
                    _ => return Err(Error::Format(format!("unknown link \"{value}\""))),
                };
                if s != self.setting {
                    self.setting = s;
                    self.auto_idx = 0;
                    self.set_variant(s.unwrap_or(AUTO_SEQ[0]));
                }
                Ok(())
            }
            "view" => {
                self.params()[1].kind.check(value)?;
                self.view = value.into();
                self.pic.dirty = true;
                Ok(())
            }
            "clear" => {
                if crate::util::parse_bool(value)? {
                    self.pic.clear();
                    self.have_line = false;
                    self.lines = 0;
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
