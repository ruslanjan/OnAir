// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Tone signalling decoders on FM, SSB or AM voice channels (port of `core/src/tones/tones_rx.cpp`, `tones_proto.cpp`,
// `tones_gen.cpp` and `core/src/selcal/selcal_rx.cpp`): CTCSS (50 tones, the measured frequency), DCS (23 bit Golay word,
// all rotations, normal and inverted), DTMF keys, five-tone sequential calls (ZVEI1, ZVEI2, CCIR, EEA, EIA, DZVEI),
// aviation SELCAL pairs and two-tone pages, with a squelch gate that opens the audio for a chosen tone or code.
// Written from public descriptions of each system (EIA / TIA-603 tone lists, the Golay (23,12) DCS word, ZVEI / EEA / EIA
// tone plans, ARINC 714).
//
// The front end makes 8 kHz audio in Hz of FM deviation (5 kHz is 0 dB): FM discriminator, or the upper / lower sideband
// (300 - 3000 Hz) or the AM envelope with an AGC to the same level. The detectors run on hops of the audio: CTCSS on a
// 1 s Hann window of the 300 Hz low-passed audio at 1 kHz every 0.1 s, DCS by slicing 69 bits (three words) at 134.4 bit/s
// and voting, DTMF on 205-sample Goertzel windows every 10 ms, five-tone on 16 ms windows every 8 ms with a two-hop
// confirmation, SELCAL on 100 ms Hann windows every 50 ms (a pair of two tones held for 0.55 s or more, two different
// pairs less than 0.8 s apart make the code), two-tone pages from the strongest pure tone of a 512-point FFT.

use super::*;

impl Receiver for TonesRx {
    fn mode(&self) -> ModeId {
        self.id()
    }

    fn process(&mut self, iq: &[C32], out: &mut RxOutput) {
        let dm = self.eff_demod();
        let mut text = std::mem::take(&mut self.text);
        for &x in iq {
            let x = clean(x, 1e3);
            if let Some(a) = self.front.push(C64::new(x.re as f64, x.im as f64), dm) {
                let a = if a.is_finite() {
                    a.clamp(-1e5, 1e5)
                } else {
                    0.0
                };
                self.process8(a as f32, &mut text);
            }
        }
        if !iq.is_empty() {
            self.level_db = self.front.take_level_db();
        }
        if !text.is_empty() {
            out.text.push(TextOut {
                channel: "dtmf".into(),
                text: std::mem::take(&mut text),
            });
        }
        self.text = text;
        out.decodes.append(&mut self.pending);
        self.decodes += out.decodes.len() as u64;
        if !self.aud.is_empty() {
            let mut pcm = Vec::with_capacity(self.aud.len() * 6 + 8);
            self.to48.push(&self.aud, K_RATE, false, &mut pcm);
            self.aud.clear();
            out.audio = Some(AudioBlock {
                rate: 48_000,
                channels: 1,
                samples: pcm,
            });
        }
        if self.n8 >= self.next_table {
            self.next_table = self.n8 + 4000;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let mut parts = vec![self.eff_demod().name().to_string()];
        if let Some(i) = self.ctcss {
            parts.push(format!("CTCSS {:.1} Hz", CTCSS[i]));
        }
        if let Some(d) = &self.dcs {
            parts.push(dcs_name(d.code, d.inverted));
        }
        if let Some(h) = self.history.last() {
            parts.push(format!("last: {h}"));
        }
        RxStatus {
            // a tone that is on now; the history of past tones is not a lock
            locked: self.ctcss.is_some() || self.dcs.is_some(),
            level_db: self.level_db,
            snr_db: None,
            text: parts.join(", "),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let mut n = TonesRx::new(self.selcal_only);
        n.demod = self.demod;
        n.dial = self.dial;
        n.gate = self.gate;
        n.gate_hz = self.gate_hz;
        n.gate_dcs = self.gate_dcs;
        n.gate_inv = self.gate_inv;
        n.listen = self.listen;
        n.aircraft = std::mem::take(&mut self.aircraft);
        n.history = std::mem::take(&mut self.history);
        n.decodes = self.decodes;
        n.gate_open = n.gate == Gate::Open;
        *self = n;
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::choice("demod", "Demodulator", self.demod.name(), &DEMOD_NAMES),
            Param::bool("listen", "Listen", self.listen),
        ];
        if self.selcal_only {
            let t: Vec<String> = self
                .aircraft
                .iter()
                .map(|(c, r)| format!("{c} {r}"))
                .collect();
            v.push(Param::text(
                "aircraft",
                "Aircraft (CODE REGISTRATION, comma separated)",
                &t.join(", "),
            ));
        } else {
            v.push(Param::choice(
                "gate",
                "Audio gate",
                GATE_NAMES[self.gate as usize],
                &GATE_NAMES,
            ));
            v.push(Param::float(
                "gate_ctcss",
                "Gate CTCSS tone, Hz",
                self.gate_hz,
                67.0,
                254.1,
            ));
            v.push(Param::text(
                "gate_dcs",
                "Gate DCS code (D023N)",
                &dcs_name(self.gate_dcs, self.gate_inv),
            ));
        }
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "demod" => {
                self.demod =
                    Demod::from_name(value).ok_or_else(|| Error::Format(format!("\"{value}\"")))?;
                self.front = Front::new();
                Ok(())
            }
            "listen" => {
                ParamKind::Bool.check(value)?;
                self.listen = value == "true";
                Ok(())
            }
            "gate" if !self.selcal_only => {
                let i = GATE_NAMES
                    .iter()
                    .position(|g| *g == value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\"")))?;
                self.gate = [Gate::Open, Gate::Any, Gate::Ctcss, Gate::Dcs][i];
                self.gate_hold = 0;
                self.gate_open = self.gate == Gate::Open;
                self.update_gate();
                Ok(())
            }
            "gate_ctcss" if !self.selcal_only => {
                let f: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\"")))?;
                if !(f.is_finite() && (60.0..=260.0).contains(&f)) {
                    return Err(Error::Format(format!("\"{value}\"")));
                }
                self.gate_hz = f;
                Ok(())
            }
            "gate_dcs" if !self.selcal_only => {
                let v = value.trim().to_ascii_uppercase();
                let v = v.strip_prefix('D').unwrap_or(&v);
                let (num, inv) = if let Some(n) = v.strip_suffix('I') {
                    (n, true)
                } else {
                    (v.strip_suffix('N').unwrap_or(v), false)
                };
                let code: u32 = num
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\"")))?;
                if code > 777 || num.chars().any(|c| c > '7') {
                    return Err(Error::Format(format!("\"{value}\"")));
                }
                self.gate_dcs = code;
                self.gate_inv = inv;
                Ok(())
            }
            "aircraft" if self.selcal_only => {
                let mut t = Vec::new();
                for item in value.split([',', '\n', ';']) {
                    let item = item.trim();
                    if item.is_empty() || item.starts_with('#') {
                        continue;
                    }
                    let mut it = item.split_whitespace();
                    let (Some(c), Some(r)) = (it.next(), it.next()) else {
                        return Err(Error::Format(format!("\"{item}\"")));
                    };
                    let mut c: String = c
                        .chars()
                        .filter(|c| *c != '-')
                        .collect::<String>()
                        .to_ascii_uppercase();
                    if c.len() != 4 || selcal_code_tones(&c).is_none() {
                        return Err(Error::Format(format!("\"{item}\": not a SELCAL code")));
                    }
                    c.insert(2, '-');
                    if t.len() < 10_000 {
                        t.push((c, r.to_string()));
                    }
                }
                self.aircraft = t;
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let d = center + offset;
        self.dial = if d.is_finite() && d > 0.0 { d } else { 0.0 };
    }
}
