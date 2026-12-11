// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The `Receiver` implementation of the plugin host mode.

use super::*;

impl Receiver for PluginRx {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.proc_.is_none() {
            return;
        }
        for &c in iq {
            let ok = c.re.is_finite() && c.im.is_finite();
            self.pending.push(if ok { c } else { Complex32::default() });
            if self.pending.len() >= CHUNK {
                self.flush_chunk();
            }
        }
        let mut changed = Vec::new();
        for _ in 0..MSGS_PER_CALL {
            let Some(up) = self.proc_.as_mut().and_then(PluginProcess::poll) else {
                break;
            };
            match up {
                Up::Msg(m) => self.handle(m, out, &mut changed),
                Up::Bad(_) => self.bad_lines += 1,
                Up::Closed(why) => {
                    self.error = why;
                    break;
                }
            }
        }
        if self.proc_.as_ref().is_some_and(PluginProcess::is_closed) {
            // gone: stop feeding it (its last messages were read above)
            self.proc_ = None;
        }
        changed.sort();
        changed.dedup();
        for k in changed {
            if let Some(t) = self.tables.get(&k) {
                out.tables.push(t.clone());
            }
        }
    }

    fn status(&self) -> RxStatus {
        let mut text = if self.command.is_empty() {
            "no plugin: set the plugin command".to_owned()
        } else if !self.error.is_empty() {
            format!("plugin: {}", self.error)
        } else if !self.hello {
            if self.started.is_some_and(|t| t.elapsed() > HELLO_TIMEOUT) {
                "plugin: no hello from the plugin (is it a RustyAirSDR plugin?)".to_owned()
            } else {
                "plugin: starting".to_owned()
            }
        } else {
            let mut t = format!("{} {}", self.plugin_name, self.plugin_version);
            if !self.plugin_status.is_empty() {
                t += ": ";
                t += &self.plugin_status;
            }
            t
        };
        if let Some(p) = &self.proc_
            && p.dropped > 0
        {
            text += &format!(" ({} blocks dropped: the plugin is slow)", p.dropped);
        }
        if self.bad_lines > 0 {
            text += &format!(" ({} bad lines)", self.bad_lines);
        }
        RxStatus {
            locked: self.locked,
            level_db: 0.0,
            snr_db: self.snr_db,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.pending.clear();
        self.send(json!({ "type": "reset" }));
    }

    fn params(&self) -> Vec<Param> {
        let mut v = vec![
            Param::text(
                "command",
                "Plugin program and arguments (no shell)",
                &self.command,
            ),
            Param::choice(
                "input",
                "The plugin gets",
                if self.input == Input::Iq {
                    "iq"
                } else {
                    "fm audio"
                },
                &["iq", "fm audio"],
            ),
            Param::float(
                "fm_deviation",
                "FM deviation (Hz)",
                self.fm_deviation,
                100.0,
                20_000.0,
            ),
        ];
        v.extend(self.settings.iter().cloned());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "command" => {
                if value.len() > 4096 {
                    return Err(Error::Format("command too long".into()));
                }
                self.command = value.trim().to_owned();
                self.start();
                if self.error.is_empty() {
                    Ok(())
                } else {
                    Err(Error::Format(self.error.clone()))
                }
            }
            "input" => {
                self.input = match value {
                    "iq" => Input::Iq,
                    "fm audio" => Input::FmAudio,
                    _ => return Err(Error::Format(format!("\"{value}\": iq or fm audio"))),
                };
                self.start();
                Ok(())
            }
            "fm_deviation" => {
                let k = ParamKind::Float {
                    min: 100.0,
                    max: 20_000.0,
                };
                k.check(value)?;
                self.fm_deviation = value.trim().parse().unwrap_or(5000.0);
                self.fm = rusty_air_sdr_dsp::demod::FmDemod::new(RATE as f32, self.fm_deviation as f32);
                Ok(())
            }
            _ => {
                let Some(p) = self.settings.iter_mut().find(|p| p.key == key) else {
                    return Err(Error::Unsupported(format!("no setting \"{key}\"")));
                };
                p.kind.check(value)?;
                p.value = value.to_owned();
                let k = key.trim_start_matches("plugin.").to_owned();
                self.send(json!({ "type": "setting", "key": k, "value": value }));
                Ok(())
            }
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        self.center = center;
        self.offset = offset;
        self.send(json!({ "type": "tuning", "center_hz": center, "offset_hz": offset }));
    }
}
