// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Mcp {
    pub(super) fn run_tool(&self, name: &str, a: &Map<String, Value>) -> ToolResult {
        let b = &self.bridge;
        match name {
            "list_radios" => Ok(
                json!({"radios": serde_json::from_str::<Value>(&b.devices_json()).unwrap_or(Value::Null)}),
            ),
            "get_status" => Ok(self.status()),
            "set_radio" => {
                // Check all arguments before any change.
                let dev = self.device_arg(a)?;
                let auto = bool_arg(a, "auto_gain")?;
                let gain = num_arg(a, "gain_db")?;
                if gain.is_some_and(|g| !(-100.0..=200.0).contains(&g)) {
                    return err("gain_db out of range");
                }
                let freq = num_arg(a, "frequency_mhz")?;
                let mut changed = Vec::new();
                if let Some(d) = dev {
                    self.ctl(Control::Stop)?;
                    self.ctl(Control::Start(Some(d)))?;
                    changed.push("device");
                }
                if let Some(on) = auto {
                    self.ctl(Control::Gain(if on {
                        None
                    } else {
                        Some(b.metrics().gain_db as f32)
                    }))?;
                    changed.push("auto_gain");
                }
                if let Some(g) = gain {
                    self.ctl(Control::Gain(Some(g as f32)))?;
                    changed.push("gain");
                }
                if let Some(f) = freq {
                    let hz = self.tune_to(f)?;
                    self.wait_for(1000, |s| (s.center + s.offset - hz).abs() < 1.0);
                    changed.push("frequency");
                }
                Ok(json!({"changed": changed, "status": self.status()}))
            }
            "tune" => {
                let hz = self.tune_to(need_num(a, "frequency_mhz")?)?;
                if !b.snapshot().running {
                    self.ctl(Control::Start(None))?;
                }
                self.wait_for(1500, |s| {
                    s.running && (s.center + s.offset - hz).abs() < 1.0
                });
                Ok(self.status())
            }
            "start_receiver" => {
                let d = self.device_arg(a)?;
                if b.snapshot().running && d.is_none() {
                    return Ok(self.status());
                }
                self.ctl(Control::Start(d))?;
                self.wait_for(1500, |s| s.running);
                Ok(self.status())
            }
            "stop_receiver" => {
                self.ctl(Control::Stop)?;
                self.wait_for(1500, |s| !s.running);
                Ok(self.status())
            }
            "list_modes" => {
                let q = a
                    .get("query")
                    .and_then(Value::as_str)
                    .unwrap_or("")
                    .trim()
                    .to_lowercase();
                let lim = num_arg(a, "limit")?.unwrap_or(40.0).clamp(1.0, 200.0) as usize;
                let rows: Vec<&rusty_air_sdr_core::ModeDef> = rusty_air_sdr_modes::registry::all()
                    .iter()
                    .filter(|d| q.is_empty() || d.info.matches(&q))
                    .collect();
                let modes: Vec<Value> = rows.iter().take(lim).map(|d| mode_row(d)).collect();
                Ok(json!({"total_matching": rows.len(), "returned": modes.len(), "modes": modes}))
            }
            "set_mode" => {
                let key = a
                    .get("mode")
                    .and_then(Value::as_str)
                    .ok_or_else(|| ToolError("mode is required".into()))?;
                let d = bridge::mode_by_key(key).ok_or_else(|| {
                    ToolError(format!("no mode '{key}': call list_modes to find the id"))
                })?;
                let freq = num_arg(a, "frequency_mhz")?;
                let start = bool_arg(a, "start")?.unwrap_or(true);
                self.ctl(Control::Mode(d.info.id))?;
                let hz = match freq {
                    Some(f) => Some(self.tune_to(f)?),
                    None => None,
                };
                if start {
                    self.ctl(Control::Start(None))?;
                }
                let id = d.info.id;
                self.wait_for(2000, |s| {
                    s.mode == Some(id) && hz.is_none_or(|h| (s.center + s.offset - h).abs() < 1.0)
                });
                Ok(json!({"mode": mode_row(d), "status": self.status()}))
            }
            "get_decoder_state" => {
                let mut seq = 0;
                let tel: Value =
                    serde_json::from_str(&b.telemetry_json(&mut seq)).unwrap_or(Value::Null);
                Ok(json!({"status": self.status(), "decoder": tel}))
            }
            "get_messages" => {
                let max = num_arg(a, "max")?.unwrap_or(50.0).clamp(1.0, 200.0) as usize;
                let mut lines = Vec::new();
                let (gap, cur) = match num_arg(a, "since")? {
                    Some(s) => {
                        let mut c = s.max(0.0) as u64;
                        (b.events_since(&mut c, max, &mut lines), c)
                    }
                    None => {
                        let mut c = 0;
                        b.events_since(&mut c, bridge::EVENT_RING, &mut lines);
                        let from = lines.len().saturating_sub(max);
                        lines.drain(..from);
                        (false, c)
                    }
                };
                let msgs: Vec<Value> = lines
                    .iter()
                    .map(|l| serde_json::from_str(l).unwrap_or_else(|_| Value::String(l.clone())))
                    .collect();
                Ok(
                    json!({"message_stream": true, "next": cur, "gap": gap, "count": msgs.len(), "messages": msgs}),
                )
            }
            "get_spectrum" => {
                let bins = num_arg(a, "bins")?.unwrap_or(512.0).clamp(16.0, 4096.0) as usize;
                let peaks = num_arg(a, "max_peaks")?.unwrap_or(12.0).clamp(1.0, 40.0) as usize;
                let with_bins = bool_arg(a, "include_bins")?.unwrap_or(false);
                let snap = b.snapshot();
                if !snap.running || snap.spectrum.is_empty() {
                    return err(
                        "no spectrum: the receiver is not running or has not delivered samples (call start_receiver)",
                    );
                }
                let db = bridge::decimate_max(&snap.spectrum, bins);
                let mut o = spectrum_summary(&db, snap.center, snap.sample_rate, peaks);
                if with_bins {
                    let v: Vec<f64> = bridge::decimate_max(&db, 256)
                        .iter()
                        .map(|d| (f64::from(*d) * 10.0).round() / 10.0)
                        .collect();
                    o["bins_dbfs"] = json!(v);
                }
                Ok(o)
            }
            "get_receiver_health" => {
                let snap = b.snapshot();
                let st = &snap.status;
                let mut hints: Vec<String> = Vec::new();
                if !snap.running {
                    hints.push("The receiver is not running: call start_receiver.".into());
                }
                if let Some(e) = &snap.error {
                    hints.push(format!("The engine reports an error: {e}"));
                }
                if snap.running && !st.locked {
                    hints.push("The decoder has no lock: check the frequency and the mode (list_modes), or look at get_spectrum for a signal.".into());
                }
                if snap.running && st.level_db > -3.0 {
                    hints.push(
                        "The input level is near full scale: lower the gain (set_radio gain_db)."
                            .into(),
                    );
                }
                if snap.running && st.level_db < -90.0 {
                    hints.push(
                        "The signal level is very low: raise the gain or check the antenna.".into(),
                    );
                }
                if snap.dropped > 0 {
                    hints.push(format!("{} blocks or messages were dropped: the computer may be too slow for this mode.", snap.dropped));
                }
                if hints.is_empty() {
                    hints.push("No problem seen.".into());
                }
                Ok(
                    json!({"status": self.status(), "locked": st.locked, "level_db": st.level_db, "snr_db": st.snr_db, "hints": hints}),
                )
            }
            _ => err("unknown tool"),
        }
    }
}

pub(super) fn prompt_text(name: &str, args: Option<&Value>) -> Result<String, String> {
    let g = |k: &str| match args.and_then(|a| a.get(k)) {
        Some(Value::String(s)) => s.clone(),
        Some(Value::Number(n)) => n.to_string(),
        _ => String::new(),
    };
    match name {
        "find_and_decode" => {
            let (sig, f) = (g("signal"), g("frequency_mhz"));
            if sig.is_empty() {
                return Err("argument 'signal' is required".into());
            }
            let (near, with) = if f.is_empty() { (String::new(), String::new()) } else { (format!(" around {f} MHz"), format!(" with frequency_mhz {f}")) };
            Ok(format!(
                "Use the RustyAirSDR tools to decode {sig}{near}. Start with get_status, find the mode with list_modes, then set_mode{with}. If it does not lock, call get_receiver_health and get_spectrum, fix what they suggest and try again. When it decodes, summarise what you got (get_decoder_state, get_messages)."
            ))
        }
        "why_not_decoding" => Ok("RustyAirSDR is not decoding anything. Call get_status and get_receiver_health, look at get_spectrum, and explain in plain words what is wrong and what I should change. Apply safe fixes yourself (gain, frequency) and tell me what you changed.".into()),
        _ => Err("unknown prompt".into()),
    }
}

/// Peaks of a spectrum line: local maxima 8 dB over the median, width where
/// the level falls 6 dB.
pub fn spectrum_summary(db: &[f32], center: f64, rate: f64, max_peaks: usize) -> Value {
    let n = db.len();
    let mut sorted: Vec<f32> = db.iter().copied().filter(|v| v.is_finite()).collect();
    sorted.sort_by(f32::total_cmp);
    let floor = sorted.get(sorted.len() / 2).copied().unwrap_or(-120.0);
    let bin = if n > 0 { rate / n as f64 } else { 0.0 };
    let f0 = center - rate / 2.0;
    let mut pk: Vec<(f32, usize)> = (1..n.saturating_sub(1))
        .filter(|&i| db[i] >= floor + 8.0 && db[i] >= db[i - 1] && db[i] > db[i + 1])
        .map(|i| (db[i], i))
        .collect();
    pk.sort_by(|x, y| y.0.total_cmp(&x.0));
    let mut taken: Vec<usize> = Vec::new();
    let mut peaks = Vec::new();
    for (v, i) in pk {
        if peaks.len() >= max_peaks {
            break;
        }
        if taken.iter().any(|t| t.abs_diff(i) < 3) {
            continue;
        }
        taken.push(i);
        let (mut l, mut r) = (i, i);
        while l > 0 && db[l] > v - 6.0 {
            l -= 1;
        }
        while r + 1 < n && db[r] > v - 6.0 {
            r += 1;
        }
        peaks.push(json!({
            "frequency_mhz": (f0 + (i as f64 + 0.5) * bin).round() / 1e6,
            "over_floor_db": (f64::from(v - floor) * 10.0).round() / 10.0,
            "width_khz": ((r - l) as f64 * bin / 100.0).round() / 10.0,
        }));
    }
    json!({"centre_mhz": center / 1e6, "span_mhz": rate / 1e6, "noise_floor_dbfs": (f64::from(floor) * 10.0).round() / 10.0, "peaks": peaks})
}

impl crate::api::McpHandler for Mcp {
    fn handle_http(&self, method: &str, body: &str) -> (u16, String) {
        match method {
            "GET" => (
                405,
                "this server has no event stream; POST JSON-RPC to /mcp".into(),
            ),
            "DELETE" => (200, String::new()),
            _ if body.trim().is_empty() => (400, "{\"error\":\"empty body\"}".into()),
            _ => {
                let out = self.handle_message(body);
                if out.is_empty() {
                    (202, out)
                } else {
                    (200, out)
                }
            }
        }
    }
}

/// The stdio transport: one JSON-RPC message per line in, one answer per
/// line out. Ends at the end of the input.
pub fn run_stdio(m: &Mcp, input: impl BufRead, mut out: impl Write) -> std::io::Result<()> {
    for line in input.lines() {
        let line = line?;
        let line = line.trim_end_matches(['\r', ' ']);
        if line.is_empty() {
            continue;
        }
        let r = m.handle_message(line);
        if !r.is_empty() {
            writeln!(out, "{r}")?;
            out.flush()?;
        }
    }
    Ok(())
}

/// The text a user pastes into the Claude Desktop configuration.
pub fn snippet_claude_desktop(exe: &str, url: &str, token: &str) -> String {
    let esc = |s: &str| s.replace('\\', "\\\\").replace('"', "\\\"");
    if !exe.is_empty() {
        return format!(
            "{{\n  \"mcpServers\": {{\n    \"rustyairsdr\": {{\n      \"command\": \"{}\",\n      \"args\": [\"--mcp-stdio\"]\n    }}\n  }}\n}}\n",
            esc(exe)
        );
    }
    let mut a = format!("\"-y\", \"mcp-remote\", \"{}\"", esc(url));
    if !token.is_empty() {
        a += &format!(", \"--header\", \"Authorization:Bearer {}\"", esc(token));
    }
    format!(
        "{{\n  \"mcpServers\": {{\n    \"rustyairsdr\": {{\n      \"command\": \"npx\",\n      \"args\": [{a}]\n    }}\n  }}\n}}\n"
    )
}

/// The command that adds the server to Claude Code.
pub fn snippet_claude_code(url: &str, token: &str) -> String {
    let mut c = format!("claude mcp add --transport http rusty-air-sdr {url}");
    if !token.is_empty() {
        c += &format!(" --header \"Authorization: Bearer {token}\"");
    }
    c + "\n"
}
