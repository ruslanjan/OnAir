// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The JSON line of a message (`docs/REMOTE-API.md`). A line longer than
/// `max_bytes` (when not 0) is sent without fields and with `"truncated":true`.
pub fn event_line(e: &Event, seq: u64, max_bytes: usize) -> String {
    let mut head = format!("{{\"v\":{API_VERSION}");
    if seq != 0 {
        head += &format!(",\"seq\":{seq}");
    }
    head += &format!(
        ",\"type\":{},\"time\":{},\"mode\":{},\"freqHz\":{}",
        json_string(&e.kind),
        json_time(e.time),
        json_string(&e.mode),
        json_num(e.freq_hz)
    );
    let mut fields = String::from(",\"fields\":{");
    fields += &format!("\"summary\":{}", json_string(&e.summary));
    for (k, v) in &e.fields {
        fields += &format!(",{}:{}", json_string(k), json_string(v));
    }
    if let Some((lat, lon)) = e.position {
        fields += &format!(",\"lat\":{},\"lon\":{}", json_num(lat), json_num(lon));
    }
    fields.push('}');
    let full = format!("{head}{fields}}}");
    if max_bytes == 0 || full.len() <= max_bytes {
        return full;
    }
    let cut = format!("{head},\"truncated\":true}}");
    if cut.len() <= max_bytes {
        cut
    } else {
        "{\"v\":1,\"truncated\":true}".into()
    }
}

/// Seconds with milliseconds.
pub fn json_time(t: f64) -> String {
    if t.is_finite() {
        format!("{t:.3}")
    } else {
        "null".into()
    }
}

impl EventRing {
    pub fn new(cap: usize) -> EventRing {
        EventRing {
            cap: cap.max(1),
            first: 0,
            q: VecDeque::new(),
        }
    }

    /// Add a line; returns its number.
    pub fn push(&mut self, line: String) -> u64 {
        self.q.push_back(line);
        let n = self.first + self.q.len() as u64 - 1;
        while self.q.len() > self.cap {
            self.q.pop_front();
            self.first += 1;
        }
        n
    }

    /// The number the next line gets.
    pub fn next(&self) -> u64 {
        self.first + self.q.len() as u64
    }

    /// The lines from `cursor` on (at most `max`); moves the cursor. A cursor
    /// of `u64::MAX` means "from now". Returns true when lines were lost (the
    /// cursor was older than the ring).
    pub fn since(&self, cursor: &mut u64, max: usize, out: &mut Vec<String>) -> bool {
        let end = self.next();
        if *cursor == u64::MAX {
            *cursor = end;
            return false;
        }
        let mut gap = false;
        if *cursor < self.first {
            gap = true;
            *cursor = self.first;
        }
        if *cursor > end {
            *cursor = end;
        }
        while *cursor < end && out.len() < max {
            out.push(self.q[(*cursor - self.first) as usize].clone());
            *cursor += 1;
        }
        gap
    }
}

fn label_escape(v: &str) -> String {
    let mut o = String::new();
    for c in v.chars() {
        match c {
            '\\' => o.push_str("\\\\"),
            '"' => o.push_str("\\\""),
            '\n' => o.push_str("\\n"),
            c if (c as u32) >= 0x20 => o.push(c),
            _ => {}
        }
    }
    o
}

fn prom_num(v: f64) -> String {
    if v.is_finite() {
        format!("{v}")
    } else {
        "NaN".into()
    }
}

/// Prometheus / OpenMetrics text.
pub fn metrics_text(m: &Metrics) -> String {
    let mut o = format!(
        "# HELP rusty_air_sdr_info The active mode and radio (always 1).\n# TYPE rusty_air_sdr_info gauge\nrusty_air_sdr_info{{mode=\"{}\",device=\"{}\"}} 1\n",
        label_escape(&m.mode),
        label_escape(&m.device)
    );
    let mut metric = |name: &str, ty: &str, help: &str, value: String| {
        o += &format!("# HELP {name} {help}\n# TYPE {name} {ty}\n{name} {value}\n");
    };
    metric(
        "rusty_air_sdr_receiver_running",
        "gauge",
        "1 while the receiver is running.",
        if m.running { "1" } else { "0" }.into(),
    );
    metric(
        "rusty_air_sdr_frequency_hertz",
        "gauge",
        "Tuned frequency.",
        prom_num(m.frequency_hz),
    );
    metric(
        "rusty_air_sdr_sample_rate_hertz",
        "gauge",
        "Sample rate of the radio.",
        prom_num(m.sample_rate_hz),
    );
    metric(
        "rusty_air_sdr_gain_decibels",
        "gauge",
        "Total gain setting.",
        prom_num(m.gain_db),
    );
    metric(
        "rusty_air_sdr_dropped_total",
        "counter",
        "Blocks or decodes dropped because a consumer was slow.",
        m.dropped.to_string(),
    );
    metric(
        "rusty_air_sdr_signal_seconds_total",
        "counter",
        "Seconds of signal read from the source.",
        prom_num(m.seconds),
    );
    metric(
        "rusty_air_sdr_events_total",
        "counter",
        "Decoded messages since the program started.",
        m.events.to_string(),
    );
    o
}

fn rprt(c: i32) -> String {
    format!("RPRT {c}\n")
}

fn looks_like_http_header(line: &str) -> bool {
    match line.find(':') {
        Some(c) if c > 0 && c <= 40 => line[..c]
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-'),
        _ => false,
    }
}

/// Answer one rigctl line (the Hamlib rigctld subset of `docs/REMOTE-API.md`).
/// `quit` is set when the connection must close. Transmit (`T 1`) is always
/// refused with `RPRT -11`: this program has no transmitter here.
pub fn rigctl_handle(
    line_in: &str,
    radio: &mut dyn RigctlRadio,
    quit: &mut bool,
    sess: &mut RigctlSession,
) -> String {
    *quit = false;
    if line_in.len() > MAX_RIGCTL_LINE {
        return rprt(-8);
    }
    let line = line_in.trim_end_matches(['\r', '\n']);
    // a web page that posts to this port: hang up at the request line
    if line.contains(" HTTP/") || looks_like_http_header(line) {
        *quit = true;
        return String::new();
    }
    if line
        .bytes()
        .any(|c| c < 9 || (c > 13 && c < 32) || c == 127)
    {
        return rprt(-8);
    }
    let w: Vec<&str> = line.split([' ', '\t']).filter(|s| !s.is_empty()).collect();
    let Some(first) = w.first() else {
        return rprt(-1);
    };
    let cmd = first.trim_start_matches(['+', ';', '|']);
    let Some(c0) = cmd.chars().next() else {
        return rprt(-1);
    };
    if cmd == "\\auth" {
        if w.len() != 2 || sess.token.is_empty() || !token_equal(w[1], &sess.token) {
            sess.bad_auth += 1;
            if sess.bad_auth >= 3 {
                *quit = true;
                return String::new();
            }
            return rprt(-1);
        }
        sess.authed = true;
        return rprt(0);
    }
    let one = cmd.len() == 1;
    if one
        && sess.required
        && !sess.authed
        && (matches!(c0, 'F' | 'M' | 'V')
            || (matches!(c0, 'S' | 'T') && !(w.len() >= 2 && w[1] == "0")))
    {
        return rprt(-1);
    }
    let num = |s: &str| {
        s.parse::<f64>()
            .ok()
            .filter(|v| v.is_finite() && s.len() <= 32)
    };
    if one {
        match c0 {
            'q' | 'Q' => {
                *quit = true;
                return String::new();
            }
            'f' if w.len() == 1 => {
                return radio
                    .freq()
                    .map_or_else(|| rprt(-11), |hz| format!("{hz:.0}\n"));
            }
            'f' => return rprt(-1),
            'F' => {
                return match (w.len(), w.get(1).and_then(|s| num(s))) {
                    (2, Some(hz)) if hz > 0.0 && hz <= 1e12 => {
                        rprt(if radio.set_freq(hz) { 0 } else { -1 })
                    }
                    _ => rprt(-1),
                };
            }
            'm' if w.len() == 1 => {
                return radio
                    .mode()
                    .map_or_else(|| rprt(-11), |(m, pb)| format!("{m}\n{pb}\n"));
            }
            'm' => return rprt(-1),
            'M' => {
                let pb = w.get(2).and_then(|s| num(s));
                let Some(pb) = pb.filter(|p| w.len() == 3 && (0.0..=1e7).contains(p)) else {
                    return rprt(-1);
                };
                let m = w[1].to_ascii_uppercase();
                const KNOWN: &[&str] = &[
                    "AM", "FM", "WFM", "USB", "LSB", "CW", "CWR", "RTTY", "PKTUSB", "PKTLSB",
                    "PKTFM", "FMN", "AMN", "SAM", "NFM",
                ];
                if !KNOWN.contains(&m.as_str()) {
                    return rprt(-1);
                }
                return rprt(if radio.set_mode(&m, pb as i64) {
                    0
                } else {
                    -11
                });
            }
            't' => return if w.len() == 1 { "0\n".into() } else { rprt(-1) },
            'T' => {
                if w.len() != 2 {
                    return rprt(-1);
                }
                let a = w[1].to_ascii_uppercase();
                return match a.as_str() {
                    "0" | "OFF" => rprt(0),
                    "1" | "ON" | "2" | "3" => rprt(-11),
                    _ => rprt(-1),
                };
            }
            's' => {
                return if w.len() == 1 {
                    "0\nVFOA\n".into()
                } else {
                    rprt(-1)
                };
            }
            'S' => {
                return match (w.len(), w.get(1)) {
                    (3, Some(&"0")) => rprt(0),
                    (3, _) => rprt(-11),
                    _ => rprt(-1),
                };
            }
            'v' => {
                return if w.len() == 1 {
                    "VFOA\n".into()
                } else {
                    rprt(-1)
                };
            }
            'V' => {
                return rprt(if w.len() == 2 && w[1] == "VFOA" {
                    0
                } else {
                    -11
                });
            }
            'l' => {
                if w.len() != 2 {
                    return rprt(-1);
                }
                return match (w[1], radio.strength_db()) {
                    ("STRENGTH", Some(db)) => format!("{db:.0}\n"),
                    _ => rprt(-11),
                };
            }
            _ => {}
        }
    }
    match cmd {
        "\\chk_vfo" => "0\n".into(),
        "\\get_powerstat" => "1\n".into(),
        _ => rprt(-4),
    }
}
