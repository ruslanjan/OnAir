// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn build_ntfy(c: &Channels, title: &str, body: &str) -> Result<WebRequest, String> {
    let server = c.ntfy_server.trim().trim_end_matches('/');
    if !url_ok(server) {
        return Err("the ntfy server address is not a web address".into());
    }
    if !chars_ok(&c.ntfy_topic, "_-", 64) {
        return Err("the ntfy topic may hold letters, digits, - and _ only".into());
    }
    let mut headers = vec![format!("Title: {}", ascii_line(title, 100))];
    if !c.ntfy_token.is_empty() {
        if !token_ok(&c.ntfy_token) {
            return Err("the ntfy token has odd characters".into());
        }
        headers.push(format!("Authorization: Bearer {}", c.ntfy_token));
    }
    Ok(WebRequest {
        label: "ntfy".into(),
        url: format!("{server}/{}", c.ntfy_topic),
        content_type: "text/plain; charset=utf-8".into(),
        body: body.into(),
        headers,
    })
}

pub fn build_telegram(c: &Channels, title: &str, body: &str) -> Result<WebRequest, String> {
    if !chars_ok(&c.telegram_token, ":_-", 100) || !c.telegram_token.contains(':') {
        return Err("the Telegram bot token is not valid".into());
    }
    if !chars_ok(&c.telegram_chat, "-@_", 64) {
        return Err("the Telegram chat id is not valid".into());
    }
    Ok(WebRequest {
        label: "telegram".into(),
        url: format!(
            "https://api.telegram.org/bot{}/sendMessage",
            c.telegram_token
        ),
        content_type: "application/json".into(),
        body: serde_json::json!({"chat_id": c.telegram_chat, "text": format!("{title}\n{body}")})
            .to_string(),
        headers: Vec::new(),
    })
}

pub fn build_webhook(c: &Channels, h: &Hit, ev: &Event) -> Result<WebRequest, String> {
    if !url_ok(c.webhook_url.trim()) {
        return Err("the webhook address is not a web address".into());
    }
    let mut headers = Vec::new();
    if !c.webhook_token.is_empty() {
        if !token_ok(&c.webhook_token) {
            return Err("the webhook token has odd characters".into());
        }
        headers.push(format!("Authorization: Bearer {}", c.webhook_token));
    }
    Ok(WebRequest {
        label: "webhook".into(),
        url: c.webhook_url.trim().into(),
        content_type: "application/json".into(),
        body: serde_json::json!({
            "list": h.list, "kind": h.kind, "matched": h.matched, "ident": h.ident,
            "summary": h.summary, "time": h.time.floor(), "type": ev.kind, "mode": ev.mode,
            "freq_hz": ev.freq_hz, "fields": ev.fields,
        })
        .to_string(),
        headers,
    })
}

/// Entries from text: one per line or separated by `,` / `;`; blanks
/// removed, repeats dropped, at most 500 of at most 120 characters.
pub fn split_values(text: &str) -> Vec<String> {
    let mut seen = HashSet::new();
    text.split(['\n', '\r', ',', ';'])
        .map(str::trim)
        .filter(|t| !t.is_empty() && t.len() <= 120)
        .filter(|t| seen.insert(t.to_lowercase()))
        .take(500)
        .map(str::to_owned)
        .collect()
}

pub fn join_values(v: &[String]) -> String {
    v.join("\n")
}

impl Watcher {
    pub fn new(lists: Vec<List>, settings: Settings) -> Watcher {
        Watcher {
            lists,
            settings,
            ..Watcher::default()
        }
    }

    /// Match and limit one event; returns the alerts to deliver.
    pub fn process(&mut self, ev: &Event, now: f64) -> Vec<Alert> {
        let mut out = Vec::new();
        if !self.settings.enabled {
            return out;
        }
        for l in self.lists.iter().filter(|l| l.enabled) {
            let Some((matched, ident)) = match_list(l, ev) else {
                continue;
            };
            let mut h = Hit {
                time: now,
                list: if l.name.is_empty() {
                    l.kind.name().into()
                } else {
                    l.name.clone()
                },
                kind: l.kind.name().into(),
                matched,
                ident,
                event_type: ev.kind.clone(),
                mode: ev.mode.clone(),
                ..Hit::default()
            };
            let txt = first_of(
                ev,
                &["text", "info", "summary", "name", "callsign", "destination"],
            )
            .replace(['\n', '\r'], " ");
            let who = if l.kind == Kind::Frequency && ev.freq_hz > 0.0 {
                format!("{:.4} MHz", ev.freq_hz / 1e6)
            } else {
                h.ident.clone()
            };
            let head = if ev.mode.is_empty() {
                &ev.kind
            } else {
                &ev.mode
            };
            let mut s = head.clone();
            if !who.is_empty() {
                s += &format!(" {who}");
            }
            if !txt.is_empty() {
                s += &format!(": {txt}");
            }
            h.summary = crate::util::cut(&s, 220).to_owned();
            let key = format!("{}|{}|{}", l.id, h.matched, h.ident);
            if self
                .last_alert
                .get(&key)
                .is_some_and(|&t| now >= t && now - t < self.settings.cooldown_s)
            {
                continue;
            }
            if self.last_alert.len() > 20_000 {
                self.last_alert.clear();
            }
            self.last_alert.insert(key, now);
            while self.send_times.front().is_some_and(|&t| now - t > 3600.0) {
                self.send_times.pop_front();
            }
            if in_quiet_hours(&self.settings, now) {
                h.why = "quiet hours".into();
            } else if self.settings.max_per_hour > 0
                && self.send_times.len() >= self.settings.max_per_hour as usize
            {
                h.why = "rate limit".into();
            } else {
                h.delivered = true;
                self.send_times.push_back(now);
                self.sent += 1;
                out.push(self.alert(h.clone(), ev));
            }
            self.history.push_back(h);
            while self.history.len() > HISTORY_MAX {
                self.history.pop_front();
            }
        }
        out
    }

    pub(super) fn alert(&self, hit: Hit, ev: &Event) -> Alert {
        let title = format!("Watchlist: {}", hit.list);
        let body = hit.summary.clone();
        let c = &self.settings.ch;
        let mut requests = Vec::new();
        let mut errors = Vec::new();
        let mut add = |r: Result<WebRequest, String>, label: &str| match r {
            Ok(r) => requests.push(r),
            Err(e) => errors.push(format!("{label}: {e}")),
        };
        if c.ntfy {
            add(build_ntfy(c, &title, &body), "ntfy");
        }
        if c.telegram {
            add(build_telegram(c, &title, &body), "telegram");
        }
        if c.webhook {
            add(build_webhook(c, &hit, ev), "webhook");
        }
        Alert {
            hit,
            title,
            body,
            requests,
            errors,
        }
    }

    /// Oldest first, the last 300.
    pub fn history(&self) -> Vec<Hit> {
        self.history.iter().cloned().collect()
    }
    /// The number of alerts in the history.
    pub fn history_len(&self) -> usize {
        self.history.len()
    }
    pub fn clear_history(&mut self) {
        self.history.clear();
    }
    pub fn alerts_sent(&self) -> u64 {
        self.sent
    }
}

/// The lists and settings as JSON.
pub fn to_json(lists: &[List], s: &Settings) -> String {
    serde_json::to_string_pretty(&serde_json::json!({"lists": lists, "settings": s}))
        .unwrap_or_default()
}

pub fn from_json(text: &str) -> Result<(Vec<List>, Settings), String> {
    #[derive(Deserialize)]
    struct F {
        #[serde(default)]
        lists: Vec<List>,
        #[serde(default)]
        settings: Settings,
    }
    let f: F = serde_json::from_str(text).map_err(|e| e.to_string())?;
    Ok((f.lists, f.settings))
}
