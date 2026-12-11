// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl RuleEngine {
    pub fn set_rules(&mut self, r: Vec<Rule>) {
        self.rt.retain(|id, _| r.iter().any(|x| &x.id == id));
        self.rules = r;
    }
    pub fn rules(&self) -> &[Rule] {
        &self.rules
    }
    pub fn stats(&self, id: &str) -> (RuleStats, String) {
        self.rt
            .get(id)
            .map(|r| (r.stats, r.last_error.clone()))
            .unwrap_or_default()
    }
    /// Oldest first, the last 500.
    pub fn firings(&self) -> Vec<Firing> {
        self.firings.iter().cloned().collect()
    }

    fn local_hour(&self, now: f64) -> i32 {
        ((now.floor() as i64 + i64::from(self.settings.tz_offset_s)).rem_euclid(86_400) / 3600)
            as i32
    }

    /// Run one event through the rules at time `now`. Returns the firings.
    pub fn process(&mut self, ev0: &Event, now: f64, sink: &mut dyn ActionSink) -> Vec<Firing> {
        let mut ev = ev0.clone();
        if let (Some((sl, so)), Some(la), Some(lo)) =
            (self.station, ev.get("lat").num(), ev.get("lon").num())
            && !ev.fields.contains_key("distance_km")
        {
            ev.fields.insert(
                "distance_km".into(),
                Value::Num(distance_km(sl, so, la, lo)),
            );
        }
        let mut out = Vec::new();
        for r in self.rules.clone() {
            if !r.enabled || !trigger_matches(&r.trigger, &ev.kind) {
                continue;
            }
            if r.window_from_hour >= 0 {
                let h = self.local_hour(now);
                let (a, b) = (r.window_from_hour, r.window_to_hour);
                let inside = if a == b {
                    true
                } else if a < b {
                    h >= a && h < b
                } else {
                    h >= a || h < b
                };
                if !inside {
                    continue;
                }
            }
            let env = Env {
                ev: Some(&ev),
                now,
                tz_offset_s: self.settings.tz_offset_s,
                station: self.station,
            };
            let rr = self.rt.entry(r.id.clone()).or_default();
            let src = condition_expr(&r);
            if rr.expr.is_none() || rr.src != src {
                rr.expr = Some(Expr::parse(&src).map_err(|e| e.to_string()));
                rr.src = src;
            }
            let pass = match rr.expr.as_ref() {
                Some(Ok(x)) => match x.eval(&env) {
                    Ok(v) => v.truthy(),
                    Err(e) => {
                        rr.stats.errors += 1;
                        rr.last_error = e;
                        false
                    }
                },
                Some(Err(e)) => {
                    rr.stats.errors += 1;
                    rr.last_error = format!("condition: {e}");
                    false
                }
                None => false,
            };
            if !pass {
                continue;
            }
            let key = if r.cooldown_key.is_empty() {
                String::new()
            } else {
                crate::util::cut(&ev.get(&r.cooldown_key).text(), 200).to_owned()
            };
            if r.geo != Geo::Off {
                let (Some(la), Some(lo)) = (ev.get("lat").num(), ev.get("lon").num()) else {
                    continue;
                };
                let inside = match r.geo {
                    Geo::Circle => {
                        let c = if r.geo_home {
                            self.station
                        } else {
                            Some((r.geo_lat, r.geo_lon))
                        };
                        let Some((cl, co)) = c else { continue };
                        distance_km(la, lo, cl, co) <= r.geo_radius_km
                    }
                    _ => match parse_polygon(&r.geo_polygon) {
                        Some(p) => point_in_polygon(la, lo, &p),
                        None => continue,
                    },
                };
                let ok = inside == r.geo_inside;
                if r.geo_enter_only {
                    if rr.geo_state.len() > KEY_MAX {
                        rr.geo_state.clear();
                    }
                    let was = rr.geo_state.insert(key.clone(), ok).unwrap_or(false);
                    if !ok || was {
                        continue;
                    }
                } else if !ok {
                    continue;
                }
            }
            rr.stats.matched += 1;
            let cooling = r.cooldown_s > 0.0
                && rr
                    .last_fire
                    .get(&key)
                    .is_some_and(|t| now - t < r.cooldown_s);
            while rr.hour_fires.front().is_some_and(|t| now - t > 3600.0) {
                rr.hour_fires.pop_front();
            }
            let over = r.max_per_hour > 0 && rr.hour_fires.len() >= r.max_per_hour as usize;
            while self.minute.front().is_some_and(|t| now - t > 60.0) {
                self.minute.pop_front();
            }
            let throttled =
                self.minute.len() >= self.settings.max_actions_per_minute.max(1) as usize;
            if cooling || over || throttled {
                rr.stats.suppressed += 1;
                continue;
            }
            if rr.last_fire.len() > KEY_MAX {
                rr.last_fire.clear();
            }
            rr.last_fire.insert(key, now);
            rr.hour_fires.push_back(now);
            rr.stats.fired += 1;
            rr.stats.last_fired = now;
            self.minute.push_back(now);
            let (acts, ok) = self.run_actions(&r, &ev, sink);
            if !ok && let Some(rr) = self.rt.get_mut(&r.id) {
                rr.stats.errors += 1;
                rr.last_error = "an action failed".into();
            }
            let f = Firing {
                time: now,
                rule: r.name.clone(),
                event_type: ev.kind.clone(),
                summary: ev.summary(),
                ok,
                actions: acts,
            };
            self.firings.push_back(f.clone());
            while self.firings.len() > MAX_FIRINGS {
                self.firings.pop_front();
            }
            out.push(f);
        }
        out
    }

    fn run_actions(&self, r: &Rule, ev: &Event, sink: &mut dyn ActionSink) -> (Vec<String>, bool) {
        let mut out = Vec::new();
        let mut ok = true;
        for a in &r.actions {
            let p: BTreeMap<String, String> =
                a.p.iter()
                    .map(|(k, v)| (k.clone(), render_template(v, ev, &r.name, false)))
                    .collect();
            let res = match a.kind.as_str() {
                "run" => Err("not available in this version".to_owned()),
                "log" => self.log_line(&p, ev, &r.name),
                "webhook" => match build_webhook(a, ev, &r.name) {
                    Ok(w) => sink.perform("webhook", &p, Some(&w)),
                    Err(e) => Err(e),
                },
                k => sink.perform(k, &p, None),
            };
            match res {
                Ok(d) => out.push(format!("{}: {d}", a.kind)),
                Err(e) => {
                    ok = false;
                    out.push(format!("{}: failed: {e}", a.kind));
                }
            }
        }
        (out, ok)
    }

    /// `log`: one CSV line (time, rule, type, mode, freq, summary, and the
    /// `fields` template) to `<log_dir>/<file>.csv`.
    fn log_line(
        &self,
        p: &BTreeMap<String, String>,
        ev: &Event,
        rule: &str,
    ) -> Result<String, String> {
        use crate::util::csv_field_safe as f;
        if self.settings.log_dir.is_empty() {
            return Err("no log folder is set".into());
        }
        let name = crate::sched::sanitize_name(p.get("file").map_or("", String::as_str));
        let name = name.trim_matches(|c: char| c == '.' || c == ' ');
        if name.is_empty() {
            return Err("no file name".into());
        }
        let path = std::path::Path::new(&self.settings.log_dir).join(format!("{name}.csv"));
        let line = format!(
            "{},{},{},{},{},{},{}\n",
            crate::util::iso_utc_ms((ev.time * 1000.0) as i64),
            f(rule),
            f(&ev.kind),
            f(&ev.mode),
            ev.freq_hz,
            f(&ev.summary()),
            f(p.get("text").map_or("", String::as_str))
        );
        use std::io::Write;
        std::fs::create_dir_all(&self.settings.log_dir).map_err(|e| e.to_string())?;
        std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
            .and_then(|mut fh| fh.write_all(line.as_bytes()))
            .map_err(|e| e.to_string())?;
        Ok(format!("written to {}", path.display()))
    }

    /// The test button: does the rule match the event (no limits), and what
    /// would the actions be.
    pub fn dry_run(&self, r: &Rule, ev: &Event, now: f64) -> Result<Vec<String>, String> {
        if !trigger_matches(&r.trigger, &ev.kind) {
            return Err(format!(
                "the trigger '{}' does not take '{}'",
                r.trigger, ev.kind
            ));
        }
        let x = Expr::parse(&condition_expr(r)).map_err(|e| format!("condition: {e}"))?;
        let env = Env {
            ev: Some(ev),
            now,
            tz_offset_s: self.settings.tz_offset_s,
            station: self.station,
        };
        if !x
            .eval(&env)
            .map_err(|e| format!("condition fault: {e}"))?
            .truthy()
        {
            return Err("the condition is false for this event".into());
        }
        Ok(r.actions
            .iter()
            .map(|a| {
                let p: Vec<String> =
                    a.p.iter()
                        .map(|(k, v)| format!("{k}={}", render_template(v, ev, &r.name, false)))
                        .collect();
                format!("{}: {}", a.kind, p.join(", "))
            })
            .collect())
    }
}

impl ActionSink for QueueSink {
    fn perform(
        &mut self,
        kind: &str,
        p: &BTreeMap<String, String>,
        web: Option<&WebRequest>,
    ) -> Result<String, String> {
        match kind {
            "notify" | "tune" | "sound" | "webhook" => {}
            "memory" => return Err("memories come with the store package".into()),
            "record_iq" | "record_audio" => {
                return Err("recording comes with the audio package".into());
            }
            k => return Err(format!("'{k}' is not available")),
        }
        self.tx
            .try_send(ActionRequest {
                kind: kind.into(),
                p: p.clone(),
                web: web.cloned(),
            })
            .map(|_| "queued".to_owned())
            .map_err(|_| "the app is busy (queue full)".to_owned())
    }
}

impl AutoRunner {
    pub fn spawn() -> AutoRunner {
        let (ev_tx, ev_rx) = crossbeam_channel::bounded::<Event>(4096);
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded::<AutoCmd>(64);
        let (req_tx, req_rx) = crossbeam_channel::bounded(256);
        let firings = Arc::new(Mutex::new((Vec::new(), Vec::new())));
        let f2 = firings.clone();
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-rules".into())
            .spawn(move || {
                let mut eng = RuleEngine::default();
                let mut sink = QueueSink { tx: req_tx };
                loop {
                    crossbeam_channel::select! {
                        recv(cmd_rx) -> c => match c {
                            Ok(AutoCmd::Rules(r)) => eng.set_rules(r),
                            Ok(AutoCmd::Settings(s)) => eng.settings = s,
                            Ok(AutoCmd::Station(s)) => eng.station = s,
                            Err(_) => return,
                        },
                        recv(ev_rx) -> e => match e {
                            Ok(e) => {
                                let fired = eng.process(&e, crate::util::wall_now(), &mut sink);
                                let update = !fired.is_empty() || eng.rules().iter().any(|r| eng.stats(&r.id).0.errors > 0);
                                if update && let Ok(mut g) = f2.lock()
                                {
                                    g.0 = eng.firings();
                                    g.1 = eng.rules().iter().map(|r| {
                                        let (s, e) = eng.stats(&r.id);
                                        (r.id.clone(), s, e)
                                    }).collect();
                                }
                            }
                            Err(_) => return,
                        },
                    }
                }
            })
            .ok();
        AutoRunner {
            ev_tx,
            cmd_tx,
            req_rx,
            firings,
            dropped: Default::default(),
            thread,
        }
    }

    /// Queue an event; never blocks (a full queue drops it and counts it).
    pub fn submit(&self, e: Event) {
        if self.ev_tx.try_send(e).is_err() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }
    pub fn send(&self, c: AutoCmd) -> bool {
        self.cmd_tx.try_send(c).is_ok()
    }
    pub fn take_requests(&self) -> Vec<ActionRequest> {
        self.req_rx.try_iter().take(64).collect()
    }
    /// The firings (oldest first) and the stats of each rule.
    pub fn firings(&self) -> (Vec<Firing>, Vec<(String, RuleStats, String)>) {
        self.firings.lock().map(|g| g.clone()).unwrap_or_default()
    }
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

impl Drop for AutoRunner {
    fn drop(&mut self) {
        // closing the queues ends the thread
        let (t1, _) = crossbeam_channel::bounded(1);
        let (t2, _) = crossbeam_channel::bounded(1);
        self.ev_tx = t1;
        self.cmd_tx = t2;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}
