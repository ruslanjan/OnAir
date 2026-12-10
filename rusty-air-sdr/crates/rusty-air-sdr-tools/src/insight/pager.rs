// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pager insights from the pages this receiver decodes (port of
//! `pager_patterns.h`): automatic pages, paging bursts and silent channels.
//! The text is only compared, never kept beyond the last few pages of a
//! capcode.

use super::{Insight, dur_text, median};
use std::collections::{BTreeMap, BTreeSet, VecDeque};

/// The words of a page with each digit as '#': "TEST 12:00" and
/// "TEST 12:15" are the same.
fn page_shape(text: &str) -> BTreeSet<String> {
    text.to_ascii_uppercase()
        .split_whitespace()
        .map(|w| {
            w.chars()
                .map(|c| if c.is_ascii_digit() { '#' } else { c })
                .collect()
        })
        .collect()
}

fn jaccard(a: &BTreeSet<String>, b: &BTreeSet<String>) -> f64 {
    if a.is_empty() && b.is_empty() {
        return 1.0;
    }
    let inter = a.intersection(b).count();
    inter as f64 / (a.len() + b.len() - inter) as f64
}

/// The limits of the pager checks.
#[derive(Debug, Clone, Copy)]
pub struct PagerLimits {
    pub auto_gaps: usize,
    pub auto_similar: f64,
    pub auto_jitter: f64,
    pub auto_max_dev: f64,
    pub auto_min_sec: f64,
    pub burst_pages: usize,
    pub burst_window_sec: f64,
    pub burst_quiet_sec: f64,
    pub silent_pages: u32,
    pub silent_factor: f64,
    pub silent_min_sec: f64,
}

impl Default for PagerLimits {
    fn default() -> Self {
        PagerLimits {
            auto_gaps: 6,
            auto_similar: 0.8,
            auto_jitter: 0.07,
            auto_max_dev: 0.25,
            auto_min_sec: 20.0,
            burst_pages: 5,
            burst_window_sec: 600.0,
            burst_quiet_sec: 3600.0,
            silent_pages: 20,
            silent_factor: 10.0,
            silent_min_sec: 1800.0,
        }
    }
}

/// What is known of one capcode.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct PagerAutoInfo {
    pub automatic: bool,
    pub interval_sec: f64,
    pub pages: u32,
}

#[derive(Default)]
struct Cap {
    pages: u32,
    last: f64,
    interval: f64,
    automatic: bool,
    in_burst: bool,
    recent: VecDeque<(f64, BTreeSet<String>)>,
    times: VecDeque<f64>,
    hist: VecDeque<f64>,
}

impl Cap {
    fn before_window(&self, win: f64, t: f64, ch_first: f64) -> f64 {
        if let Some(prev) = self.hist.iter().copied().rfind(|&h| t - h > win) {
            let first_in = self
                .hist
                .iter()
                .copied()
                .find(|&h| t - h <= win)
                .unwrap_or(t);
            return first_in - prev;
        }
        self.times.front().copied().unwrap_or(t) - ch_first
    }
}

#[derive(Default)]
struct Ch {
    first: f64,
    last: f64,
    pages: u32,
    silent_said: bool,
    gaps: VecDeque<f64>,
}

/// The pager analyser.
#[derive(Default)]
pub struct PagerPatterns {
    pub limits: PagerLimits,
    cap: BTreeMap<String, Cap>,
    ch: BTreeMap<String, Ch>,
}

fn clip(s: &str) -> String {
    if s.chars().count() > 40 {
        format!("{}...", s.chars().take(40).collect::<String>())
    } else {
        s.to_string()
    }
}

impl PagerPatterns {
    /// One page. `capcode` includes the protocol ("POCSAG 1234567");
    /// `channel` is the frequency or the receiver.
    pub fn add(
        &mut self,
        t: f64,
        capcode: &str,
        channel: &str,
        text: &str,
        out: &mut Vec<Insight>,
    ) {
        let l = self.limits;
        if self.ch.len() > 1000 && !self.ch.contains_key(channel) {
            return;
        }
        let ch = self.ch.entry(channel.to_string()).or_default();
        if ch.first == 0.0 {
            ch.first = t;
        }
        if ch.last > 0.0 && t > ch.last {
            ch.gaps.push_back(t - ch.last);
            if ch.gaps.len() > 200 {
                ch.gaps.pop_front();
            }
        }
        ch.last = t;
        ch.pages += 1;
        ch.silent_said = false;
        let ch_first = ch.first;

        let c = self.cap.entry(capcode.to_string()).or_default();
        let prev_last = c.last;
        c.pages += 1;
        c.recent.push_back((t, page_shape(text)));
        if c.recent.len() > l.auto_gaps + 2 {
            c.recent.pop_front();
        }
        let was_auto = c.automatic;
        if was_auto {
            // stays automatic while the pages keep their text and their pace
            let (n, p) = (&c.recent[c.recent.len() - 1], &c.recent[c.recent.len() - 2]);
            let g = n.0 - p.0;
            let k = (g / c.interval).round().max(1.0);
            c.automatic = jaccard(&n.1, &p.1) >= l.auto_similar
                && (g - k * c.interval).abs() < 0.3 * c.interval;
        } else if let Some(iv) = is_automatic(&l, c) {
            c.automatic = true;
            c.interval = iv;
        }
        if c.automatic && !was_auto {
            let text = format!(
                "{capcode} sends automatic pages every {} (\"{}\")",
                dur_text(c.interval),
                clip(text)
            );
            out.push(Insight::new(t, "pager", "pager_auto", 0, capcode, text));
        }
        c.times.push_back(t);
        while c.times.front().is_some_and(|&f| t - f > l.burst_window_sec) {
            c.times.pop_front();
        }
        if c.in_burst && t - prev_last > l.burst_quiet_sec / 2.0 {
            c.in_burst = false;
        }
        if !c.in_burst && c.times.len() >= l.burst_pages && !c.automatic {
            let before = c.before_window(l.burst_window_sec, t, ch_first);
            if before >= l.burst_quiet_sec {
                c.in_burst = true;
                let text = format!(
                    "Paging burst: {capcode} sent {} pages in {} after {} quiet",
                    c.times.len(),
                    dur_text(t - c.times.front().copied().unwrap_or(t)),
                    dur_text(before)
                );
                out.push(Insight::new(t, "pager", "pager_burst", 1, capcode, text));
            }
        }
        c.hist.push_back(t);
        if c.hist.len() > 64 {
            c.hist.pop_front();
        }
        c.last = t;
        if self.cap.len() > 20_000 {
            self.cap.retain(|_, c| t - c.last <= 7.0 * 86400.0);
        }
    }

    /// Channels gone quiet; call now and then.
    pub fn tick(&mut self, now: f64, out: &mut Vec<Insight>) {
        let l = self.limits;
        for (name, ch) in &mut self.ch {
            if ch.pages < l.silent_pages || ch.silent_said || ch.gaps.is_empty() {
                continue;
            }
            let med = median(&ch.gaps);
            if now - ch.last > l.silent_min_sec.max(l.silent_factor * med) {
                ch.silent_said = true;
                let text = format!(
                    "Pager channel {name} silent for {} (it paged every {})",
                    dur_text(now - ch.last),
                    dur_text(med)
                );
                out.push(Insight::new(now, "pager", "pager_silent", 1, name, text));
            }
        }
    }

    pub fn info(&self, capcode: &str) -> PagerAutoInfo {
        self.cap
            .get(capcode)
            .map(|c| PagerAutoInfo {
                automatic: c.automatic,
                interval_sec: c.interval,
                pages: c.pages,
            })
            .unwrap_or_default()
    }

    /// For "Hide automatic pages".
    pub fn automatic(&self, capcode: &str) -> bool {
        self.info(capcode).automatic
    }

    /// The capcodes that send automatic pages, with their interval.
    pub fn automatic_list(&self) -> Vec<(String, f64)> {
        self.cap
            .iter()
            .filter(|(_, c)| c.automatic)
            .map(|(k, c)| (k.clone(), c.interval))
            .collect()
    }

    pub fn clear(&mut self) {
        self.cap.clear();
        self.ch.clear();
    }
}

fn is_automatic(l: &PagerLimits, c: &Cap) -> Option<f64> {
    if c.recent.len() < l.auto_gaps + 1 {
        return None;
    }
    let mut g = Vec::with_capacity(l.auto_gaps);
    for i in c.recent.len() - l.auto_gaps..c.recent.len() {
        g.push(c.recent[i].0 - c.recent[i - 1].0);
        if jaccard(&c.recent[i].1, &c.recent[i - 1].1) < l.auto_similar {
            return None;
        }
    }
    let med = median(&g);
    if med < l.auto_min_sec {
        return None;
    }
    let dev: Vec<f64> = g.iter().map(|x| (x - med).abs()).collect();
    let max_dev = dev.iter().copied().fold(0.0, f64::max);
    if median(&dev) > l.auto_jitter * med || max_dev > l.auto_max_dev * med {
        return None;
    }
    Some(med)
}
