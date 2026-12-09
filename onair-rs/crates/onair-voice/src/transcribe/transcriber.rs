// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Transcriber {
    pub fn new(cfg: TranscribeConfig) -> Transcriber {
        let (tx, rx) = bounded::<AudioMsg>(256);
        let shared = Arc::new(Shared {
            enabled: AtomicBool::new(cfg.enabled),
            st: Mutex::new(State {
                cfg,
                engine: None,
                queue: VecDeque::new(),
                entries: VecDeque::new(),
                stats: TranscriberStats::default(),
                stop: false,
            }),
            cv: Condvar::new(),
            audio_dropped: AtomicU64::new(0),
            in_flight: AtomicU64::new(0),
        });
        let s1 = shared.clone();
        let s2 = shared.clone();
        let mut threads = Vec::new();
        if let Ok(h) = std::thread::Builder::new()
            .name("onair-stt-cut".into())
            .spawn(move || cutter(s1, rx))
        {
            threads.push(h);
        }
        if let Ok(h) = std::thread::Builder::new()
            .name("onair-stt".into())
            .spawn(move || speech(s2))
        {
            threads.push(h);
        }
        Transcriber {
            shared,
            tx,
            threads,
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, State> {
        self.shared.st.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn configure(&self, c: TranscribeConfig) {
        self.shared.enabled.store(c.enabled, Ordering::Relaxed);
        let mut g = self.lock();
        if !c.enabled {
            g.queue.clear();
        }
        g.cfg = c;
    }

    pub fn config(&self) -> TranscribeConfig {
        self.lock().cfg.clone()
    }

    pub fn set_engine(&self, e: Option<Arc<dyn SpeechEngine>>) {
        let mut g = self.lock();
        if e.is_none() {
            g.queue.clear();
        }
        g.engine = e;
    }

    pub fn has_engine(&self) -> bool {
        self.lock().engine.is_some()
    }

    /// A tap that feeds the receiver's audio (`mode` and frequency come
    /// from the tuning events).
    pub fn tap(&self) -> Box<dyn Tap> {
        Box::new(TranscribeTap {
            tx: self.tx.clone(),
            shared: self.shared.clone(),
            freq: 0.0,
            mode: String::new(),
        })
    }

    /// Feeds mono audio directly (tests, other sources). Never waits.
    pub fn feed(&self, mono: &[f32], rate: u32, freq: f64, mode: &str, wall_ms: i64) {
        let m = AudioMsg {
            mono: mono.to_vec(),
            rate,
            freq,
            mode: mode.into(),
            wall_ms,
        };
        self.shared.send(&self.tx, m);
    }

    /// Newest last.
    pub fn entries(&self) -> Vec<TranscriptEntry> {
        self.lock().entries.iter().cloned().collect()
    }

    pub fn clear(&self) {
        self.lock().entries.clear();
    }

    pub fn stats(&self) -> TranscriberStats {
        let g = self.lock();
        let mut s = g.stats.clone();
        s.queued = g.queue.len();
        s.audio_dropped = self.shared.audio_dropped.load(Ordering::Relaxed);
        s
    }

    /// Waits until the audio queue and the transmission queue are empty and
    /// nothing runs (tests), at most `max`.
    pub fn wait_idle(&self, max: Duration) -> bool {
        let t0 = Instant::now();
        while t0.elapsed() < max {
            {
                let g = self.lock();
                if self.shared.in_flight.load(Ordering::Acquire) == 0
                    && g.queue.is_empty()
                    && !g.stats.busy
                {
                    return true;
                }
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        false
    }

    /// Plain text of the entries ("2026-10-17 10:15:00 118.700 MHz: text").
    pub fn export_text(&self) -> String {
        self.entries()
            .iter()
            .map(|e| {
                format!(
                    "{} {:.3} MHz: {}\n",
                    onair_audio::timefmt::Utc::from_unix(e.start_ms / 1000).text(),
                    e.freq_hz / 1e6,
                    e.text
                )
            })
            .collect()
    }
}

impl Drop for Transcriber {
    fn drop(&mut self) {
        self.lock().stop = true;
        self.shared.cv.notify_all();
        // the cutter ends when every sender is gone or it sees `stop`
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

impl Tap for TranscribeTap {
    fn name(&self) -> &str {
        "transcriber"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        match ev {
            TapEvent::Tuned(t) => {
                self.freq = t.center + t.offset;
                if self.mode != t.mode.0 {
                    self.mode = t.mode.0.to_owned();
                }
            }
            TapEvent::Audio(a) if self.shared.enabled.load(Ordering::Relaxed) && a.rate > 0 => {
                let st = to_stereo(a);
                let mono = st.chunks_exact(2).map(|f| 0.5 * (f[0] + f[1])).collect();
                let m = AudioMsg {
                    mono,
                    rate: a.rate,
                    freq: self.freq,
                    mode: self.mode.clone(),
                    wall_ms: wall_ms(),
                };
                self.shared.send(&self.tx, m);
            }
            _ => {}
        }
    }
}

fn cutter(sh: Arc<Shared>, rx: Receiver<AudioMsg>) {
    let mut seg: Option<VoiceSegmenter> = None;
    let mut cur = (0.0f64, String::new());
    loop {
        let m = match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(m) => m,
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {
                if sh.st.lock().unwrap_or_else(|e| e.into_inner()).stop {
                    return;
                }
                continue;
            }
            Err(_) => return,
        };
        let opts = sh
            .st
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .cfg
            .segmenter
            .clone();
        let mut out = Vec::new();
        // a new rate, channel or mode ends what is going on
        if seg.as_ref().is_some_and(|s| s.rate() != m.rate.max(1000))
            || (m.freq, &m.mode) != (cur.0, &cur.1)
        {
            if let Some(s) = &mut seg {
                s.flush(m.wall_ms, &mut |g| out.push((g, cur.0, cur.1.clone())));
            }
            seg = None;
            cur = (m.freq, m.mode.clone());
        }
        let s = seg.get_or_insert_with(|| VoiceSegmenter::new(m.rate, opts));
        s.push(&m.mono, m.wall_ms, &mut |g| {
            out.push((g, m.freq, m.mode.clone()))
        });
        if out.is_empty() {
            sh.in_flight.fetch_sub(1, Ordering::AcqRel);
            continue;
        }
        let mut g = sh.st.lock().unwrap_or_else(|e| e.into_inner());
        for o in out {
            g.stats.segments += 1;
            if g.engine.is_none() || !g.cfg.enabled {
                continue;
            }
            g.queue.push_back(o);
            while g.queue.len() > g.cfg.queue_max.max(1) {
                g.queue.pop_front();
                g.stats.dropped += 1;
            }
        }
        drop(g);
        sh.in_flight.fetch_sub(1, Ordering::AcqRel);
        sh.cv.notify_all();
    }
}

fn speech(sh: Arc<Shared>) {
    loop {
        let (job, engine, cfg) = {
            let mut g = sh.st.lock().unwrap_or_else(|e| e.into_inner());
            loop {
                if g.stop {
                    return;
                }
                if let (Some(_), Some(_)) = (g.queue.front(), &g.engine) {
                    break;
                }
                g = sh
                    .cv
                    .wait_timeout(g, Duration::from_millis(100))
                    .map(|r| r.0)
                    .unwrap_or_else(|e| e.into_inner().0);
            }
            let job = g.queue.pop_front().expect("checked");
            g.stats.busy = true;
            (job, g.engine.clone().expect("checked"), g.cfg.clone())
        };
        let (seg, freq, mode) = job;
        let t0 = Instant::now();
        let r = engine.transcribe(&seg.pcm16k, &cfg.speech);
        let rtf = t0.elapsed().as_secs_f64() / seg.dur_sec.max(0.1);
        let mut g = sh.st.lock().unwrap_or_else(|e| e.into_inner());
        g.stats.busy = false;
        g.stats.done += 1;
        g.stats.last_rtf = rtf;
        match r {
            Err(e) => {
                g.stats.errors += 1;
                g.stats.error = e;
            }
            Ok(r) => {
                let mut text = r.text.clone();
                match filter_hallucination(&mut text, &r, seg.dur_sec, &cfg.filter) {
                    Some(why) => {
                        g.stats.filtered += 1;
                        g.stats.last_filter = why.into();
                    }
                    None => {
                        let hits = find_callsigns(&text);
                        let e = TranscriptEntry {
                            start_ms: seg.start_ms,
                            dur_sec: seg.dur_sec,
                            freq_hz: freq,
                            mode,
                            speaker: guess_speaker(&hits).into(),
                            callsigns: hits,
                            text,
                            level_db: seg.level_db,
                        };
                        g.stats.kept += 1;
                        g.entries.push_back(e);
                        while g.entries.len() > cfg.keep.max(1) {
                            g.entries.pop_front();
                        }
                    }
                }
            }
        }
    }
}
