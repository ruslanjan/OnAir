// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::tap::TranscribeTap;
use super::*;

impl Shared {
    pub(super) fn send(&self, tx: &Sender<Msg>, m: Msg) {
        self.in_flight.fetch_add(1, Ordering::AcqRel);
        if tx.try_send(m).is_err() {
            self.in_flight.fetch_sub(1, Ordering::AcqRel);
            self.audio_dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, State> {
        self.st.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn set_live(&self, g: &State) {
        self.live
            .store(g.cfg.enabled && g.engine.is_some(), Ordering::Relaxed);
    }
}

impl Transcriber {
    /// The entries go to `store`.
    pub fn new(cfg: TranscribeConfig, store: Arc<TranscriptStore>) -> Transcriber {
        let (tx, rx) = bounded::<Msg>(256);
        let shared = Arc::new(Shared {
            st: Mutex::new(State {
                cfg,
                engine: None,
                queue: VecDeque::new(),
                stats: TranscriberStats::default(),
                routes: Arc::new(Vec::new()),
                clock: None,
                on_entry: None,
                resolver: None,
                stop: false,
            }),
            cv: Condvar::new(),
            store,
            live: AtomicBool::new(false),
            routes_ver: AtomicU64::new(1),
            cutting: AtomicBool::new(false),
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

    pub fn store(&self) -> &Arc<TranscriptStore> {
        &self.shared.store
    }

    pub fn configure(&self, mut c: TranscribeConfig) {
        c.threads = c.threads.clamp(1, 16);
        c.queue_max = c.queue_max.max(1);
        let mut g = self.shared.lock();
        if !c.enabled {
            g.queue.clear();
        }
        g.cfg = c;
        self.shared.set_live(&g);
    }

    pub fn config(&self) -> TranscribeConfig {
        self.shared.lock().cfg.clone()
    }

    pub fn set_engine(&self, e: Option<Arc<dyn SpeechEngine>>) {
        let mut g = self.shared.lock();
        if e.is_none() {
            g.queue.clear();
        }
        g.engine = e;
        self.shared.set_live(&g);
    }

    pub fn has_engine(&self) -> bool {
        self.shared.lock().engine.is_some()
    }

    /// What the tap does with the sound of each mode. The first rule that
    /// matches is used; a mode with no rule is not transcribed.
    pub fn set_routes(&self, routes: Vec<Route>) {
        let mut g = self.shared.lock();
        if *g.routes != routes {
            g.routes = Arc::new(routes);
            self.shared.routes_ver.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// The caption track that counts the audio the tap takes (its clock).
    pub fn set_clock(&self, track: Option<Arc<CaptionTrack>>) {
        self.shared.lock().clock = track;
        self.shared.routes_ver.fetch_add(1, Ordering::Relaxed);
    }

    pub fn set_on_entry(&self, cb: Option<OnEntry>) {
        self.shared.lock().on_entry = cb.map(Arc::new);
    }

    pub fn set_resolver(&self, cb: Option<Resolver>) {
        self.shared.lock().resolver = cb.map(Arc::new);
    }

    /// A tap that feeds the receiver's audio under the routes.
    pub fn tap(&self) -> Box<dyn Tap> {
        Box::new(TranscribeTap {
            tx: self.tx.clone(),
            shared: self.shared.clone(),
            freq: 0.0,
            mode: String::new(),
            ver: 0,
            src: None,
            clock: None,
            stopped: false,
        })
    }

    /// Feeds mono audio of a source directly. Never waits.
    pub fn feed(&self, src: &SourceInfo, mono: &[f32], rate: u32, wall_ms: i64) {
        if mono.is_empty() || !self.shared.live.load(Ordering::Relaxed) {
            return;
        }
        let m = Msg::Audio {
            src: Arc::new(src.clone()),
            mono: mono.to_vec(),
            rate,
            wall_ms,
        };
        self.shared.send(&self.tx, m);
    }

    /// The channel went away: finish its transmission.
    pub fn end_source(&self, key: i64, wall_ms: i64) {
        self.shared.send(&self.tx, Msg::End { key, wall_ms });
    }

    pub fn stats(&self) -> TranscriberStats {
        let g = self.shared.lock();
        let mut s = g.stats.clone();
        s.queued = g.queue.len();
        s.audio_dropped = self.shared.audio_dropped.load(Ordering::Relaxed);
        s
    }

    /// A transmission is being cut or transcribed now.
    pub fn active(&self) -> bool {
        let g = self.shared.lock();
        !g.queue.is_empty() || g.stats.busy || self.shared.cutting.load(Ordering::Relaxed)
    }

    /// Waits until the audio queue and the transmission queue are empty and
    /// nothing runs (tests), at most `max`.
    pub fn wait_idle(&self, max: Duration) -> bool {
        let t0 = Instant::now();
        while t0.elapsed() < max {
            {
                let g = self.shared.lock();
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
}

impl Drop for Transcriber {
    fn drop(&mut self) {
        let engine = {
            let mut g = self.shared.lock();
            g.stop = true;
            g.queue.clear();
            g.engine.clone()
        };
        // a transcription in progress must not make the program wait
        if let Some(e) = engine {
            e.abort();
        }
        self.shared.cv.notify_all();
        for t in self.threads.drain(..) {
            let _ = t.join();
        }
    }
}

struct Src {
    seg: VoiceSegmenter,
    turn: u32,
    info: Arc<SourceInfo>,
}

fn cutter(sh: Arc<Shared>, rx: Receiver<Msg>) {
    let mut srcs: HashMap<i64, Src> = HashMap::new();
    loop {
        let m = match rx.recv_timeout(Duration::from_millis(50)) {
            Ok(m) => m,
            Err(crossbeam_channel::RecvTimeoutError::Timeout) => {
                if sh.lock().stop {
                    return;
                }
                continue;
            }
            Err(_) => return,
        };
        let mut out: Vec<(Arc<SourceInfo>, VoiceSegment)> = Vec::new();
        match m {
            Msg::End { key, wall_ms } => {
                if let Some(mut s) = srcs.remove(&key) {
                    s.seg.flush(wall_ms, &mut |g| out.push((s.info.clone(), g)));
                    // keep the turn counter of the channel
                    srcs.insert(key, s);
                }
            }
            Msg::Audio {
                src,
                mono,
                rate,
                wall_ms,
            } => {
                if srcs.len() > 64 {
                    srcs.retain(|k, s| *k == src.key || s.seg.active());
                }
                // a new rate starts a new segmenter (new options too: they
                // apply from the next channel)
                if srcs
                    .get(&src.key)
                    .is_some_and(|s| s.seg.rate() != rate.max(1000))
                {
                    let mut old = srcs.remove(&src.key).expect("checked");
                    old.seg
                        .flush(wall_ms, &mut |g| out.push((old.info.clone(), g)));
                }
                let s = srcs.entry(src.key).or_insert_with(|| {
                    let mut o = sh.lock().cfg.segmenter.clone();
                    o.reject_music |= src.reject_music;
                    Src {
                        seg: VoiceSegmenter::new(rate, o),
                        turn: 0,
                        info: src.clone(),
                    }
                });
                s.info = src.clone();
                s.seg
                    .push(&mono, wall_ms, &mut |g| out.push((src.clone(), g)));
            }
        }
        sh.cutting
            .store(srcs.values().any(|s| s.seg.active()), Ordering::Relaxed);
        if !out.is_empty() {
            let mut g = sh.lock();
            for (info, seg) in out {
                if seg.music {
                    g.stats.music_skipped += 1;
                    continue;
                }
                g.stats.segments += 1;
                if g.engine.is_none() || !g.cfg.enabled {
                    continue;
                }
                let turn = srcs.get_mut(&info.key).map_or(1, |s| {
                    s.turn += 1;
                    s.turn
                });
                // the oldest is the least useful now
                while g.queue.len() >= g.cfg.queue_max.max(1) {
                    g.queue.pop_front();
                    g.stats.dropped += 1;
                }
                g.queue.push_back(Job {
                    src: info,
                    seg,
                    turn,
                });
            }
            drop(g);
            sh.cv.notify_all();
        }
        sh.in_flight.fetch_sub(1, Ordering::AcqRel);
    }
}

/// The built-in prompt of a domain and the user's addition.
pub(super) fn prompt_for(domain: &str, extra: &str) -> String {
    let p = match domain {
        "aviation" => {
            "Air traffic control radio. Lufthansa, Speedbird, Ryanair, Wizz, Emirates, Delta, November, alpha bravo charlie, cleared to land, runway two five left, heading, flight level, QNH, squawk, taxi, hold short, line up and wait, wilco, roger, niner, tree, fife."
        }
        "marine" => {
            "Marine VHF radio. Mayday, Pan-pan, Securite, channel sixteen, Coast Guard, vessel, position, over, out."
        }
        _ => "",
    };
    [p, extra]
        .iter()
        .filter(|s| !s.is_empty())
        .copied()
        .collect::<Vec<_>>()
        .join(" ")
}

fn speech(sh: Arc<Shared>) {
    loop {
        let (job, engine, cfg, avg_rtf) = {
            let mut g = sh.lock();
            loop {
                if g.stop {
                    return;
                }
                if !g.queue.is_empty() && g.engine.is_some() {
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
            (
                job,
                g.engine.clone().expect("checked"),
                g.cfg.clone(),
                g.stats.avg_rtf,
            )
        };
        if let Some(e) = process(&sh, &job, engine.as_ref(), &cfg, avg_rtf) {
            publish(&sh, &job, e);
        }
        // only now is the job complete: `wait_idle` and `active` must not
        // see an idle transcriber before the entry is in the store
        sh.lock().stats.busy = false;
    }
}

/// Adds the call signs to an entry, stores it and tells the listener.
fn publish(sh: &Shared, job: &Job, mut e: TranscriptEntry) {
    let (resolver, on_entry) = {
        let g = sh.lock();
        (g.resolver.clone(), g.on_entry.clone())
    };
    if job.src.domain == "aviation" {
        let hits = find_callsigns(&e.text);
        for h in &hits {
            match h.kind {
                CallsignKind::Flight if e.callsign.is_empty() => e.callsign = h.key.clone(),
                CallsignKind::Reg if e.reg.is_empty() => e.reg = h.key.clone(),
                _ => {}
            }
        }
        e.speaker = guess_speaker(&hits).into();
        if let Some(res) = resolver {
            e.aircraft = hits.iter().find_map(|h| res(h)).unwrap_or_default();
        }
    }
    e.id = sh.store.add(e.clone());
    if let Some(cb) = on_entry {
        cb(&e);
    }
}

/// Runs the engine and the filters on one transmission and counts it.
/// None: nothing to keep.
fn process(
    sh: &Shared,
    job: &Job,
    engine: &dyn SpeechEngine,
    cfg: &TranscribeConfig,
    avg_rtf: f64,
) -> Option<TranscriptEntry> {
    let seg = &job.seg;
    let english = engine.english_only();
    let mut so = SpeechOptions {
        language: if english {
            "en".into()
        } else {
            cfg.language.clone()
        },
        translate: false,
        prompt: prompt_for(&job.src.domain, &cfg.extra_prompt),
        threads: cfg.threads,
    };
    let t0 = Instant::now();
    let r = engine.transcribe(&seg.pcm16k, &so);
    // the performance guard looks at the first pass only
    let elapsed = t0.elapsed().as_secs_f64();
    let audio_sec = seg.pcm16k.len() as f64 / 16000.0;
    let mut text = r.as_ref().map(|r| r.text.clone()).unwrap_or_default();
    let why = r
        .as_ref()
        .ok()
        .and_then(|r| filter_hallucination(&mut text, r, seg.dur_sec, &cfg.filter));
    // live translation: a second pass, only for foreign speech, and not
    // when the engine is too slow already
    let (mut translation, mut skipped) = (String::new(), false);
    if let Ok(r) = &r
        && cfg.translate
        && !english
        && so.language != "en"
        && r.lang != "en"
    {
        if avg_rtf > cfg.translate_max_rtf {
            skipped = true;
        } else if why.is_none() {
            so.translate = true;
            if so.language == "auto" && !r.lang.is_empty() {
                so.language = r.lang.clone(); // no second detection
            }
            if let Ok(tr) = engine.transcribe(&seg.pcm16k, &so) {
                let mut t2 = tr.text.clone();
                if filter_hallucination(&mut t2, &tr, seg.dur_sec, &cfg.filter).is_none() {
                    translation = t2;
                }
            }
            so.language = cfg.language.clone();
        }
    }
    let mut g = sh.lock();
    let st = &mut g.stats;
    st.done += 1;
    st.translated += u64::from(!translation.is_empty());
    st.translate_skipped += u64::from(skipped);
    if audio_sec > 0.0 {
        st.last_rtf = elapsed / audio_sec;
        st.avg_rtf = if st.avg_rtf == 0.0 {
            st.last_rtf
        } else {
            st.avg_rtf * 0.8 + st.last_rtf * 0.2
        };
    }
    let r = match r {
        Err(e) => {
            st.errors += 1;
            st.error = e;
            return None;
        }
        Ok(r) => r,
    };
    if let Some(why) = why {
        st.filtered += 1;
        st.last_filter = why.into();
        return None;
    }
    st.kept += 1;
    Some(TranscriptEntry {
        wall: seg.start_ms / 1000,
        start_ms: seg.start_ms,
        freq_hz: job.src.freq_hz,
        mode: job.src.mode.clone(),
        channel: job.src.channel.clone(),
        dur_sec: seg.dur_sec,
        text,
        lang: if r.lang.is_empty() && so.language != "auto" {
            so.language.clone()
        } else {
            r.lang
        },
        translation,
        confidence: r.confidence,
        confidence_available: r.confidence_available,
        turn: job.turn,
        ..Default::default()
    })
}
