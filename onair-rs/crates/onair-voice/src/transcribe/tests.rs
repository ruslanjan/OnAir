// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::engine::strip_times;
use super::tap::resolve;
use super::transcriber::prompt_for;
use super::whisper_cli::parse_full_json;
use super::*;
use crate::transcript::TranscriptFilter;

/// Gives `text`; for the translation pass it gives `english`.
struct Fake {
    text: &'static str,
    english: &'static str,
    lang: &'static str,
    english_only: bool,
    calls: Mutex<Vec<SpeechOptions>>,
}

fn fake(text: &'static str) -> Arc<Fake> {
    Arc::new(Fake {
        text,
        english: "",
        lang: "",
        english_only: true,
        calls: Mutex::new(Vec::new()),
    })
}

impl SpeechEngine for Fake {
    fn name(&self) -> &str {
        "fake"
    }
    fn english_only(&self) -> bool {
        self.english_only
    }
    fn transcribe(&self, pcm: &[f32], o: &SpeechOptions) -> Result<SpeechResult, String> {
        assert!(!pcm.is_empty());
        self.calls.lock().unwrap().push(o.clone());
        // a real engine takes time: the speed figure must not be zero on a
        // coarse clock
        std::thread::sleep(Duration::from_millis(2));
        Ok(SpeechResult {
            text: if o.translate { self.english } else { self.text }.into(),
            lang: self.lang.into(),
            confidence: 0.9,
            confidence_available: true,
            ..Default::default()
        })
    }
}

#[test]
fn filters() {
    let r = SpeechResult::default();
    let c = FilterConfig::default();
    let mut t = " [BLANK_AUDIO] ".to_owned();
    assert_eq!(filter_hallucination(&mut t, &r, 1.0, &c), Some("junk"));
    let mut t = "Thank you.".to_owned();
    assert_eq!(filter_hallucination(&mut t, &r, 1.0, &c), Some("junk"));
    let mut t = "go around go around go around go around".to_owned();
    assert_eq!(filter_hallucination(&mut t, &r, 3.0, &c), Some("repeat"));
    let mut t = "Lufthansa 123 climb to five thousand, line up line up line up and wait".to_owned();
    assert_eq!(filter_hallucination(&mut t, &r, 5.0, &c), None);
    assert_eq!(t, "Lufthansa 123 climb to five thousand, line up and wait");
    let mut t = "one one one one one one one".to_owned(); // numbers repeat in real speech
    assert_eq!(filter_hallucination(&mut t, &r, 3.0, &c), None);
    let mut t = "a".repeat(100);
    assert_eq!(filter_hallucination(&mut t, &r, 1.0, &c), Some("too fast"));
    let mut t = "hello there".to_owned();
    let bad = SpeechResult {
        avg_logprob: -2.0,
        ..Default::default()
    };
    assert_eq!(
        filter_hallucination(&mut t, &bad, 1.0, &c),
        Some("low confidence")
    );
    let ns = SpeechResult {
        avg_logprob: -1.2,
        no_speech_prob: 0.9,
        ..Default::default()
    };
    assert_eq!(
        filter_hallucination(&mut t, &ns, 1.0, &c),
        Some("no speech")
    );
    assert_eq!(
        strip_times("[00:00:00.000 --> 00:00:02.000]   Hello"),
        "Hello"
    );
}

fn src(mode: &str, domain: &str) -> SourceInfo {
    SourceInfo {
        key: 7,
        freq_hz: 118.7e6,
        mode: mode.into(),
        channel: "118.700 Tower".into(),
        domain: domain.into(),
        reject_music: false,
    }
}

/// One second of quiet, two seconds of a tone, two seconds of quiet.
fn say(t: &Transcriber, s: &SourceInfo, t0: i64) {
    let tone: Vec<f32> = (0..16000).map(|i| 0.3 * (i as f32 * 0.3).sin()).collect();
    t.feed(s, &vec![0.0; 8000], 8000, t0);
    t.feed(s, &tone, 8000, t0 + 2000);
    t.feed(s, &vec![0.0; 16000], 8000, t0 + 4000);
}

#[test]
fn end_to_end_with_a_fake_engine() {
    let store = Arc::new(TranscriptStore::new());
    let t = Transcriber::new(
        TranscribeConfig {
            enabled: true,
            ..Default::default()
        },
        store.clone(),
    );
    let s = src("airband", "aviation");
    say(&t, &s, 1000); // no engine yet: nothing is taken
    // the audio is cut on another thread: it must be cut before the engine
    // is there, or this transmission is transcribed too
    assert!(t.wait_idle(Duration::from_secs(10)));
    let f = fake("Speedbird 4 7 2 contact London");
    t.set_engine(Some(f.clone()));
    t.set_resolver(Some(Box::new(|h| {
        (h.key == "BAW472").then(|| "400ABC".to_owned())
    })));
    let seen = Arc::new(AtomicU64::new(0));
    let seen2 = seen.clone();
    t.set_on_entry(Some(Box::new(move |e| {
        seen2.store(e.id, Ordering::Relaxed);
    })));
    say(&t, &s, 10_000);
    say(&t, &s, 20_000);
    assert!(t.wait_idle(Duration::from_secs(10)));
    let e = store.find(&TranscriptFilter::default(), 0);
    assert_eq!(e.len(), 2, "{:?}", t.stats());
    assert_eq!(
        (
            e[0].callsign.as_str(),
            e[0].speaker.as_str(),
            e[0].aircraft.as_str()
        ),
        ("BAW472", "ATC", "400ABC")
    );
    assert_eq!(
        (
            e[0].mode.as_str(),
            e[0].channel.as_str(),
            e[0].lang.as_str()
        ),
        ("airband", "118.700 Tower", "en")
    );
    assert_eq!((e[1].turn, e[0].turn), (1, 2));
    assert!(e[0].confidence_available && e[0].confidence > 0.8);
    assert_eq!(seen.load(Ordering::Relaxed), e[0].id);
    let st = t.stats();
    assert_eq!((st.kept, st.translated), (2, 0));
    assert!(st.avg_rtf > 0.0);
    let calls = f.calls.lock().unwrap();
    assert!(calls[0].prompt.starts_with("Air traffic control radio."));
    assert!(calls.iter().all(|c| c.language == "en" && !c.translate));
    assert!(!t.active());
}

#[test]
fn translation_pass_and_its_guard() {
    let store = Arc::new(TranscriptStore::new());
    let cfg = TranscribeConfig {
        enabled: true,
        language: "auto".into(),
        translate: true,
        translate_max_rtf: 1e9,
        ..Default::default()
    };
    let t = Transcriber::new(cfg.clone(), store.clone());
    let f = Arc::new(Fake {
        text: "Guten Tag, wie geht es Ihnen heute",
        english: "Good day, how are you today",
        lang: "de",
        english_only: false,
        calls: Mutex::new(Vec::new()),
    });
    t.set_engine(Some(f.clone()));
    let s = src("audio", "general");
    say(&t, &s, 1000);
    assert!(t.wait_idle(Duration::from_secs(10)));
    let e = store.find(&TranscriptFilter::default(), 0);
    assert_eq!(e[0].translation, "Good day, how are you today");
    assert_eq!(e[0].lang, "de");
    assert!(e[0].callsign.is_empty() && e[0].speaker.is_empty());
    {
        let calls = f.calls.lock().unwrap();
        assert_eq!(calls.len(), 2);
        assert_eq!(
            (calls[0].language.as_str(), calls[0].translate),
            ("auto", false)
        );
        assert_eq!(
            (calls[1].language.as_str(), calls[1].translate),
            ("de", true)
        );
        assert_eq!(calls[0].prompt, "");
    }
    // an engine that is slower than the guard allows: no second pass
    t.configure(TranscribeConfig {
        translate_max_rtf: 0.0,
        ..cfg
    });
    say(&t, &s, 10_000);
    assert!(t.wait_idle(Duration::from_secs(10)));
    assert_eq!(
        store.find(&TranscriptFilter::default(), 1)[0].translation,
        ""
    );
    let st = t.stats();
    assert_eq!((st.translated, st.translate_skipped), (1, 1));
}

#[test]
fn routes_and_prompts() {
    let route = |id: &str, feed: bool, mode: &str, domain: &str, channel: &str| Route {
        mode_id: id.into(),
        feed,
        mode: mode.into(),
        domain: domain.into(),
        channel: channel.into(),
        reject_music: mode == "captions",
    };
    let r = [
        route("airband", true, "airband", "aviation", ""),
        route("marine_vhf", false, "marine", "marine", "Marine VHF"),
        route("fm", false, "", "", ""),
        route("*", true, "audio", "general", "Audio"),
    ];
    let a = resolve(&r, "airband", 118.7e6).unwrap();
    assert_eq!(
        (a.mode.as_str(), a.channel.as_str(), a.domain.as_str()),
        ("airband", "118.700", "aviation")
    );
    assert!(resolve(&r, "marine_vhf", 156.8e6).is_none());
    assert!(resolve(&r, "fm", 100e6).is_none());
    let o = resolve(&r, "nfm", 145.5e6).unwrap();
    assert_eq!((o.mode.as_str(), o.channel.as_str()), ("audio", "Audio"));
    assert_ne!(o.key, resolve(&r, "nfm", 145.6e6).unwrap().key);
    assert_ne!(a.key, resolve(&r, "nfm", 118.7e6).unwrap().key);
    assert!(
        resolve(&r[..3], "nfm", 145.5e6).is_none(),
        "no rule: not fed"
    );
    assert!(resolve(&r, "", 1.0).is_none());
    assert!(prompt_for("marine", "").starts_with("Marine VHF radio."));
    assert_eq!(prompt_for("general", "Vilnius"), "Vilnius");
    assert!(prompt_for("aviation", "Vilnius").ends_with("fife. Vilnius"));
}

#[test]
fn whisper_full_json() {
    let j = r#"{"result":{"language":"de"},"transcription":[
      {"text":" Guten Tag.","tokens":[{"text":"[_BEG_]","p":0.1},{"text":" Guten","p":0.8},{"text":" Tag","p":0.6},{"text":"[_TT_50]","p":0.2}]},
      {"text":" Danke.","tokens":[{"text":" Danke","p":1.0}]}]}"#;
    let r = parse_full_json(j).unwrap();
    assert_eq!(r.text, "Guten Tag. Danke.");
    assert_eq!(r.lang, "de");
    assert!(r.confidence_available);
    assert!((r.confidence - 0.8).abs() < 1e-6);
    assert!(r.avg_logprob < 0.0);
    assert!(parse_full_json("{}").is_none());
    let plain = parse_full_json(r#"{"transcription":[{"text":" hi"}]}"#).unwrap();
    assert!(!plain.confidence_available && plain.text == "hi");
}

#[cfg(unix)]
#[test]
fn programs() {
    let e = ExternalEngine::new(
        "/bin/sh",
        &[
            "-c",
            "test -s \"$0\" && echo '[00:00:00.000 --> 00:00:01.000]  hello {lang} {task}'",
            "{wav}",
        ],
    );
    let r = e
        .transcribe(&[0.1; 1600], &SpeechOptions::default())
        .unwrap();
    assert_eq!(r.text, "hello en transcribe");
    assert!(!r.confidence_available);
    let bad = ExternalEngine::new("/nonexistent/whisper", &[]);
    assert!(
        bad.transcribe(&[0.0; 10], &SpeechOptions::default())
            .is_err()
    );
    let fail = ExternalEngine::new("/bin/sh", &["-c", "exit 3"]);
    assert!(
        fail.transcribe(&[0.0; 10], &SpeechOptions::default())
            .is_err()
    );
    // the shell can leave `sleep` behind with the output pipe open: the
    // engine must not wait for it (`sleep 30; :` makes the shell always
    // start `sleep` as a second process)
    let slow = ExternalEngine::new("/bin/sh", &["-c", "sleep 30; :"]);
    slow.abort();
    let t0 = Instant::now();
    assert!(
        slow.transcribe(&[0.0; 10], &SpeechOptions::default())
            .is_err()
    );
    assert!(
        t0.elapsed() < Duration::from_secs(5),
        "an aborted engine returns at once"
    );
    // a stop that comes when `sleep` runs already
    let late = ExternalEngine::new("/bin/sh", &["-c", "sleep 30; :"]);
    let t0 = Instant::now();
    std::thread::scope(|sc| {
        sc.spawn(|| {
            std::thread::sleep(Duration::from_millis(300));
            late.abort();
        });
        assert!(
            late.transcribe(&[0.0; 10], &SpeechOptions::default())
                .is_err()
        );
    });
    assert!(
        t0.elapsed() < Duration::from_secs(5),
        "a left process does not hold the engine"
    );

    // a stand-in for whisper-cli: it writes the full JSON file and shows
    // the arguments it got
    let dir = std::env::temp_dir().join(format!("onair-wcli-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let prog = dir.join("whisper-cli");
    std::fs::write(
        &prog,
        "#!/bin/sh\nargs=\"$*\"\nwhile [ $# -gt 0 ]; do [ \"$1\" = -of ] && of=\"$2\"; shift; done\nprintf '{\"result\":{\"language\":\"lt\"},\"transcription\":[{\"text\":\" %s\",\"tokens\":[{\"text\":\"a\",\"p\":0.5}]}]}' \"$args\" > \"$of.json\"\n",
    )
    .unwrap();
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(&prog, std::fs::Permissions::from_mode(0o755)).unwrap();
    let model = dir.join("ggml-base.bin");
    let w = WhisperCli::new(&prog, &model);
    assert!(!w.english_only());
    let o = SpeechOptions {
        language: "auto".into(),
        translate: true,
        prompt: "Vilnius".into(),
        threads: 3,
    };
    assert!(
        w.transcribe(&[0.1; 1600], &o)
            .unwrap_err()
            .contains("not there")
    );
    std::fs::write(&model, b"x").unwrap();
    let r = w.transcribe(&[0.1; 1600], &o).unwrap();
    assert_eq!(r.lang, "lt");
    assert!((r.confidence - 0.5).abs() < 1e-6);
    for part in [
        "-l auto",
        "-t 3",
        "-mc 0",
        "-np",
        "-nt",
        "-sns",
        "-ojf",
        "-tr",
        "--prompt Vilnius",
        "ggml-base.bin",
    ] {
        assert!(r.text.contains(part), "{part} is not in {}", r.text);
    }
    let en = WhisperCli::new(&prog, dir.join("ggml-base.en.bin"));
    std::fs::write(dir.join("ggml-base.en.bin"), b"x").unwrap();
    assert!(en.english_only());
    let r = en.transcribe(&[0.1; 1600], &o).unwrap();
    assert!(
        r.text.contains("-l en") && !r.text.contains("-tr"),
        "{}",
        r.text
    );
    let left: Vec<_> = std::fs::read_dir(std::env::temp_dir())
        .unwrap()
        .flatten()
        .filter(|e| {
            e.file_name()
                .to_string_lossy()
                .starts_with(&format!("onair-stt-{}-", std::process::id()))
        })
        .collect();
    assert!(left.is_empty(), "temporary files stay: {left:?}");
    let _ = std::fs::remove_dir_all(&dir);
}
