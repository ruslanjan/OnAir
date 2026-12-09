// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

struct Fake(&'static str);
impl SpeechEngine for Fake {
    fn name(&self) -> &str {
        "fake"
    }
    fn transcribe(&self, pcm: &[f32], _o: &SpeechOptions) -> Result<SpeechResult, String> {
        assert!(!pcm.is_empty());
        Ok(SpeechResult {
            text: self.0.into(),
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

#[test]
fn end_to_end_with_a_fake_engine() {
    let t = Transcriber::new(TranscribeConfig {
        enabled: true,
        ..Default::default()
    });
    t.set_engine(Some(Arc::new(Fake("Speedbird 4 7 2 contact London"))));
    let tone: Vec<f32> = (0..16000).map(|i| 0.3 * (i as f32 * 0.3).sin()).collect();
    t.feed(&vec![0.0; 8000], 8000, 118.7e6, "airband", 1000);
    t.feed(&tone, 8000, 118.7e6, "airband", 3000);
    t.feed(&vec![0.0; 16000], 8000, 118.7e6, "airband", 5000);
    assert!(t.wait_idle(Duration::from_secs(10)));
    let e = t.entries();
    assert_eq!(e.len(), 1, "{:?}", t.stats());
    assert_eq!(e[0].callsigns[0].key, "BAW472");
    assert_eq!(e[0].speaker, "ATC");
    assert_eq!(e[0].freq_hz, 118.7e6);
    assert!(t.export_text().contains("118.700 MHz: Speedbird"));
    assert_eq!(t.stats().kept, 1);
}

#[cfg(unix)]
#[test]
fn external_program() {
    let e = ExternalEngine::new(
        "/bin/sh",
        &[
            "-c",
            "test -s \"$0\" && echo '[00:00:00.000 --> 00:00:01.000]  hello {lang}'",
            "{wav}",
        ],
    );
    let r = e
        .transcribe(&[0.1; 1600], &SpeechOptions::default())
        .unwrap();
    assert_eq!(r.text, "hello en");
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
}
