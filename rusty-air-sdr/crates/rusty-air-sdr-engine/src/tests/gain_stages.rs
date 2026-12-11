// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `Command::SetGainStage`: the stages of a radio one by one, beside the
//! overall gain.

use super::*;
use rusty_air_sdr_core::GainStage;
use std::sync::Mutex;

/// A radio with two stages; the overall gain gives each stage half.
struct StageSource {
    inner: FakeSource,
    lna: f32,
    vga: f32,
    calls: Arc<Mutex<Vec<String>>>,
}

impl Source for StageSource {
    fn sample_rate(&self) -> f64 {
        self.inner.sample_rate()
    }
    fn center_frequency(&self) -> Hz {
        self.inner.center_frequency()
    }
    fn set_center_frequency(&mut self, f: Hz) -> Result<Hz> {
        self.inner.set_center_frequency(f)
    }
    fn set_gain(&mut self, db: Option<f32>) -> Result<()> {
        self.calls.lock().unwrap().push(format!("gain {db:?}"));
        if let Some(db) = db {
            (self.lna, self.vga) = (db / 2.0, db / 2.0);
        }
        Ok(())
    }
    fn gain_stages(&self) -> Vec<GainStage> {
        vec![
            GainStage::new("fake.lna", "LNA", (0.0, 40.0), 8.0, "dB", self.lna),
            GainStage::new("fake.vga", "VGA", (0.0, 62.0), 2.0, "dB", self.vga),
        ]
    }
    fn set_gain_stage(&mut self, key: &str, value: f32) -> Result<()> {
        self.calls.lock().unwrap().push(format!("{key} {value}"));
        match key {
            "fake.lna" => self.lna = value,
            "fake.vga" => self.vga = value,
            _ => return Err(Error::Unsupported(key.into())),
        }
        Ok(())
    }
    fn read(&mut self, out: &mut [Complex32]) -> Result<usize> {
        self.inner.read(out)
    }
    fn is_realtime(&self) -> bool {
        self.inner.is_realtime()
    }
    fn describe(&self) -> String {
        "fake with stages".into()
    }
}

fn values(s: &crate::Snapshot) -> Vec<f32> {
    s.gain_stages.iter().map(|g| g.value).collect()
}

#[test]
fn stages_are_set_one_by_one_and_kept_over_a_gain_and_a_reopen() {
    let calls = Arc::new(Mutex::new(Vec::new()));
    let c2 = calls.clone();
    let (mut f, _) = factories(tone_src(0.0), 1, None);
    f.open_source = Box::new(move |_k: &SourceKind, _r: &crate::deps::OpenRequest| {
        let inner = FakeSource {
            c: tone_src(0.0),
            n: 0,
            center: 100e6,
        };
        let calls = c2.clone();
        Ok(Box::new(StageSource {
            inner,
            lna: 0.0,
            vga: 0.0,
            calls,
        }))
    });
    let e = Engine::spawn_with(cfg(ModeId("ais"), 0.0, false), true, f);
    // automatic gain: the snapshot shows the stages, a kept stage waits
    let s = wait_for(&e, 5.0, |s| s.gain_stages.len() == 2);
    assert_eq!(s.gain_stages[0].key, "fake.lna");
    assert!(e.send(Command::SetGain(Some(40.0))));
    wait_for(&e, 5.0, |s| values(s) == [20.0, 20.0]);
    // one stage: the other keeps its value
    let lna = |v| Command::SetGainStage {
        key: "fake.lna".into(),
        value: v,
    };
    assert!(e.send(lna(Some(32.0))));
    wait_for(&e, 5.0, |s| values(s) == [32.0, 20.0]);
    // a new overall gain: the kept stage is given again after it
    assert!(e.send(Command::SetGain(Some(20.0))));
    wait_for(&e, 5.0, |s| values(s) == [32.0, 10.0]);
    // a stage of another radio is kept without an error
    assert!(e.send(Command::SetGainStage {
        key: "other.mixer".into(),
        value: Some(3.0)
    }));
    // the radio opens again: the gain, then the kept stage
    calls.lock().unwrap().clear();
    assert!(e.send(Command::SetSource(SourceKind::TestSignal(ModeId("nfm")))));
    wait_for(&e, 5.0, |s| {
        calls.lock().unwrap().len() >= 2 && values(s) == [32.0, 10.0]
    });
    assert_eq!(*calls.lock().unwrap(), ["gain Some(20.0)", "fake.lna 32"]);
    assert_eq!(e.snapshot().error, None);
    // forgotten: the overall gain sets that stage again
    assert!(e.send(lna(None)));
    wait_for(&e, 5.0, |s| values(s) == [10.0, 10.0]);
    // automatic gain: the radio's own, no stage is sent
    calls.lock().unwrap().clear();
    assert!(e.send(lna(Some(8.0))));
    wait_for(&e, 5.0, |s| values(s) == [8.0, 10.0]);
    assert!(e.send(Command::SetGain(None)));
    wait_for(&e, 5.0, |_| calls.lock().unwrap().len() >= 2);
    assert_eq!(*calls.lock().unwrap(), ["fake.lna 8", "gain None"]);
}
