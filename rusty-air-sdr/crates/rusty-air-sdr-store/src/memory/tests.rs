// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn freq_text_and_parse() {
    assert_eq!(freq_mhz_text(162_400_000), "162.400");
    assert_eq!(freq_mhz_text(162_412_500), "162.4125");
    assert_eq!(freq_mhz_text(7_074_001), "7.074001");
    assert_eq!(parse_freq("162.4"), Some(162_400_000));
    assert_eq!(parse_freq("162,4"), Some(162_400_000));
    assert_eq!(parse_freq("162.4 MHz"), Some(162_400_000));
    assert_eq!(parse_freq("146520 kHz"), Some(146_520_000));
    assert_eq!(parse_freq("7074000"), Some(7_074_000));
    assert_eq!(parse_freq("1.2GHz"), Some(1_200_000_000));
    assert_eq!(parse_freq("abc"), None);
    assert_eq!(parse_freq("12 parsecs"), None);
    assert_eq!(parse_freq("-5"), None);
    assert_eq!(parse_freq(""), None);
}

fn sample() -> MemoryBank {
    let mut b = MemoryBank::default();
    let mut m = Memory::new("NOAA 1", 162_400_000, "fm");
    m.tags = "weather, noaa".into();
    m.group = "Weather".into();
    b.add(m, DupPolicy::Keep, 100);
    let mut m = Memory::new("AIS A", 161_975_000, "ais");
    m.favourite = true;
    m.group = "Marine".into();
    m.has_gain = true;
    m.lna = 24;
    m.vga = 20;
    m.amp = true;
    m.gain_db = 33.5;
    m.options.insert("width".into(), "a=b;c%".into());
    m.colour = 0x12ab34;
    m.notes = "quote \" and, comma\nline".into();
    b.add(m, DupPolicy::Keep, 100);
    b.add(
        Memory::new("FT8 20m", 14_074_000, "ft8"),
        DupPolicy::Keep,
        100,
    );
    b
}

#[test]
fn bank_model() {
    let mut b = sample();
    assert_eq!(b.len(), 3);
    // duplicates
    let (w, id) = b.add(Memory::new("x", 162_400_000, "fm"), DupPolicy::Skip, 0);
    assert_eq!((w, id), (MemoryAdd::Duplicate, 1));
    let mut up = b.find(1).unwrap().clone();
    up.name = "NOAA renamed".into();
    up.notes = "n".into();
    up.created = 5;
    b.add(up, DupPolicy::Update, 0);
    assert_eq!(b.find(1).unwrap().name, "NOAA renamed");
    assert_eq!(b.find(1).unwrap().created, 100);
    // search
    let q = |t: &str| MemoryQuery {
        text: t.into(),
        ..Default::default()
    };
    assert_eq!(b.search(&q("162")), vec![0]);
    assert_eq!(b.search(&q("161.9")), vec![1]);
    assert_eq!(b.search(&q("weather")), vec![0]);
    let tq = MemoryQuery {
        tag: "NOAA".into(),
        ..Default::default()
    };
    assert_eq!(b.search(&tq), vec![0]);
    assert_eq!(
        b.view(&MemoryQuery::default(), MemorySort::Frequency, false, false),
        vec![2, 1, 0]
    );
    assert_eq!(
        b.view(&MemoryQuery::default(), MemorySort::Name, false, true),
        vec![1, 2, 0]
    );
    // remove and undo
    let (m, pos) = b.remove(2).unwrap();
    assert_eq!(b.len(), 2);
    b.restore(m, pos);
    assert_eq!(b.all()[1].id, 2);
    assert!(b.move_to(0, 2));
    assert_eq!(b.all()[2].id, 1);
    b.touch(3, 500);
    b.touch(1, 600);
    assert_eq!(b.recent(5), vec![2, 1]);
    assert_eq!(b.groups(), vec!["Marine".to_string(), "Weather".into()]);
    b.sort_in_place(MemorySort::Frequency, false);
    assert_eq!(b.all()[0].freq_hz, 14_074_000);
}

fn same(a: &Memory, b: &Memory) -> bool {
    let mut a = a.clone();
    a.id = b.id;
    a == *b
}

#[test]
fn json_and_csv_round_trip() {
    let b = sample();
    let mut c = MemoryBank::default();
    let rep = c.from_json(&b.to_json());
    assert!(rep.ok() && rep.loaded == 3, "{rep:?}");
    for (x, y) in b.all().iter().zip(c.all()) {
        assert!(same(x, y), "{x:?}\n{y:?}");
    }
    let mut d = MemoryBank::default();
    let rep = d.import_text(&b.to_csv(), DupPolicy::Keep, "");
    assert_eq!(rep.loaded, 3, "{rep:?}");
    for (x, y) in b.all().iter().zip(d.all()) {
        assert!(same(x, y), "{x:?}\n{y:?}");
    }
}

/// Files as the C++ program writes them (memory_io.cpp).
#[test]
fn reads_the_cpp_files() {
    let json = r#"{"format":"rusty-air-sdr-memories","version":1,"memories":[
{"freqHz":162400000,"name":"NOAA","mode":"fm","family":3,"sampleRateHz":2400000,"gain":{"lna":16,"vga":20,"amp":false,"db":0},"options":{"deemph":"75"},"group":"WX","tags":"a,b","colour":16711680,"lastUsed":1700000000,"created":1690000000,"favourite":true,"scan":true,"dwellSec":2.5},
{"name":"no frequency"},
{"freqHz":"446006250","mode":"nfm","futureField":[1,2]}
]}"#;
    let mut b = MemoryBank::default();
    let rep = b.from_json(json);
    assert_eq!((rep.loaded, rep.skipped), (2, 1));
    let m = &b.all()[0];
    assert_eq!(m.family, 3);
    assert!(m.has_gain && m.lna == 16 && !m.amp);
    assert_eq!(m.options["deemph"], "75");
    assert_eq!(m.colour, 0xFF0000);
    assert!(m.favourite && m.scan);
    assert_eq!(m.dwell_sec, 2.5);
    assert_eq!(b.all()[1].freq_hz, 446_006_250);

    let csv = "name;frequency_mhz;mode;lna;vga;amp;gain_db;group;colour;favourite;options\r\n\
                   \"Tower; main\";118,100;am;8;10;1;;Air;#00FF00;x;\"squelch=-60;mode%3Dx=y%25\"\r\n\
                   bad;;am\r\n";
    let mut b = MemoryBank::default();
    let rep = b.import_text(csv, DupPolicy::Keep, "Default");
    assert_eq!((rep.loaded, rep.skipped), (1, 1), "{rep:?}");
    let m = &b.all()[0];
    assert_eq!(m.name, "Tower; main");
    assert_eq!(m.freq_hz, 118_100_000);
    assert!(m.has_gain && m.amp && m.lna == 8);
    assert_eq!(m.colour, 0x00FF00);
    assert!(m.favourite);
    assert_eq!(m.options["squelch"], "-60");
    assert_eq!(m.options["mode=x"], "y%");

    // plain lines, no header: MHz, kHz, Hz and name first
    let mut b = MemoryBank::default();
    let rep = b.import_text(
        "145.500,Calling\n7074 kHz,FT8\nPMR 1,446.00625\n",
        DupPolicy::Keep,
        "",
    );
    assert_eq!(rep.loaded, 3);
    assert_eq!(b.all()[1].freq_hz, 7_074_000);
    assert_eq!(b.all()[2].name, "PMR 1");
    assert_eq!(b.all()[2].freq_hz, 446_006_250);
}

#[test]
fn damaged_json_loads_what_it_can() {
    let b = sample();
    let text = b.to_json();
    let cut = &text[..text.len() - 20];
    let mut c = MemoryBank::default();
    let rep = c.from_json(cut);
    assert!(rep.ok());
    assert_eq!(c.len(), 2); // the 3rd is cut
    let mut c = MemoryBank::default();
    assert!(!c.from_json("{\"memories\":[{\"freq").ok());
    assert!(!c.from_json("nonsense").ok());
    assert!(!c.import_text("", DupPolicy::Keep, "").ok());
}

#[test]
fn save_load_corrupt() {
    let d = crate::util::TempDir::new("mem");
    let p = d.path().join("memories.json");
    let b = sample();
    b.save(&p).unwrap();
    let mut c = MemoryBank::default();
    assert_eq!(c.load(&p).loaded, 3);
    std::fs::write(&p, "{{{{").unwrap();
    let rep = c.load(&p);
    assert!(!rep.ok());
    assert!(d.path().join("memories.json.corrupt").exists());
    assert_eq!(c.load(&d.path().join("missing.json")).loaded, 0);
}

#[derive(Default)]
struct Host(Vec<String>);
impl MemoryHost for Host {
    fn has_mode(&self, m: &str) -> bool {
        m != "nope"
    }
    fn set_mode(&mut self, m: &Memory) -> Result<(), String> {
        self.0.push(format!("mode {}", m.mode));
        Ok(())
    }
    fn set_option(&mut self, k: &str, v: &str) {
        self.0.push(format!("opt {k}={v}"));
    }
    fn set_gains(&mut self, m: &Memory) {
        self.0.push(format!("gain {}", m.lna));
    }
    fn set_sample_rate(&mut self, hz: f64) {
        self.0.push(format!("rate {hz}"));
    }
    fn set_frequency(&mut self, hz: u64) {
        self.0.push(format!("freq {hz}"));
    }
}

#[test]
fn recall_order() {
    let mut m = Memory::new("x", 100_000_000, "fm");
    m.options.insert("a".into(), "1".into());
    m.has_gain = true;
    m.lna = 8;
    m.sample_rate_hz = 2e6;
    let mut h = Host::default();
    let r = recall(&mut h, &m, true);
    assert!(r.ok && r.mode_changed);
    assert_eq!(
        h.0,
        [
            "mode fm",
            "opt a=1",
            "gain 8",
            "rate 2000000",
            "freq 100000000"
        ]
    );
    let mut h = Host::default();
    recall(&mut h, &m, false);
    assert_eq!(h.0, ["freq 100000000"]);
    m.mode = "nope".into();
    let mut h = Host::default();
    let r = recall(&mut h, &m, true);
    assert!(!r.ok && h.0.is_empty());
}
