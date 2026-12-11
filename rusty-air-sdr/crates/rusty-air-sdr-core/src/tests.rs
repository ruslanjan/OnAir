use super::*;

#[test]
fn mode_id_serde_and_intern() {
    let id = ModeId("ais");
    assert_eq!(serde_json::to_string(&id).unwrap(), "\"ais\"");
    let back: ModeId = serde_json::from_str("\"ais\"").unwrap();
    assert_eq!(back, id);
    // unknown ids load, and the same text gives the same pointer
    let a: ModeId = serde_json::from_str("\"no-such-mode\"").unwrap();
    let b = ModeId::intern("no-such-mode");
    assert_eq!(a, b);
    assert!(std::ptr::eq(a.0, b.0));
    let long = "é".repeat(100);
    assert!(ModeId::intern(&long).0.len() <= 64);
    assert!(serde_json::from_str::<ModeId>("5").is_err());
}

#[test]
fn info_helpers_and_params() {
    let mut i = ModeInfo {
        id: ModeId("usb"),
        name: "USB",
        group: "Receivers & Analysers",
        blurb: "Upper sideband",
        default_frequency: 14.2e6,
        sample_rate: 48e3,
        source_rate: 2.4e6,
        bandwidth: 2800.0,
        band_center: 1400.0,
        audio: true,
        keys: "ssb voice",
    };
    assert_eq!(i.band(), (0.0, 2800.0));
    assert_eq!(i.tuning_step(), 100.0);
    assert!(i.matches("SSB upper"));
    assert!(!i.matches("ssb lower"));
    i.bandwidth = 200e3;
    assert_eq!(i.tuning_step(), 10_000.0);
    i.bandwidth = f64::NAN;
    assert_eq!(i.tuning_step(), 1.0);
    assert!(GROUPS.contains(&i.group));
    assert_eq!(GROUPS.len(), 36);

    assert!(ParamKind::Bool.check("true").is_ok());
    assert!(ParamKind::Bool.check("yes").is_err());
    let k = ParamKind::Int { min: 1, max: 5 };
    assert!(k.check("3").is_ok() && k.check("9").is_err() && k.check("x").is_err());
    let k = ParamKind::Float { min: 0.0, max: 1.0 };
    assert!(k.check("0.5").is_ok() && k.check("NaN").is_err());
    let p = Param::choice("baud", "Baud", "1200", &["512", "1200"]);
    assert!(p.kind.check("512").is_ok() && p.kind.check("9600").is_err());

    let img = ImageOut {
        width: 2,
        height: 1,
        rgba: vec![0; 8],
        ..ImageOut::default()
    };
    assert!(img.is_valid());
    assert!(!ImageOut::default().is_valid());
}

#[test]
fn station_and_output() {
    let s = Station::default().at(54.6872, 25.2797);
    assert_eq!(s.locator().as_deref(), Some("KO24pq"));
    assert_eq!(Station::default().at(91.0, 0.0).position, None);
    assert_eq!(Station::default().at(f64::NAN, 0.0).locator(), None);
    let s = Station::default().at(-90.0, -180.0);
    assert_eq!(s.locator().as_deref(), Some("AA00aa"));
    let s = Station::default().at(90.0, 180.0);
    assert_eq!(s.locator().as_deref(), Some("RR99xx"));

    let mut o = RxOutput::default();
    assert!(o.is_empty());
    o.retune = Some(RetuneRequest::Channel(145.8e6));
    assert!(!o.is_empty());
    o.clear();
    assert!(o.is_empty());
}
