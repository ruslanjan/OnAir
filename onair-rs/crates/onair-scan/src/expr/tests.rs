// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn ev() -> Event {
    Event::new("adsb.decode")
        .at(1_764_497_700.0, "adsb", 1090e6)
        .str("callsign", "DLH4AB")
        .num("altitude_ft", 35_000.0)
        .str("squawk", "7700")
        .num("lat", 54.7)
        .num("lon", 25.3)
}

fn t(src: &str) -> bool {
    let e = ev();
    let env = Env {
        ev: Some(&e),
        now: 1_764_497_700.0, // Sunday 2025-11-30 10:15 UTC
        tz_offset_s: 3600,
        station: Some((54.68, 25.28)),
    };
    Expr::parse(src)
        .unwrap_or_else(|e| panic!("{src}: {e}"))
        .test(&env)
}

#[test]
fn conditions() {
    assert!(t(""));
    assert!(t("squawk == 7700"));
    assert!(t("squawk in ['7500', '7600', 7700]"));
    assert!(t("altitude_ft > 30000 and callsign startswith 'dlh'"));
    assert!(t("freq == 1090MHz"));
    assert!(t("freq_mhz >= 1089.9 && !(mode != 'adsb')"));
    assert!(t("callsign matches 'DLH*'"));
    assert!(t("callsign contains '4a'"));
    assert!(!t("missing > 3"));
    assert!(!t("missing == 0"));
    assert!(t("missing == null"));
    assert!(t("has('lat') and not has('nope')"));
    assert!(t("distance_km(lat, lon) < 5km"));
    assert!(t("within(lat, lon, 54.68, 25.28, 3)"));
    assert!(t("inside(lat, lon, '54,25; 55,25; 55,26; 54,26')"));
    assert!(t("hour() == 11 and minute() == 15 and weekday() == 0"));
    assert!(t("len(callsign) == 6 and upper('a') == 'A'"));
    assert!(t("10 % 3 == 1 and -2 * 3 == -6 and 1 + 2 * 3 == 7"));
    assert!(t("'a' + 1 == 'a1'"));
    assert!(t(
        "round(2.6) == 3 and abs(-1) == 1 and min(1, 2) == 1 and max(1, 2) == 2"
    ));
    assert!(t("num('12') == 12 and str(12) == '12'"));
    assert!(t("bearing_deg(0, 0, 1, 0) == 0"));
    assert!(t("1e3 == 1000 and 2min == 120 and 1nm > 1.8"));
}

#[test]
fn faults_are_false() {
    assert!(!t("1 / 0 == 1"));
    assert!(!t("[1, 2]"));
    assert!(!t("abs('x') == 1"));
}

#[test]
fn syntax_errors() {
    for bad in [
        "(1",
        "1 +",
        "x in 3",
        "foo(1)",
        "abs(1, 2)",
        "distance_km(1, 2, 3)",
        "'abc",
        "12qq",
        "and",
        "1 2",
        "#",
    ] {
        assert!(Expr::parse(bad).is_err(), "{bad}");
    }
    let e = Expr::parse("a == (b").unwrap_err();
    assert_eq!(e.to_string(), "missing ')' at character 8");
    assert!(Expr::parse(&"x".repeat(3000)).is_err());
    assert!(Expr::parse(&("(".repeat(100) + "1" + &")".repeat(100))).is_err());
    let long = (0..400)
        .map(|i| format!("a == {i}"))
        .collect::<Vec<_>>()
        .join(" or ");
    assert!(Expr::parse(&long).is_err());
}

#[test]
fn step_limit() {
    // 499 nodes evaluate quickly: the limit is not hit
    let src = (0..60).map(|_| "1").collect::<Vec<_>>().join(" + ");
    assert!(Expr::parse(&src).unwrap().eval(&Env::default()).is_ok());
}

#[test]
fn glob_and_geo() {
    assert!(glob_match("a*c?e", "ABCDE"));
    assert!(!glob_match("a*c", "abd"));
    assert!(glob_match("*", ""));
    assert!((distance_km(0.0, 0.0, 0.0, 1.0) - 111.195).abs() < 0.01);
    assert!(parse_polygon("1,2; 3,4").is_none());
    assert!(parse_polygon("1,2;3,4;5,x").is_none());
}
