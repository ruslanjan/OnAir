// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the radio pool (as C++ tests/scan/test_radio_pool.cpp).

use super::*;

fn caps(bw: f64, hop_ms: f64) -> RadioCaps {
    RadioCaps { bandwidth_hz: bw, hop_latency_ms: hop_ms, lo_hz: 24e6, hi_hz: 1766e6 }
}

fn catch(f: f64, data: bool, prio: i32, at: i64) -> Catch {
    Catch { freq_hz: f, mode: if data { "pocsag" } else { "nfm" }.into(), bandwidth_hz: 12_500.0, data_mode: data, priority: prio, at_ms: at }
}

fn role(p: &RadioPool, id: u64) -> RadioRole {
    p.find(id).unwrap().role
}

#[test]
fn the_fastest_radio_scans_and_the_others_take_turns() {
    let mut p = RadioPool::default();
    p.add_radio(1, caps(2.4e6, 50.0));
    assert_eq!(role(&p, 1), RadioRole::Scan, "one radio scans");
    p.add_radio(2, caps(20e6, 1.0)); // a HackRF hops faster
    p.add_radio(3, caps(2.4e6, 50.0));
    assert_eq!(role(&p, 2), RadioRole::Scan);
    assert_eq!(role(&p, 1), RadioRole::Listen);
    assert_eq!(role(&p, 3), RadioRole::Decode);
    assert_eq!(p.scanner_id(), Some(2));
    // the scanner goes away: the next fastest scans
    assert!(p.remove_radio(2));
    assert!(!p.remove_radio(2));
    assert_eq!(p.scanner_id(), Some(1));
}

#[test]
fn catches_go_to_the_right_role_then_park_then_wait() {
    let mut p = RadioPool::default();
    p.add_radio(1, caps(20e6, 1.0));
    p.add_radio(2, caps(2.4e6, 50.0));
    p.add_radio(3, caps(2.4e6, 50.0));
    // voice: the listener; data: the decoder
    assert_eq!(p.on_catch(catch(446e6, false, 0, 1)), Dispatch::Assigned(2));
    assert_eq!(p.on_catch(catch(466e6, true, 0, 2)), Dispatch::Assigned(3));
    // nobody free: the scanner parks
    assert_eq!(p.on_catch(catch(156e6, false, 0, 3)), Dispatch::Parked(1));
    assert!(p.scanner_parked());
    // then the catches wait, priority first
    assert_eq!(p.on_catch(catch(160e6, false, 0, 4)), Dispatch::Queued);
    assert_eq!(p.on_catch(catch(161e6, false, 5, 5)), Dispatch::Queued);
    assert_eq!(p.queued(), 2);
    // out of every radio's range: skipped
    assert_eq!(p.on_catch(catch(3e9, false, 0, 6)), Dispatch::Skipped);
    p.release(2);
    assert_eq!(p.find(2).unwrap().task.as_ref().unwrap().freq_hz, 161e6, "priority first");
    p.release(1);
    assert_eq!(p.find(1).unwrap().task.as_ref().unwrap().freq_hz, 160e6);
    assert_eq!(p.queued(), 0);
}

#[test]
fn user_roles_turn_auto_off() {
    let mut p = RadioPool::default();
    p.add_radio(1, caps(20e6, 1.0));
    p.add_radio(2, caps(2.4e6, 50.0));
    p.set_role(2, RadioRole::Scan);
    assert!(!p.auto_roles());
    assert_eq!(role(&p, 2), RadioRole::Scan);
    assert_eq!(role(&p, 1), RadioRole::Listen, "the old scanner listens");
    // Off: the task goes back to the queue
    assert_eq!(p.on_catch(catch(446e6, false, 0, 1)), Dispatch::Assigned(1));
    p.set_role(1, RadioRole::Off);
    assert_eq!(role(&p, 1), RadioRole::Off);
    assert!(p.find(1).unwrap().task.is_none());
    assert_eq!(p.find(2).unwrap().task.as_ref().map(|t| t.freq_hz), Some(446e6), "the scanner took it");
    p.set_enabled(1, true);
    assert_eq!(role(&p, 1), RadioRole::Listen);
    p.release(2);
    p.set_auto_roles(true);
    assert_eq!(role(&p, 1), RadioRole::Scan);
    assert_eq!(role(&p, 2), RadioRole::Listen);
    assert_eq!(RadioRole::ALL.map(|r| r.name()), ["Scan", "Listen", "Decode", "Off"]);
}
