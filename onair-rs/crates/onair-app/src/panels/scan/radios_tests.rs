// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the Radios tab: two receivers (two radios) share the pool;
//! the hunt of the scanning one hands a catch to the other, which tunes.

use super::*;
use crate::panels::scan::harness::{Rig, harness};
use crate::panels::scan::hunt_pool::{self, Act};
use egui_kittest::kittest::Queryable;

#[test]
fn two_receivers_get_roles_and_a_catch_moves_to_the_listener() {
    // receiver A has a HackRF (it hops faster: it scans), receiver B a dongle
    let hack = SourceKind::Device { driver: "hackrf".into(), args: "serial=radios-test".into() };
    let rtl = SourceKind::RtlUsb { index: 77 };
    let (a, b) = (inventory::new_reporter(), inventory::new_reporter());
    // the panels of other tests report radios too: only A and B count here
    let _only = inventory::test_only::only(&[a, b]);
    inventory::report_use(a, Some(&hack), "HackRF One", true);
    inventory::report_use(b, Some(&rtl), "RTL-SDR Blog V4", true);

    let mut rig = Rig::new(Box::new(RadiosPanel::new(Sh::default())));
    rig.source = Some(rtl.clone());
    let mut h = harness(rig);
    h.run();
    assert!(h.query_by_label("HackRF One").is_some());
    assert!(h.query_by_label("RTL-SDR Blog V4").is_some());
    assert!(h.query_by_label("Auto roles").is_some());
    assert!(h.query_by_label("Find radios").is_some());
    assert!(h.query_by_label_contains("receiving by this receiver").is_some());
    assert!(h.query_by_label_contains("Radio families").is_some());
    let hk = inventory::key_of(&hack).unwrap();
    assert_eq!(board().role_of(&hk), Some(RadioRole::Scan));
    assert_eq!(board().role_of("rtl|77"), Some(RadioRole::Listen));

    // the hunt of A opens on a signal: the dongle of B takes it
    assert_eq!(hunt_pool::on_open(Some(&hack), 446.00625e6, "nfm"), Act::Skip);
    // the dongle's receiver is not the scanner: it holds as usual
    assert_eq!(hunt_pool::on_open(Some(&rtl), 446.1e6, "nfm"), Act::Hold);
    inventory::report_use(a, Some(&hack), "HackRF One", true);
    inventory::report_use(b, Some(&rtl), "RTL-SDR Blog V4", true);
    h.run();
    // B tunes to the catch; the card shows the task
    assert!(h.state().tunes.contains(&446.00625e6));
    assert!(h.query_by_label_contains("Listening 446.0063 MHz").is_some());
    // Release frees it
    h.get_by_label("Release").click();
    h.run();
    let id = board().id_of("rtl|77");
    assert!(board().pool.find(id).is_some_and(|r| r.task.is_none()));

    // the user picks Scan for the dongle: Auto roles go off
    let mut b2 = board();
    b2.pool.set_role(id, RadioRole::Scan);
    assert!(!b2.pool.auto_roles());
    b2.pool.set_auto_roles(true);
    drop(b2);
    inventory::report_use(a, None, "", false);
    inventory::report_use(b, None, "", false);
}
