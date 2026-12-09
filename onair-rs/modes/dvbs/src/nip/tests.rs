// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn documents_round_trip() {
    let t = make_test_stream();
    assert_eq!(parse_nif(&build_nif(&t.nif)), Some(t.nif.clone()));
    assert_eq!(parse_sif(&build_sif(&t.sif)), Some(t.sif.clone()));
    assert_eq!(
        parse_service_list(&build_service_list(&t.list)),
        Some(t.list.clone())
    );
    assert_eq!(
        parse_gateway_config(&build_gateway_config(&t.config)),
        Some(t.config.clone())
    );
    assert_eq!(document_kind(&build_nif(&t.nif)), "nif");
    assert_eq!(document_kind("<x"), "");
    assert!(parse_nif("<!DOCTYPE a [<!ENTITY b \"c\">]><NetworkInformationFile/>").is_none());
}

/// The IP layer alone: two carousel cycles (the first one losing every fifth datagram) give every file of the
/// three sessions, the NIF and the service list.
#[test]
fn stack_from_datagrams() {
    let t = make_test_stream();
    let dg = carousel_datagrams(&t, false);
    let mut n = NipStack::new();
    for cycle in 0..3 {
        for (i, d) in dg.iter().enumerate() {
            if cycle == 0 && i % 5 == 0 {
                continue;
            }
            n.ip(&crate::ip::build_udp_v4(
                d.src, d.dst, d.sport, d.dport, &d.payload, true,
            ));
        }
    }
    let ev = n.take_events();
    let files: Vec<String> = ev
        .iter()
        .filter_map(|e| match e {
            NipEvent::File { info, .. } => Some(info.location.clone()),
            _ => None,
        })
        .collect();
    assert_eq!(files.len(), 4 + 1 + 3, "{files:?}");
    assert_eq!(n.nif.as_ref(), Some(&t.nif));
    assert_eq!(n.service_count(), 2);
    for f in t
        .media_files
        .iter()
        .chain(&t.announce)
        .chain(&t.config_files)
    {
        assert_eq!(
            n.file_data(&f.location),
            Some(&f.data[..]),
            "{}",
            f.location
        );
    }
}
