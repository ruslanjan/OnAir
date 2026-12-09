// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn udp_fragments_reassemble() {
    let payload: Vec<u8> = (0..5000).map(|i| (i * 13) as u8).collect();
    let pk = make_udp_packets(0x0A000001, 0xEF000001, 1234, 5000, &payload, 7, 1500);
    assert!(pk.len() > 3);
    let mut r = IpReceiver::default();
    let mut got = None;
    for p in pk.iter().rev() {
        if let Some(d) = r.push(p) {
            got = Some(d);
        }
    }
    let d = got.unwrap();
    assert_eq!(d.payload, payload);
    assert_eq!((d.dst_ip, d.dst_port, d.src_port), (0xEF000001, 5000, 1234));
    assert_eq!(ip_from_string("224.0.23.60"), Some(LLS_ADDRESS));
    assert_eq!(ip_to_string(LLS_ADDRESS), "224.0.23.60");
}

#[test]
fn slt_round_trip() {
    let xml = r#"<?xml version="1.0"?><SLT xmlns="tag:atsc.org,2016:XMLSchemas/ATSC3/Delivery/SLT/1.0/" bsid="50"><Service serviceId="5004" globalServiceID="urn:x" sltSvcSeqNum="1" majorChannelNo="5" minorChannelNo="4" serviceCategory="1" shortServiceName="TEST"><BroadcastSvcSignaling slsProtocol="1" slsDestinationIpAddress="239.255.10.4" slsDestinationUdpPort="5000" slsSourceIpAddress="172.16.200.1"/></Service></SLT>"#;
    let t = parse_lls_all(&make_lls(1, 0, 3, xml));
    assert_eq!(t.len(), 1);
    let slt = t[0].slt.as_ref().unwrap();
    assert_eq!(slt.bsid, vec![50]);
    let s = &slt.services[0];
    assert_eq!(
        (s.service_id, s.major, s.minor, s.category),
        (5004, 5, 4, 1)
    );
    assert_eq!(s.short_name, "TEST");
    assert_eq!(
        (s.sls_dst_ip, s.sls_dst_port),
        (ip_from_string("239.255.10.4").unwrap(), 5000)
    );
    let big: String = "x".repeat(100_000);
    assert_eq!(
        gunzip(&gzip_stored(big.as_bytes()), 1 << 20).unwrap(),
        big.as_bytes()
    );
    assert!(gunzip(&gzip_stored(big.as_bytes()), 1000).is_none());
    let a = parse_aeat(
        r#"<AEAT><AEA AEAId="1" issuer="x" AEAType="alert" priority="4"><Header effective="t"><EventCode>EAN</EventCode><Location>A</Location><Location>B</Location></Header><AEAText lang="en">Hi</AEAText></AEA></AEAT>"#,
    );
    assert_eq!(a[0].location, "A; B");
    assert_eq!(a[0].text, "Hi");
}

#[test]
fn garbage_does_not_panic() {
    let mut r = IpReceiver::default();
    let mut s = 7u32;
    for i in 0..3000 {
        let mut v: Vec<u8> = (0..(i % 200))
            .map(|_| {
                s = s.wrapping_mul(1103515245).wrapping_add(12345);
                (s >> 16) as u8
            })
            .collect();
        if v.len() > 20 {
            v[0] = 0x45;
            v[9] = 17;
        }
        let _ = r.push(&v);
        let _ = parse_lls_all(&v);
        let _ = gunzip(&v, 1000);
    }
}
