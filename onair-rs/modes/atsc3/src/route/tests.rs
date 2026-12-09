// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn obj(tsi: u32, toi: u32, data: &[u8], chunk: usize, tol: bool) -> Vec<LctPacket> {
    data.chunks(chunk)
        .enumerate()
        .map(|(i, c)| LctPacket {
            version: 1,
            psi: 2,
            tsi,
            toi,
            code_point: 8,
            start_offset: (i * chunk) as u32,
            transfer_length: tol.then_some(data.len() as u64),
            payload: c.to_vec(),
            ..Default::default()
        })
        .collect()
}

#[test]
fn objects_reassemble() {
    let data: Vec<u8> = (0..10000).map(|i| (i * 31 % 251) as u8).collect();
    let mut pk = obj(3, 9, &data, 1400, true);
    pk.swap(1, 4);
    let mut r = RouteReceiver::default();
    let mut done = Vec::new();
    for p in &pk {
        let q = parse_route_packet(&make_route_packet(p)).unwrap();
        assert_eq!(&q, p);
        r.push(&q, &mut done);
    }
    assert_eq!(done.len(), 1);
    assert_eq!(done[0].data, data);
    // whole boxes without a length end when the next object starts
    let mut boxy = vec![0, 0, 0, 16];
    boxy.extend_from_slice(b"moof12345678");
    for p in obj(4, 1, &boxy, 7, false) {
        r.push(&p, &mut done);
    }
    assert_eq!(done.len(), 1);
    r.push(&obj(4, 2, &boxy, 7, false)[0], &mut done);
    assert_eq!(done.len(), 2);
    assert_eq!(done[1].data, boxy);
    assert_eq!(r.open_bytes(), 7);
}

#[test]
fn multipart_and_stsid() {
    let stsid = r#"<S-TSID xmlns="tag:atsc.org,2016:XMLSchemas/ATSC3/Delivery/S-TSID/1.0/"><RS dIpAddr="239.255.10.4" dPort="5000" sIpAddr="172.16.200.1"><LS tsi="100"><SrcFlow rt="true"><ContentInfo><MediaInfo repId="a0" contentType="audio" lang="en"/></ContentInfo><Payload codePoint="8" formatId="1"/></SrcFlow></LS></RS></S-TSID>"#;
    let mut a = MimePart::default();
    a.headers
        .insert("content-type".into(), "application/s-tsid".into());
    a.body = stsid.as_bytes().to_vec();
    let mut b = MimePart::default();
    b.headers
        .insert("content-type".into(), "application/dash+xml".into());
    b.body = b"<MPD/>".to_vec();
    let doc = make_multipart(&[a.clone(), b], "xyz");
    let parts = parse_multipart(&doc);
    assert_eq!(parts.len(), 2);
    assert_eq!(parts[0], a);
    let mut s = RouteService::new(0xEFFF0A04, 5000);
    for p in obj(0, 1, &crate::ip::gzip_stored(&doc), 500, true) {
        let d = UdpDatagram {
            dst_ip: 0xEFFF0A04,
            dst_port: 5000,
            payload: make_route_packet(&p),
            ..Default::default()
        };
        assert!(s.push(&d).unwrap().is_empty());
    }
    assert!(s.have_stsid);
    assert_eq!(s.mpd, "<MPD/>");
    assert_eq!(s.components.len(), 1);
    assert_eq!(
        (s.components[0].tsi, s.components[0].content_type.as_str()),
        (100, "audio")
    );
}

#[test]
fn garbage_does_not_panic() {
    let mut r = RouteReceiver::default();
    let mut done = Vec::new();
    let mut s = 3u32;
    for i in 0..5000 {
        let v: Vec<u8> = (0..(i % 120))
            .map(|_| {
                s = s.wrapping_mul(1103515245).wrapping_add(12345);
                (s >> 16) as u8
            })
            .collect();
        let mut w = v.clone();
        if w.len() > 20 {
            w[0] = 0x12;
            w[2] = 4;
            w[1] &= 0xB3;
        }
        if let Some(p) = parse_route_packet(&w) {
            r.push(&p, &mut done);
        }
        let _ = parse_multipart(&v);
        let mut docs = Vec::new();
        sls_documents(&v, 0, &mut docs);
    }
    assert!(r.open_bytes() <= MAX_OPEN_BYTES);
}
