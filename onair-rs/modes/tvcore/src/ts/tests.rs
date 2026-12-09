// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn pes_roundtrip_and_pcr() {
    let data: Vec<u8> = (0..1000u32).map(|i| i as u8).collect();
    let pes = make_pes(0xC0, Some(12.5), &data, false);
    let h = parse_pes_header(&pes).unwrap();
    assert_eq!(h.stream_id, 0xC0);
    assert!((h.pts.unwrap() - 12.5).abs() < 1e-4);
    assert_eq!(&pes[h.payload..], &data[..]);
    let mut pk = Vec::new();
    let mut cc = 0;
    pes_packets(0x101, &pes, &mut cc, Some(90000 * 3), &mut pk);
    assert!((pcr_seconds(&pk[0]).unwrap() - 3.0).abs() < 1e-6);
    let mut a = PesAssembler::new(0x101, 1 << 20);
    let mut got = Vec::new();
    for p in &pk {
        a.push(p, |x| got.push(x.to_vec()));
    }
    assert_eq!(got, vec![pes]);
}

#[test]
fn aligner_resyncs() {
    let mut pk = Vec::new();
    let mut cc = 0;
    section_packets(0x10, &[0x40, 0xF0, 0x00, 1, 2, 3], &mut cc, &mut pk);
    section_packets(0x10, &[0x40, 0xF0, 0x00, 1, 2, 3], &mut cc, &mut pk);
    section_packets(0x10, &[0x40, 0xF0, 0x00, 1, 2, 3], &mut cc, &mut pk);
    let mut bytes = vec![1u8, 2, 3, 0x47, 9];
    for p in &pk {
        bytes.extend_from_slice(p);
    }
    let mut al = TsAligner::new();
    let mut all = Vec::new();
    let mut out = Vec::new();
    for c in bytes.chunks(37) {
        al.feed(c, &mut out);
        all.extend_from_slice(&out);
    }
    assert_eq!(all.len(), 3 * 188);
    assert!(al.resyncs >= 1);
}

#[test]
fn rtp() {
    let mut d = vec![0x80, 33, 0, 5, 0, 0, 0, 0, 0, 0, 0, 1];
    d.extend_from_slice(&[0x47; 188]);
    let (p, seq) = rtp_payload(&d).unwrap();
    assert_eq!((p.len(), seq), (188, 5));
    assert!(rtp_payload(&[0x47; 188]).is_none());
    assert!(rtp_payload(&[0xA0; 12]).is_none());
}
