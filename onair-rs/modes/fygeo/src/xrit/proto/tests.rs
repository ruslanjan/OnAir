// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// GOES dialect (Elektro-L uses it too): VCDU (892 bytes): 6-byte primary header, 2-byte M_PDU header (11-bit first header pointer), 884
// bytes of packet zone; virtual channel 63 is fill. CP_PDUs (space packets, APID 2047 idle) carry user
// data ending in a CRC-16. A file is the user data of the packets of one APID from a "first" to a
// "last" segment flag: a 10-byte transport header, then the LRIT / HRIT file (primary header type 0,
// secondary headers 1 .. 131, data field). Rice images send one scan line a packet after the header
// packet; the segments of a full disk or mesoscale image (header 128) are put together here.

use super::*;

#[test]
fn headers_round_trip() {
    let h = Headers {
        file_type: 0,
        has_image: true,
        bpp: 8,
        columns: 100,
        lines: 32,
        compression: 1,
        has_nav: true,
        projection: "GEOS(-75.0)".into(),
        cfac: 5,
        lfac: 6,
        coff: 7,
        loff: -8,
        annotation: "OR_ABI-L2-CMIPF-M6C13".into(),
        has_time: true,
        days: 25121,
        ms_of_day: 43200000,
        has_seg: true,
        image_id: 4711,
        seg_seq: 2,
        start_line: 32,
        max_seg: 2,
        max_col: 100,
        max_row: 64,
        has_noaa: true,
        product_id: 16,
        sub_id: 1,
        parameter: 13,
        noaa_compression: 1,
        has_rice: true,
        rice_flags: 49,
        rice_ppb: 16,
        rice_lines: 1,
        data_bits: 800,
        ..Default::default()
    };
    let b = build_headers(&h, Dialect::Goes);
    let mut p = parse_headers(&b, Dialect::Goes).unwrap();
    assert_eq!(p.header_length as usize, b.len());
    p.header_length = 0;
    assert_eq!(p, h);
    assert_eq!(classify(&h), Kind::FullDisk);
    assert!(parse_headers(&b[..20], Dialect::Goes).is_none());
    assert!(parse_headers(&[], Dialect::Goes).is_none());
}

#[test]
fn zip_stored_and_deflated() {
    let body = b"hello hello hello hello";
    let mut z = b"PK\x03\x04".to_vec();
    z.extend_from_slice(&[20, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    z.extend_from_slice(&(body.len() as u32).to_le_bytes());
    z.extend_from_slice(&(body.len() as u32).to_le_bytes());
    z.extend_from_slice(&[1, 0, 0, 0, b'a']);
    z.extend_from_slice(body);
    assert_eq!(unzip_first(&z).unwrap(), (body.to_vec(), "a".to_string()));
    let c = miniz_oxide::deflate::compress_to_vec(body, 6);
    let mut d = z[..30].to_vec();
    d[8] = 8;
    d[18..22].copy_from_slice(&(c.len() as u32).to_le_bytes());
    d.push(b'a');
    d.extend_from_slice(&c);
    assert_eq!(unzip_first(&d).unwrap().0, body.to_vec());
    assert!(unzip_first(b"PK\x03\x04garbage").is_none());
}
