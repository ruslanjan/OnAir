// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

#[test]
fn frames_round_trip() {
    let m = pack_heartbeat("LY2ABC", "KO24").unwrap();
    let f = unpack_frame(&m, FIRST | LAST);
    assert_eq!(f.display(), "LY2ABC: @HB HEARTBEAT KO24");
    let m = pack_cq("DL1XYZ", "JO62", 0).unwrap();
    assert_eq!(
        unpack_frame(&m, 3).display(),
        "DL1XYZ: @ALLCALL CQ CQ CQ JO62"
    );
    let m = pack_directed("OK1XX", "LY2ABC", 25, -12).unwrap();
    assert_eq!(unpack_frame(&m, 3).display(), "OK1XX: LY2ABC SNR -12");
    let (n, d) = pack_data("HELLO FROM LONDON");
    assert!(n > 5);
    assert_eq!(unpack_frame(&d, 0).text, "HELLO FROM LONDON"[..n]);
    let b = frame_bits(&m, 3);
    assert!(check_crc(&b));
    let cw = encode174(&b);
    let mut llr = [0f32; N];
    for i in 0..N {
        llr[i] = if cw[i] == 1 { 3.0 } else { -3.0 };
    }
    llr[5] = -llr[5];
    llr[100] = -llr[100];
    let mut out = [0u8; N];
    assert_eq!(ldpc_decode(&llr, 40, &mut out), 0);
    assert_eq!(&out[..], &cw[..]);
    assert_eq!(
        grid_to_lat_lon("KO24").map(|(a, b)| (a.round(), b.round())),
        Some((55.0, 25.0))
    );
    assert_eq!(
        unpack_callsign(pack_callsign("@ALLCALL").unwrap().0, false),
        "@ALLCALL"
    );
}
