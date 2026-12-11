// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! wfb-ng and OpenHD frames: the 802.11 data frames these links inject in monitor mode (structure only: the video stream is
//! encrypted with keys this program never holds). Port of core/src/xlink/xlink_proto.cpp. Layouts: svpcom/wfb-ng
//! src/wifibroadcast.hpp (GPL-3), OpenHD/wifibroadcast Ieee80211Header.hpp (GPL-3), read and re-implemented.

#[derive(Clone, Debug, Default, PartialEq)]
pub struct WfbFrame {
    pub ok: bool,
    /// true: OpenHD, false: wfb-ng
    pub openhd: bool,
    /// wfb-ng: (link id << 8) + radio port
    pub channel_id: u32,
    pub link_id: u32,
    pub port: u8,
    /// wfb-ng: a session key packet (encrypted)
    pub session: bool,
    /// wfb-ng: FEC block number and fragment index
    pub block: u64,
    pub fragment: u8,
    /// OpenHD: 1 air, 2 ground
    pub openhd_peer: u8,
    /// OpenHD: the nonce carried in the MAC address fields
    pub nonce: u64,
    /// bytes after the 802.11 header
    pub payload: usize,
}

/// `p`: MPDU without FCS. Anything not injected by these links gives ok = false.
pub fn parse_wfb(p: &[u8]) -> WfbFrame {
    let mut f = WfbFrame::default();
    if p.len() < 24 + 9 || p[0] != 0x08 || p[1] & 3 != 1 || p[4..10] != [0xFF; 6] {
        return f;
    }
    let (a2, a3, q) = (&p[10..16], &p[16..22], &p[24..]);
    let m = q.len();
    f.payload = m;
    if a2[0] == 0x57 && a2[1] == 0x42 && a2 == a3 {
        f.channel_id = u32::from_be_bytes([a2[2], a2[3], a2[4], a2[5]]);
        f.link_id = f.channel_id >> 8;
        f.port = (f.channel_id & 0xFF) as u8;
        if q[0] == 1 && m >= 9 + 16 {
            let nonce = q[1..9].iter().fold(0u64, |a, &b| a << 8 | u64::from(b));
            f.block = nonce >> 8;
            f.fragment = (nonce & 0xFF) as u8;
            f.ok = true;
        } else if q[0] == 2 && m >= 25 + 16 {
            f.session = true;
            f.ok = true;
        }
        return f;
    }
    if (a2[0] == 1 || a2[0] == 2) && a3[0] == a2[0] && a2[5] == a3[5] && a2[1..5] != a3[1..5] {
        f.openhd = true;
        f.openhd_peer = a2[0];
        f.port = a2[5];
        let mut nonce = 0u64;
        for i in (0..4).rev() {
            nonce = nonce << 8 | u64::from(a3[1 + i]);
        }
        for i in (0..4).rev() {
            nonce = nonce << 8 | u64::from(a2[1 + i]);
        }
        f.nonce = nonce;
        f.ok = true;
    }
    f
}

/// Test frames, with FCS.
pub fn mac_header(a2: &[u8; 6], a3: &[u8; 6]) -> Vec<u8> {
    let mut f = vec![0x08, 0x01, 0, 0, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF];
    f.extend_from_slice(a2);
    f.extend_from_slice(a3);
    f.extend([0, 0]);
    f
}
pub fn with_fcs(mut f: Vec<u8>) -> Vec<u8> {
    let c = crate::halow::mac::crc32(&f);
    f.extend(c.to_le_bytes());
    f
}
fn wfb_addr(cid: u32) -> [u8; 6] {
    let b = cid.to_be_bytes();
    [0x57, 0x42, b[0], b[1], b[2], b[3]]
}
pub fn wfb_data(cid: u32, block: u64, frag: u8, payload: usize) -> Vec<u8> {
    let a = wfb_addr(cid);
    let mut f = mac_header(&a, &a);
    f.push(1);
    f.extend((block << 8 | u64::from(frag)).to_be_bytes());
    f.extend((0..payload).map(|i| (i * 7 + 3) as u8));
    with_fcs(f)
}
pub fn wfb_session(cid: u32) -> Vec<u8> {
    let a = wfb_addr(cid);
    let mut f = mac_header(&a, &a);
    f.push(2);
    f.extend((0..24 + 64 + 16).map(|i| i as u8));
    with_fcs(f)
}
pub fn openhd(peer: u8, port: u8, nonce: u64, payload: usize) -> Vec<u8> {
    let mut a2 = [peer, 0, 0, 0, 0, port];
    let mut a3 = a2;
    for i in 0..4 {
        a2[1 + i] = (nonce >> (8 * i)) as u8;
        a3[1 + i] = (nonce >> (32 + 8 * i)) as u8;
    }
    let mut f = mac_header(&a2, &a3);
    f.extend((0..payload).map(|i| (i + 1) as u8));
    with_fcs(f)
}
