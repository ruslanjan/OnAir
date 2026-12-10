// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meshtastic network payloads: Store and Forward, Traceroute (RouteDiscovery) and NeighborInfo.

use super::{node_id, node_str, Ctx, Data, Decoded};
use crate::abi::{S2048, S64};
use crate::cfn::format_f;
use crate::pb::{self, Reader};

/// STORE_FORWARD_APP (storeforward.proto): the request/response code and, for a router, its heartbeat or history size.
pub(super) fn store_forward(d: &Data, out: &mut Decoded) {
    let mut r = Reader::new(d.payload);
    let mut rr = 0u64;
    let (mut period, mut secondary, mut hist) = (None::<u64>, 0u64, None::<u64>);
    while let Some(f) = r.next() {
        match (f.num, f.wire) {
            (1, 0) => rr = f.value,
            (3, 2) => {
                let mut m = Reader::new(f.data);
                while let Some(g) = m.next() {
                    if g.num == 1 && g.wire == 0 {
                        hist = Some(g.value);
                    }
                }
            }
            (4, 2) => {
                let mut m = Reader::new(f.data);
                while let Some(g) = m.next() {
                    match (g.num, g.wire) {
                        (1, 0) => period = Some(g.value),
                        (2, 0) => secondary = g.value,
                        _ => {}
                    }
                }
            }
            _ => {}
        }
    }
    let name = match rr {
        1 => "router error",
        2 => "router heartbeat",
        3 => "router ping",
        4 => "router pong",
        5 => "router busy",
        6 => "router history",
        7 => "router stats",
        8 => "text direct",
        9 => "text broadcast",
        64 => "client error",
        65 => "client history request",
        66 => "client stats request",
        67 => "client ping",
        68 => "client pong",
        106 => "client abort",
        _ => "unset",
    };
    out.detail.write(|w| {
        w.str("store and forward: ");
        w.str(name);
        if let Some(p) = period {
            w.str(", every ");
            w.udec(p);
            w.str(" s");
            if secondary != 0 {
                w.str(", secondary");
            }
        }
        if let Some(h) = hist {
            w.str(", ");
            w.udec(h);
            w.str(" messages");
        }
    });
}

/// TRACEROUTE_APP (mesh.proto RouteDiscovery): request or reply, the route as node ids, the SNRs (quarter dB) and the number of hops back.
pub(super) fn traceroute(d: &Data, c: &Ctx, from_id: &S64, out: &mut Decoded) {
    let req = d.want_response || d.request_id == 0;
    let mut back = 0usize;
    let mut n_snr = 0usize;
    let mut n_snr_back = 0usize;
    let mut r = Reader::new(d.payload);
    while let Some(f) = r.next() {
        match f.num {
            2 => pb::each_varint(&f, |_| n_snr += 1),
            3 => pb::each_fixed32(&f, |_| back += 1),
            4 => pb::each_varint(&f, |_| n_snr_back += 1),
            _ => {}
        }
    }
    out.detail.write(|w| {
        w.str(if req { "traceroute request: " } else { "traceroute reply: " });
        if req {
            w.bytes(from_id.as_bytes());
        } else {
            node_str(w, c.to);
        }
        let mut r = Reader::new(d.payload);
        while let Some(f) = r.next() {
            if f.num == 1 {
                pb::each_fixed32(&f, |n| {
                    w.str(" > ");
                    node_id(w, n);
                });
            }
        }
        w.str(" > ");
        if req {
            node_str(w, c.to);
        } else {
            w.bytes(from_id.as_bytes());
        }
        if n_snr > 0 {
            w.str(" (SNR");
            let mut r = Reader::new(d.payload);
            while let Some(f) = r.next() {
                if f.num == 2 {
                    pb::each_varint(&f, |v| {
                        w.byte(b' ');
                        w.fixed(format_f, 1, (v as u32 as i32) as f64 / 4.0);
                    });
                }
            }
            w.str(" dB)");
        }
        if back > 0 {
            w.str(", back ");
            let mut first = true;
            let mut r = Reader::new(d.payload);
            while let Some(f) = r.next() {
                if f.num == 3 {
                    pb::each_fixed32(&f, |n| {
                        if !first {
                            w.str(" > ");
                        }
                        first = false;
                        node_id(w, n);
                    });
                }
            }
            if n_snr_back > 0 {
                w.str(" (SNR");
                let mut r = Reader::new(d.payload);
                while let Some(f) = r.next() {
                    if f.num == 4 {
                        pb::each_varint(&f, |v| {
                            w.byte(b' ');
                            w.fixed(format_f, 1, (v as u32 as i32) as f64 / 4.0);
                        });
                    }
                }
                w.str(" dB)");
            }
        }
    });
}

/// NEIGHBORINFO_APP (mesh.proto NeighborInfo): the number of neighbours, the broadcast interval and every neighbour with its SNR.
pub(super) fn neighbors(d: &Data, out: &mut Decoded) {
    let mut r = Reader::new(d.payload);
    let mut count = 0usize;
    let mut interval = 0u64;
    let mut list = S2048::default();
    while let Some(f) = r.next() {
        if f.num == 3 && f.wire == 0 {
            interval = f.value;
        } else if f.num == 4 && f.wire == 2 {
            let mut nr = Reader::new(f.data);
            let mut id = 0u32;
            let mut snr = 0f32;
            while let Some(g) = nr.next() {
                if g.num == 1 {
                    id = g.value as u32;
                } else if g.num == 2 && g.wire == 5 {
                    snr = g.as_f32();
                }
            }
            let first = list.len == 0;
            let prev = list;
            list.write(|w| {
                w.bytes(prev.as_bytes());
                if !first {
                    w.str(", ");
                }
                node_id(w, id);
                w.byte(b' ');
                w.fixed(format_f, 1, snr as f64);
                w.str(" dB");
            });
            count += 1;
        }
    }
    out.detail.write(|w| {
        w.udec(count as u64);
        w.str(" neighbors");
        if interval > 0 {
            w.str(", every ");
            w.udec(interval);
            w.str(" s");
        }
        if list.len != 0 {
            w.str(": ");
            w.bytes(list.as_bytes());
        }
    });
}
