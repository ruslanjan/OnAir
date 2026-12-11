// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CMCE PDUs of TETRA (EN 300 392-2 clause 14): call set-up, connect, release and disconnect, transmission grants and short data.

use super::Out;
use crate::abi::{CallInfo, MAX_CALLS};
use crate::bits::Reader;

/// The call set-up PDUs of the CMCE (ETSI EN 300 392-2 clause 14.7), after the MLE protocol discriminator: only the call identifier and the end-to-end
/// encryption flag of the basic service information are kept (D-SETUP type 00111, D-CONNECT 00010, D-DISCONNECT 00100, D-RELEASE 00110; D-TX-CEASED 01001,
/// D-TX-CONTINUE 01010 and D-TX-GRANTED 01011 give only the call id: the call is still going on). Nothing else
/// of the call (priority, content) is read; the group (GSSI) or called (ISSI) address of the MAC header and the calling ISSI of a D-SETUP are kept only when the
/// call's own encryption flag is clear (-1 otherwise). `slots` and `carrier` come from the channel allocation of the MAC-RESOURCE that carried the PDU.
pub(super) fn parse_cmce(r: &mut Reader, slots: i32, carrier: i32, addr: i32, out: &mut Out) {
    let ty = r.get(5);
    if (ty == 8 || ty == 15) && r.ok {
        // D-STATUS and D-SDS-DATA: handed over as bits (the caller's tetra_sds reads them)
        let k = out.blk.n_cmce as usize;
        if k < 2 {
            out.blk.cmce_from[k] = (r.p - 5) as u32;
            out.blk.cmce_to[k] = r.end as u32;
            out.blk.cmce_addr[k] = addr;
            out.blk.n_cmce += 1;
        }
        return;
    }
    let (mut gssi, mut issi) = (-1i32, -1i32);
    let mut cause = -1i32;
    let (kind, id, enc) = match ty {
        7 => {
            // D-SETUP: call id 14, call time-out 4, hook method 1, simplex/duplex 1, basic service information 8 (circuit mode type 3, encryption flag 1, ...)
            let id = r.get(14);
            r.get(4);
            r.get(1);
            r.get(1);
            r.get(3);
            let e = r.bit();
            let comm = r.get(2); // communication type: 0 point to point, 1 point to multipoint, 2 acknowledged, 3 broadcast
            r.get(2);
            if !r.ok {
                return;
            }
            // Transmission grant 2, transmission request permission 1, call priority 4, then the O-bit and the type 2 elements: notification indicator (6),
            // temporary address (24), calling party address type identifier (2: 1 SSI, 2 TSI) with the SSI (24) and for a TSI the extension (24).
            r.get(2);
            r.get(1);
            r.get(4);
            // Party IDs only of a call whose end-to-end encryption flag is clear: an encrypted call keeps none (state only).
            if !e && addr >= 0 && r.ok {
                if comm != 0 {
                    gssi = addr; // a group call: the MAC address is the group (an individual call's is the called party, not kept)
                }
                let mut calling = -1i32;
                if r.bit() {
                    if r.bit() {
                        r.get(6);
                    }
                    if r.bit() {
                        r.get(24);
                    }
                    if r.bit() {
                        let t = r.get(2);
                        if t == 1 || t == 2 {
                            let ssi = r.get(24);
                            if r.ok {
                                calling = ssi as i32;
                            }
                        }
                    }
                }
                if calling >= 0 {
                    issi = calling;
                }
            }
            (1, id, e as i32)
        }
        2 => {
            // D-CONNECT: call id 14, call time-out 4, hook 1, simplex 1, transmission grant 2, transmission request permission 1, call ownership 1,
            // then the O-bit and the type 2 elements: call priority (P-bit, 4) and basic service information (P-bit, 8), each only when present
            let id = r.get(14);
            r.get(4);
            r.get(1);
            r.get(1);
            r.get(2);
            r.get(1);
            r.get(1);
            if !r.ok {
                return;
            }
            let mut enc = -1;
            if r.bit() {
                if r.bit() {
                    r.get(4);
                }
                if r.bit() {
                    r.get(3);
                    let e = r.bit();
                    if r.ok {
                        enc = e as i32;
                    }
                }
            }
            (2, id, enc)
        }
        4 => {
            // D-DISCONNECT (table 14.7.1.6): call id 14 and the disconnect cause; only the call id is kept
            let id = r.get(14);
            if !r.ok {
                return;
            }
            (3, id, -1)
        }
        6 => {
            // D-RELEASE (table 14.12): call id 14, disconnect cause 5 (table 14.55), then the optional notification and facility
            let id = r.get(14);
            let c = r.get(5);
            if !r.ok {
                return;
            }
            cause = c as i32;
            (3, id, -1)
        }
        0 | 1 => {
            // D-ALERT (table 14.4) and D-CALL-PROCEEDING (table 14.5): call id 14, then the set-up phase elements; only the call id is kept
            let id = r.get(14);
            if !r.ok {
                return;
            }
            (if ty == 0 { 5 } else { 6 }, id, -1)
        }
        9 | 10 => {
            // D-TX-CEASED, D-TX-CONTINUE: the call goes on; only the call id
            let id = r.get(14);
            if !r.ok {
                return;
            }
            (4, id, -1)
        }
        11 => {
            // D-TX-GRANTED (table 14.18): call id 14, transmission grant 2, permission 1, encryption control 1, reserved 1; then the O-bit
            // and the type 2 elements: notification (P, 6) and the transmitting party identifier (P, 2) with its SSI (24) and extension (24)
            let id = r.get(14);
            r.get(2);
            r.get(1);
            let e = r.bit();
            r.get(1);
            if !r.ok {
                return;
            }
            let mut enc = -1;
            if !e && r.bit() {
                if r.bit() {
                    r.get(6);
                }
                if r.bit() {
                    let t = r.get(2);
                    if t == 1 || t == 2 {
                        let ssi = r.get(24);
                        if t == 2 {
                            r.get(24);
                        }
                        if r.ok {
                            issi = ssi as i32;
                            enc = 0;
                        }
                    }
                }
            }
            (4, id, enc)
        }
        _ => return,
    };
    let k = out.blk.n_call as usize;
    if k < MAX_CALLS {
        out.blk.call[k] = CallInfo { kind, call_id: id as i32, enc, slots, carrier, gssi, issi, cause };
        out.blk.n_call += 1;
    }
}

/// Names of the disconnect causes of table 14.55 (clause 14.8.18), by 5-bit value; 24 to 31 are reserved.
const DISCONNECT_CAUSES: [&str; 24] = [
    "Cause not defined or unknown",
    "User requested disconnection",
    "Called party busy",
    "Called party not reachable",
    "Called party does not support encryption",
    "Congestion in infrastructure",
    "Not allowed traffic case",
    "Incompatible traffic case",
    "Requested service not available",
    "Pre-emptive use of resource",
    "Invalid call identifier",
    "Call rejected by the called party",
    "No idle CC entity",
    "Expiry of timer",
    "SwMI requested disconnection",
    "Acknowledged service not completed",
    "Unknown TETRA identity",
    "SS-specific disconnection",
    "Unknown external subscriber identity",
    "Call restoration of the other user failed",
    "Called party requires encryption",
    "Concurrent set-up not supported",
    "Called party is under the same DM-GATE of the calling party",
    "Non-call owner requested disconnection",
];

/// The name of a disconnect cause (clause 14.8.18, table 14.55); "Reserved" for the reserved values, "Not stated" for -1.
pub fn disconnect_cause_name(v: i32) -> &'static str {
    match v {
        0..=23 => DISCONNECT_CAUSES[v as usize],
        -1 => "Not stated",
        _ => "Reserved",
    }
}
