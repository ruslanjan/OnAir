// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The encryption state of the TETRA calls of a carrier, from the call set-up PDUs (for `voice`).

use super::voice::CallEncryption;
use rusty_air_sdr_tetra::abi::CallInfo;

#[derive(Clone, Copy, Default)]
struct Entry {
    valid: bool,
    call_id: i32,
    /// 0 clear, 1 encrypted, -1 not stated.
    enc: i32,
    enc_seen: bool,
    /// The time from which the state of now is true (the first PDU of the call, or the PDU that changed the state
    /// to "clear"), and the time of the newest PDU of the call in this slot.
    since: f64,
    t: f64,
}

/// The encryption state of the call in each downlink timeslot, from the call set-up PDUs (EN 300 392-2 clause 14.7).
/// A slot is clear only when a set-up PDU for the call in that slot said "clear" and the state is fresh. The call is
/// tied to the slot through the channel allocation, and only when it names the carrier that is received.
#[derive(Default)]
pub struct CallTracker {
    slot: [Entry; 4],
    main_carrier: Option<i32>,
}

impl CallTracker {
    /// The state is forgotten this long after the last PDU of the call.
    pub const TTL_SEC: f64 = 20.0;

    pub fn set_main_carrier(&mut self, c: i32) {
        self.main_carrier = Some(c);
    }

    pub fn on_event(&mut self, e: &CallInfo, now: f64) {
        match e.kind {
            3 => {
                for s in self.slot.iter_mut().filter(|s| s.call_id == e.call_id) {
                    s.valid = false;
                }
            }
            4 => {
                // a talk spurt of a call already known: its state is kept as it is
                for s in self.slot.iter_mut() {
                    if s.valid && s.call_id == e.call_id && now - s.t <= Self::TTL_SEC {
                        s.t = now;
                    }
                }
            }
            1 | 2 => {
                if self.main_carrier != Some(e.carrier) || e.slots <= 0 {
                    return;
                }
                for tn in 1..=4 {
                    if e.slots & (1 << (4 - tn)) == 0 {
                        continue;
                    }
                    let s = &mut self.slot[tn - 1];
                    if s.valid && s.call_id == e.call_id && now - s.t <= Self::TTL_SEC {
                        // "encrypted" is believed only after two messages in a row (one bad PDU must not mute a
                        // clear call); "clear" is accepted at once; "not stated" changes nothing
                        if e.enc == 1 {
                            if s.enc_seen {
                                s.enc = 1;
                            }
                            s.enc_seen = true;
                        } else if e.enc == 0 {
                            if s.enc != 0 || s.enc_seen {
                                // the state changes to "clear": it is not true for the bursts before this PDU
                                s.since = now;
                            }
                            s.enc = 0;
                            s.enc_seen = false;
                        }
                        s.t = now;
                    } else {
                        *s = Entry {
                            valid: true,
                            call_id: e.call_id,
                            enc: if e.enc == 0 { 0 } else { -1 },
                            enc_seen: e.enc == 1,
                            since: now,
                            t: now,
                        };
                    }
                }
            }
            _ => {}
        }
    }

    /// The state of the slot at the time `now`: from the PDU that made the state until `TTL_SEC` after the newest
    /// PDU of the call. The set-up PDU is repeated during the call. A burst that came before a repeat in the same
    /// block is still a burst of the known call: when the time of the newest PDU was the limit, each repeat made
    /// the bursts before it "unknown" and cut a hole of up to 0.7 s into the speech. A PDU that changes the state
    /// to "clear" is a new start: no burst before it becomes clear. A state that is too old does not come back.
    fn fresh(&self, tn: usize, now: f64) -> Option<&Entry> {
        let s = self.slot.get(tn.wrapping_sub(1))?;
        (s.valid && now - s.t <= Self::TTL_SEC && now >= s.since).then_some(s)
    }

    pub fn slot_state(&self, tn: usize, now: f64) -> CallEncryption {
        match self.fresh(tn, now) {
            Some(s) if s.enc >= 0 => CallEncryption {
                known: true,
                enc: s.enc == 1,
            },
            // one "encrypted" message is not yet believed, but such a call is not played as "unknown" either
            Some(s) if s.enc_seen => CallEncryption {
                known: false,
                enc: true,
            },
            _ => CallEncryption::default(),
        }
    }

    /// The call identifier of the clear call in the slot.
    pub fn slot_call(&self, tn: usize, now: f64) -> Option<i32> {
        self.fresh(tn, now)
            .filter(|s| s.enc == 0)
            .map(|s| s.call_id)
    }
}
