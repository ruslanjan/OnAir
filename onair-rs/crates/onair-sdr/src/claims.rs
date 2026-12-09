// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Which receiver holds which radio (port of
//! `core/src/engine/device_claims.cpp`): a radio can be open in one place
//! only. The key is the driver and its argument text; owner numbers are the
//! caller's (receiver 1, 2, ...; [`TX_OWNER`] and up for the transmitter).

use crate::DeviceInfo;
use std::collections::HashMap;
use std::sync::{Mutex, OnceLock};

/// Owners from this number up are the transmitter.
pub const TX_OWNER: u32 = 1000;

fn held() -> &'static Mutex<HashMap<String, u32>> {
    static H: OnceLock<Mutex<HashMap<String, u32>>> = OnceLock::new();
    H.get_or_init(Default::default)
}

/// The claim key of a radio ("hackrf|serial=...").
pub fn key(driver: &str, args: &str) -> String {
    format!("{driver}|{}", args.trim())
}

pub fn key_of(d: &DeviceInfo) -> String {
    key(&d.driver, &d.args)
}

/// Claims `key` for `owner`. Err(holder) when another owner has it.
/// Claiming again for the same owner is fine.
pub fn claim(key: &str, owner: u32) -> Result<(), u32> {
    let mut h = crate::feed::lock(held());
    match h.get(key) {
        Some(&o) if o != owner => Err(o),
        _ => {
            h.insert(key.to_owned(), owner);
            Ok(())
        }
    }
}

/// Lets go of everything `owner` holds.
pub fn release(owner: u32) {
    crate::feed::lock(held()).retain(|_, o| *o != owner);
}

/// Who holds `key` (None: free).
pub fn holder(key: &str) -> Option<u32> {
    crate::feed::lock(held()).get(key).copied()
}

/// "RX 2" or "the transmitter".
pub fn holder_text(owner: u32) -> String {
    if owner >= TX_OWNER {
        "the transmitter".into()
    } else {
        format!("RX {owner}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_holder_at_a_time() {
        let k = key("hackrf", "serial=claims-test ");
        assert_eq!(k, "hackrf|serial=claims-test");
        assert_eq!(claim(&k, 1), Ok(()));
        assert_eq!(claim(&k, 1), Ok(()));
        assert_eq!(claim(&k, TX_OWNER), Err(1));
        assert_eq!(holder_text(holder(&k).unwrap()), "RX 1");
        release(1);
        assert_eq!(holder(&k), None);
        assert_eq!(claim(&k, TX_OWNER), Ok(()));
        assert_eq!(holder_text(TX_OWNER), "the transmitter");
        release(TX_OWNER);
    }
}
