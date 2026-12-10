// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Rigs and rotators named by text: `key=value` pairs split by `,` or `;`.
//!
//! - `kind=rigctld,host=127.0.0.1,port=4532`
//! - `kind=civ,device=/dev/ttyUSB0,baud=19200,addr=94` (address in hex, or
//!   `model=IC-7300`)
//! - `kind=kenwood|elecraft|yaesu,device=COM3,baud=38400`
//! - CAT over TCP (ser2net, a remote rig): `host=` and `port=` in place of `device=`
//! - `kind=rotctld,host=...,port=4533`; `kind=gs232,device=/dev/ttyUSB1,baud=9600`

use crate::kenwood::{Dialect, Kenwood};
use crate::link::{self, Link};
use crate::{Rig, Rotator, civ, gs232, rigctld, rotctld};
use rusty_air_sdr_core::{Error, Result};
use std::collections::HashMap;

/// The pairs of a spec (keys in lower case).
pub fn parse(text: &str) -> HashMap<String, String> {
    text.split([',', ';'])
        .filter_map(|p| {
            let (k, v) = p.split_once('=')?;
            Some((k.trim().to_ascii_lowercase(), v.trim().to_owned()))
        })
        .collect()
}

fn num<T: std::str::FromStr>(m: &HashMap<String, String>, k: &str, def: T) -> Result<T> {
    m.get(k).map_or(Ok(def), |v| {
        v.parse()
            .map_err(|_| Error::Format(format!("{k}={v} is not a number")))
    })
}

/// The link of a CAT rig or GS-232 rotator: a serial port or TCP.
fn byte_link(m: &HashMap<String, String>, baud: u32) -> Result<(Box<dyn Link>, String)> {
    if let Some(d) = m.get("device") {
        return Ok((link::serial(d, num(m, "baud", baud)?)?, d.clone()));
    }
    if let Some(h) = m.get("host") {
        let p: u16 = num(m, "port", 0)?;
        if p == 0 {
            return Err(Error::Format("give port= with host=".into()));
        }
        return Ok((Box::new(link::tcp(h, p)?), format!("{h}:{p}")));
    }
    Err(Error::Format(
        "give device= (a serial port) or host= and port=".into(),
    ))
}

/// Opens a rig. Waits for the connection (up to a few seconds).
pub fn open_rig(text: &str) -> Result<Box<dyn Rig>> {
    let m = parse(text);
    let kind = m.get("kind").map_or("rigctld", String::as_str);
    Ok(match kind {
        "rigctld" | "hamlib" => Box::new(rigctld::Rigctld::connect(
            m.get("host").map_or("127.0.0.1", String::as_str),
            num(&m, "port", rigctld::DEFAULT_PORT)?,
        )?),
        "civ" | "icom" => {
            let addr = match (m.get("addr"), m.get("model")) {
                (Some(a), _) => u8::from_str_radix(a.trim_start_matches("0x"), 16)
                    .map_err(|_| Error::Format(format!("addr={a}: a hex byte, like 94")))?,
                (None, Some(model)) => civ::ADDRESSES
                    .iter()
                    .find(|x| x.0.eq_ignore_ascii_case(model))
                    .map(|x| x.1)
                    .ok_or_else(|| {
                        Error::Format(format!("unknown Icom model {model}: give addr="))
                    })?,
                (None, None) => 0x94,
            };
            let (l, where_) = byte_link(&m, 19_200)?;
            let mut c = civ::Civ::new(l, addr, format!("Icom {addr:02X}h on {where_}"));
            if let Some(ctrl) = m.get("ctrl") {
                c.ctrl = u8::from_str_radix(ctrl.trim_start_matches("0x"), 16)
                    .map_err(|_| Error::Format(format!("ctrl={ctrl}: a hex byte")))?;
            }
            Box::new(c)
        }
        k => {
            let d = Dialect::parse(k)
                .ok_or_else(|| Error::Unsupported(format!("rig kind \"{k}\" is not known")))?;
            let (l, where_) = byte_link(&m, 38_400)?;
            Box::new(Kenwood::new(l, d, format!("{k} CAT on {where_}")))
        }
    })
}

/// Opens a rotator.
pub fn open_rotator(text: &str) -> Result<Box<dyn Rotator>> {
    let m = parse(text);
    let kind = m.get("kind").map_or("rotctld", String::as_str);
    Ok(match kind {
        "rotctld" | "hamlib" => Box::new(rotctld::Rotctld::connect(
            m.get("host").map_or("127.0.0.1", String::as_str),
            num(&m, "port", rotctld::DEFAULT_PORT)?,
        )?),
        "gs232" | "yaesu" => {
            let (l, where_) = byte_link(&m, 9_600)?;
            Box::new(gs232::Gs232::new(l, format!("GS-232 on {where_}")))
        }
        k => {
            return Err(Error::Unsupported(format!(
                "rotator kind \"{k}\" is not known"
            )));
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn specs() {
        let m = parse("kind=civ; device=/dev/ttyUSB0, baud=9600");
        assert_eq!(m["kind"], "civ");
        assert_eq!(m["baud"], "9600");
        assert!(matches!(
            open_rig("kind=nope,device=x"),
            Err(Error::Unsupported(_))
        ));
        assert!(matches!(open_rig("kind=kenwood"), Err(Error::Format(_))));
        assert!(matches!(
            open_rig("kind=civ,model=IC-1,device=x"),
            Err(Error::Format(_))
        ));
        assert!(open_rig("kind=civ,device=/dev/no-such-port-zz").is_err());
        assert!(matches!(open_rotator("kind=x"), Err(Error::Unsupported(_))));
        // nothing listens on port 1
        assert!(matches!(
            open_rig("kind=rigctld,host=127.0.0.1,port=1"),
            Err(Error::Device(_))
        ));
    }
}
