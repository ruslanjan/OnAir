// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "What to send" of the modes that can encode a message of the operator (port of the Simple rows of
//! `core/src/tx/tx_params.cpp`): one [`MsgForm`] for each mode, with the fields of the form, and [`build`] that
//! makes the payload from the values. The encoders are the generators of the mode crates (CW, PSK, RTTY, the
//! fldigi keyboard modes, the WSJT modes) and the encoders here (POCSAG, AX.25 packet and APRS). The matching
//! receiver of each mode decodes the payload (see the tests).

use crate::payload::Payload;
use std::collections::BTreeMap;

mod ax25;
mod buf;
mod forms;
mod pocsag;
mod text;
mod wsjt;

pub use ax25::{ax25_frame, hdlc_nrzi};
pub use buf::{BufPayload, GenPayload};
pub use forms::FORMS;

/// The type of a field and its limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FieldKind {
    /// A line of text of at most this many characters.
    Text(usize),
    /// A whole number in a range.
    Int(i64, i64),
    /// One of a list (the value is the text of the choice).
    Choice(&'static [&'static str]),
}

/// One field of a form.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Field {
    pub key: &'static str,
    pub label: &'static str,
    pub help: &'static str,
    pub kind: FieldKind,
    pub default: &'static str,
}

/// The message form of one mode.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MsgForm {
    /// The registry id of the mode ("cw", "pocsag").
    pub mode: &'static str,
    pub fields: &'static [Field],
    /// The key of the field that the panel shows as "Radio ID" (an address, a capcode), if the mode has one.
    pub radio_id: Option<&'static str>,
}

/// The values of a form by key. A missing value is the field's default.
pub type Values = BTreeMap<String, String>;

/// The send-once / repeat choice that every form has.
pub const REPEAT: Field = Field {
    key: "repeat",
    label: "Send",
    help: "Once, or again and again until Stop or the time limit.",
    kind: FieldKind::Choice(&["once", "until stopped"]),
    default: "once",
};

/// The form of a mode (None: the mode sends only its test signal).
pub fn form(mode: &str) -> Option<&'static MsgForm> {
    FORMS.iter().find(|f| f.mode == mode)
}

impl MsgForm {
    pub fn field(&self, key: &str) -> Option<&'static Field> {
        self.fields.iter().find(|f| f.key == key)
    }

    /// The default values.
    pub fn defaults(&self) -> Values {
        self.fields
            .iter()
            .map(|f| (f.key.to_owned(), f.default.to_owned()))
            .collect()
    }

    /// The text of a field (its default when it is missing).
    pub fn text<'a>(&self, v: &'a Values, key: &str) -> &'a str {
        match v.get(key) {
            Some(s) => s.as_str(),
            None => self.field(key).map_or("", |f| f.default),
        }
    }

    /// A whole number field, in its range. Err with the label when it is not a number.
    pub fn int(&self, v: &Values, key: &str) -> Result<i64, String> {
        let f = self.field(key).ok_or_else(|| format!("no field {key}"))?;
        let t = self.text(v, key).trim();
        let n: i64 = t
            .parse()
            .map_err(|_| format!("{}: \"{t}\" is not a whole number", f.label))?;
        match f.kind {
            FieldKind::Int(lo, hi) if n < lo || n > hi => {
                Err(format!("{}: {n} is not in {lo} to {hi}", f.label))
            }
            _ => Ok(n),
        }
    }

    /// The index of a choice field (0 when the value is not a choice).
    pub fn choice(&self, v: &Values, key: &str) -> usize {
        match self.field(key).map(|f| f.kind) {
            Some(FieldKind::Choice(list)) => {
                let t = self.text(v, key);
                list.iter().position(|c| *c == t).unwrap_or(0)
            }
            _ => 0,
        }
    }

    /// True when the operator asked to repeat the message.
    pub fn repeat(&self, v: &Values) -> bool {
        self.field(REPEAT.key).is_some() && self.choice(v, REPEAT.key) == 1
    }

    /// Every problem of the values (empty: they can be sent).
    pub fn check(&self, v: &Values) -> Vec<String> {
        let mut e = Vec::new();
        for f in self.fields {
            match f.kind {
                FieldKind::Int(..) => {
                    if let Err(x) = self.int(v, f.key) {
                        e.push(x);
                    }
                }
                FieldKind::Text(max) => {
                    let n = self.text(v, f.key).chars().count();
                    if n > max {
                        e.push(format!("{}: at most {max} characters", f.label));
                    }
                }
                FieldKind::Choice(_) => {}
            }
        }
        e
    }
}

/// The payload of a message. `sample_rate` is the rate of the mode (the `ModeInfo`); `align_utc` lets a
/// slotted mode (FT8, WSPR, ...) wait for the start of its next UTC slot.
pub fn build(
    form: &MsgForm,
    v: &Values,
    sample_rate: f64,
    align_utc: bool,
) -> Result<Box<dyn Payload>, String> {
    if let Some(e) = form.check(v).into_iter().next() {
        return Err(e);
    }
    match form.mode {
        "cw" => text::cw(form, v, sample_rate),
        "psk31" => text::psk(form, v, sample_rate),
        "rtty" => text::rtty(form, v, sample_rate),
        "olivia" | "contestia" | "mfsk" | "thor" | "dominoex" | "hellschreiber" => {
            text::kbd(form, v, sample_rate)
        }
        "pocsag" => pocsag::build(form, v, sample_rate),
        "aprs" => ax25::build(form, v, sample_rate),
        m if wsjt::mode_of(m).is_some() => wsjt::build(form, v, sample_rate, align_utc),
        m => Err(format!("the mode \"{m}\" has no message encoder")),
    }
}

/// A short text of what the values send, for the TX log.
pub fn summary(form: &MsgForm, v: &Values) -> String {
    let mut parts = Vec::new();
    for f in form.fields {
        if f.key == REPEAT.key {
            continue;
        }
        let t = form.text(v, f.key);
        if !t.is_empty() {
            parts.push(format!("{}={t}", f.key));
        }
    }
    let s = parts.join(", ");
    if s.chars().count() > 80 {
        s.chars().take(77).collect::<String>() + "..."
    } else {
        s
    }
}

#[cfg(test)]
mod tests;
