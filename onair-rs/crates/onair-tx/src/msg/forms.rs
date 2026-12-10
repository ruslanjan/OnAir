// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The table of the message forms (the Simple rows of `core/src/tx/tx_params.cpp` for these modes).

use super::{Field, FieldKind, MsgForm, REPEAT};

const fn text(
    key: &'static str,
    label: &'static str,
    help: &'static str,
    max: usize,
    default: &'static str,
) -> Field {
    Field {
        key,
        label,
        help,
        kind: FieldKind::Text(max),
        default,
    }
}

const fn int(
    key: &'static str,
    label: &'static str,
    help: &'static str,
    lo: i64,
    hi: i64,
    default: &'static str,
) -> Field {
    Field {
        key,
        label,
        help,
        kind: FieldKind::Int(lo, hi),
        default,
    }
}

const fn pick(
    key: &'static str,
    label: &'static str,
    help: &'static str,
    list: &'static [&'static str],
    default: &'static str,
) -> Field {
    Field {
        key,
        label,
        help,
        kind: FieldKind::Choice(list),
        default,
    }
}

const MESSAGE: Field = text(
    "text",
    "Message",
    "The text to send.",
    200,
    "CQ CQ DE N0CALL N0CALL K",
);
const AUDIO_HZ: Field = int(
    "audio_hz",
    "Audio frequency",
    "Where the signal sits in the upper sideband, Hz.",
    300,
    3000,
    "1500",
);

const CW: &[Field] = &[
    text(
        "text",
        "Message",
        "The text to send in Morse code (<AR>, <SK> and the like are prosigns).",
        200,
        "CQ CQ DE N0CALL N0CALL K",
    ),
    int("wpm", "Speed", "Words a minute.", 5, 60, "20"),
    REPEAT,
];

pub(super) const PSK_MODES: &[&str] = &[
    "BPSK31", "BPSK63", "QPSK31", "QPSK63", "BPSK125", "BPSK250", "QPSK125",
];
const PSK: &[Field] = &[
    MESSAGE,
    pick(
        "modulation",
        "Modulation",
        "The PSK variant.",
        PSK_MODES,
        "BPSK31",
    ),
    int(
        "audio_hz",
        "Audio frequency",
        "Where the signal sits in the upper sideband, Hz.",
        300,
        3000,
        "1000",
    ),
    REPEAT,
];

pub(super) const RTTY_BAUDS: &[&str] = &["45.45", "50", "75", "100"];
pub(super) const RTTY_SHIFTS: &[&str] = &["170", "200", "425", "450", "850", "85"];
const RTTY: &[Field] = &[
    text(
        "text",
        "Message",
        "The text to send (Baudot: letters, figures, some signs).",
        200,
        "RYRYRY CQ CQ DE N0CALL N0CALL K",
    ),
    pick(
        "baud",
        "Baud rate",
        "Symbols a second.",
        RTTY_BAUDS,
        "45.45",
    ),
    pick(
        "shift",
        "Shift",
        "The distance of the two tones, Hz.",
        RTTY_SHIFTS,
        "170",
    ),
    pick(
        "polarity",
        "Polarity",
        "Normal: mark is the lower tone.",
        &["normal", "reverse"],
        "normal",
    ),
    REPEAT,
];

// the keyboard modes send the text again and again (until Stop or the time limit)
const KBD: &[Field] = &[MESSAGE];

const POCSAG: &[Field] = &[
    int(
        "capcode",
        "Capcode",
        "The address of the pager (0 to 2097151).",
        0,
        2_097_151,
        "1234567",
    ),
    pick(
        "kind",
        "Message",
        "Alphanumeric text, numeric (digits, space, U - [ ] *) or a tone page.",
        &["alphanumeric", "numeric", "tone only"],
        "alphanumeric",
    ),
    text(
        "text",
        "Text",
        "The text of the page.",
        80,
        "TEST PAGE FROM N0CALL",
    ),
    int(
        "function",
        "Function bits",
        "0 to 3: which beep or display the pager uses (3 is alphanumeric).",
        0,
        3,
        "3",
    ),
    pick(
        "baud",
        "Baud rate",
        "Bits a second.",
        &["512", "1200", "2400"],
        "1200",
    ),
    REPEAT,
];

const APRS: &[Field] = &[
    text(
        "from",
        "Call sign",
        "Your call sign with SSID (N0CALL-9).",
        9,
        "N0CALL",
    ),
    text(
        "to",
        "Destination",
        "The destination field (APRS software id).",
        9,
        "APRS",
    ),
    text(
        "path",
        "Path",
        "Digipeaters, separated by commas (WIDE1-1,WIDE2-1). Empty: none.",
        40,
        "WIDE1-1,WIDE2-1",
    ),
    text(
        "info",
        "Information",
        "The APRS information field: a position, a status (>...), a message (:CALL     :text).",
        200,
        ">Test from N0CALL",
    ),
    REPEAT,
];

const SLOT: Field = pick(
    "start",
    "Start",
    "At the start of the next UTC slot (as the other stations do), or at once.",
    &["next slot", "at once"],
    "next slot",
);

const FT: &[Field] = &[
    text(
        "text",
        "Message",
        "A standard message (CQ N0CALL FN42, N0CALL K1ABC -12, ...) or up to 13 characters of free text.",
        37,
        "CQ N0CALL FN42",
    ),
    AUDIO_HZ,
    SLOT,
    REPEAT,
];

const WSPR: &[Field] = &[
    text(
        "call",
        "Call sign",
        "Your call sign (a standard call: a prefix, one digit, at most three letters).",
        11,
        "K1ABC",
    ),
    text("grid", "Grid", "Your four-character locator.", 4, "FN42"),
    int(
        "dbm",
        "Power",
        "The power written in the message, dBm (0 to 60).",
        0,
        60,
        "37",
    ),
    AUDIO_HZ,
    SLOT,
    REPEAT,
];

const fn f(mode: &'static str, fields: &'static [Field]) -> MsgForm {
    MsgForm {
        mode,
        fields,
        radio_id: None,
    }
}

/// Every message form.
pub const FORMS: &[MsgForm] = &[
    f("cw", CW),
    f("psk31", PSK),
    f("rtty", RTTY),
    f("olivia", KBD),
    f("contestia", KBD),
    f("mfsk", KBD),
    f("thor", KBD),
    f("dominoex", KBD),
    f("hellschreiber", KBD),
    MsgForm {
        mode: "pocsag",
        fields: POCSAG,
        radio_id: Some("capcode"),
    },
    f("aprs", APRS),
    f("ft8", FT),
    f("ft4", FT),
    f("ft2", FT),
    f("jt65", FT),
    f("jt9", FT),
    f("jt4", FT),
    f("q65", FT),
    f("fst4", FT),
    f("msk144", FT),
    f("wspr", WSPR),
];
