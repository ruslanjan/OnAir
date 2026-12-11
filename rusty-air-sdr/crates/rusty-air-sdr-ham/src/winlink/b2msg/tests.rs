// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Winlink B2 message format, MID, date, secure login answer, Q word encoding. Ported from the OnAir C++ `core/src/winlink/b2msg.cpp`,
// after the public B2F notes and wl2k-go's fbb package (Copyright 2015-2016 Martin Hebnes Pedersen LA5NTA, MIT licence; see
// THIRD_PARTY.md).
//
// Parts ported from wl2k-go (https://github.com/la5nta/wl2k-go), under this notice:
//
// The MIT License (MIT)
// Copyright (c) 2014-2017 Martin Hebnes Pedersen (LA5NTA)
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the
// "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish,
// distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to
// the following conditions:
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
// CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
// SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

use super::*;

fn hex(d: &[u8]) -> String {
    d.iter().map(|b| format!("{b:02x}")).collect()
}

#[test]
fn md5_known_answers() {
    assert_eq!(hex(&md5(b"")), "d41d8cd98f00b204e9800998ecf8427e");
    assert_eq!(
        hex(&md5(b"The quick brown fox jumps over the lazy dog")),
        "9e107d9d372bb6826bd81d3542a419d6"
    );
    assert_eq!(hex(&md5(&[b'a'; 1000])), "cabe45dcc9ae5b66ba86600cca6b8ba8");
}

#[test]
fn mid_and_date() {
    let a = generate_mid("LY1ABC", 1_700_000_000, 1);
    assert_eq!(a.len(), 12);
    assert!(
        a.bytes()
            .all(|c| c.is_ascii_uppercase() || (b'2'..=b'7').contains(&c))
    );
    assert_ne!(a, generate_mid("LY1ABC", 1_700_000_000, 2));
    assert_eq!(b2_date(1_700_000_000), "2023/11/14 22:13");
}

#[test]
fn secure_login_is_eight_digits_and_stable() {
    let r = secure_login_response("23753528", "FOOBAR");
    assert_eq!(r.len(), 8);
    assert!(r.bytes().all(|c| c.is_ascii_digit()));
    assert_eq!(r, secure_login_response("23753528", "FOOBAR"));
    assert_ne!(r, secure_login_response("23753528", "FOOBAZ"));
}

#[test]
fn q_words() {
    assert_eq!(q_encode_title("Hello"), "Hello");
    let e = q_encode_title("Labas, Kaunasė?");
    assert!(e.starts_with("=?utf-8?q?") && e.is_ascii());
    assert_eq!(q_decode_title(&e), "Labas, Kaunasė?");
    assert_eq!(
        q_decode_title("=?ISO-8859-1?Q?K=F8benhavn?= =?utf-8?b?w6Y=?="),
        "Københavnæ"
    );
    assert_eq!(q_decode_title("a =?x?q?bad"), "a =?x?q?bad");
}

#[test]
fn message_round_trip() {
    let files = vec![
        B2File {
            name: "a.txt".into(),
            data: b"file\r\ndata".to_vec(),
        },
        B2File {
            name: "ė.bin".into(),
            data: vec![0, 1, 2],
        },
    ];
    let m = make_message(
        "LY1ABC",
        &["LY2XYZ", "x@example.com"],
        &["LY3Q"],
        "Test ė",
        "line 1\nline 2\r\n",
        files,
        1_700_000_000,
    );
    assert_eq!(m.body, b"line 1\r\nline 2\r\n");
    let raw = encode_message(&m);
    let s = String::from_utf8_lossy(&raw);
    assert!(s.starts_with(&format!("Mid: {}\r\n", m.mid())));
    assert!(s.contains("Body: 16\r\n") && s.contains("File: 10 a.txt\r\n"));
    let p = parse_message(&raw).expect("parses");
    assert_eq!(p.mid(), m.mid());
    assert_eq!(p.subject(), "Test ė");
    assert_eq!(p.to(), vec!["LY2XYZ", "x@example.com"]);
    assert_eq!(p.body, m.body);
    assert_eq!(p.files, m.files);
    assert!(parse_message(&raw[..raw.len() - 6]).is_err());
    assert!(parse_message(b"Subject: x\r\n\r\n").is_err());
}
