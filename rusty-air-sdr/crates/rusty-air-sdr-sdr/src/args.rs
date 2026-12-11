// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The argument text of a radio: `key=value` pairs, split by commas or
//! semicolons ("serial=925f, bias=1"). A word without `=` is the value of the
//! key `host` (the first one) so "192.168.1.5:5555" also works.

use rusty_air_sdr_core::{Error, Result};

/// The parsed argument text.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Args {
    pairs: Vec<(String, String)>,
}

impl Args {
    /// Reads `text`. Keys are lower case; values keep their case; spaces
    /// around keys and values are removed.
    pub fn parse(text: &str) -> Args {
        let mut pairs = Vec::new();
        for part in text.split([',', ';']) {
            let part = part.trim();
            if part.is_empty() {
                continue;
            }
            match part.split_once('=') {
                Some((k, v)) => pairs.push((k.trim().to_ascii_lowercase(), v.trim().to_owned())),
                None => pairs.push(("host".to_owned(), part.to_owned())),
            }
        }
        Args { pairs }
    }

    /// The value of `key` (the last one when a key is given twice).
    pub fn get(&self, key: &str) -> Option<&str> {
        self.pairs
            .iter()
            .rev()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
            .filter(|v| !v.is_empty())
    }

    /// The value of `key` or `default`.
    pub fn str_or<'a>(&'a self, key: &str, default: &'a str) -> &'a str {
        self.get(key).unwrap_or(default)
    }

    /// A number; an unreadable value is an error that names the key.
    pub fn num(&self, key: &str) -> Result<Option<f64>> {
        match self.get(key) {
            None => Ok(None),
            Some(v) => parse_num(v)
                .map(Some)
                .ok_or_else(|| Error::Format(format!("argument {key}={v} is not a number"))),
        }
    }

    /// A number or `default`.
    pub fn num_or(&self, key: &str, default: f64) -> Result<f64> {
        Ok(self.num(key)?.unwrap_or(default))
    }

    /// A switch: 1/0, on/off, true/false, yes/no.
    pub fn flag(&self, key: &str) -> Result<Option<bool>> {
        match self.get(key) {
            None => Ok(None),
            Some(v) => match v.to_ascii_lowercase().as_str() {
                "1" | "on" | "true" | "yes" => Ok(Some(true)),
                "0" | "off" | "false" | "no" => Ok(Some(false)),
                _ => Err(Error::Format(format!(
                    "argument {key}={v} is not on or off"
                ))),
            },
        }
    }

    /// A switch or `default`.
    pub fn flag_or(&self, key: &str, default: bool) -> Result<bool> {
        Ok(self.flag(key)?.unwrap_or(default))
    }

    /// The host and port: `host=name:port` or `host=name, port=n`.
    pub fn host_port(&self, default_port: u16) -> Result<(String, u16)> {
        let host = self
            .get("host")
            .ok_or_else(|| Error::Format("argument host=... is missing".to_owned()))?;
        let (h, p) = split_host_port(host);
        let port = match (self.get("port"), p) {
            (Some(p), _) | (None, Some(p)) => p
                .parse::<u16>()
                .ok()
                .filter(|&p| p != 0)
                .ok_or_else(|| Error::Format(format!("port {p} is not a port number")))?,
            (None, None) => default_port,
        };
        if h.is_empty() {
            return Err(Error::Format("the host name is empty".to_owned()));
        }
        Ok((h.to_owned(), port))
    }
}

/// "1e6", "2.4M", "500k", "10G" (suffixes k, M, G; case of k does not matter).
pub fn parse_num(v: &str) -> Option<f64> {
    let v = v.trim();
    let (num, mul) = match v.char_indices().last() {
        Some((i, 'k' | 'K')) => (&v[..i], 1e3),
        Some((i, 'M')) => (&v[..i], 1e6),
        Some((i, 'G' | 'g')) => (&v[..i], 1e9),
        _ => (v, 1.0),
    };
    num.trim()
        .parse::<f64>()
        .ok()
        .map(|x| x * mul)
        .filter(|x| x.is_finite())
}

/// Splits "host:port", "[v6]:port", "v6" (more than one colon, no brackets: no port).
pub fn split_host_port(s: &str) -> (&str, Option<&str>) {
    let s = s.trim();
    let s = s
        .strip_prefix("tcp://")
        .or_else(|| s.strip_prefix("http://"))
        .or_else(|| s.strip_prefix("ws://"))
        .unwrap_or(s);
    let s = s.trim_end_matches('/');
    if let Some(rest) = s.strip_prefix('[')
        && let Some((h, tail)) = rest.split_once(']')
    {
        return (h, tail.strip_prefix(':'));
    }
    match s.matches(':').count() {
        1 => {
            let (h, p) = s.split_once(':').unwrap_or((s, ""));
            (h, Some(p))
        }
        _ => (s, None),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_and_lookup() {
        let a = Args::parse(" serial=925F , Bias = on; rate=2.4M,,host:1234 ,x=");
        assert_eq!(a.get("serial"), Some("925F"));
        assert_eq!(a.flag("bias").unwrap(), Some(true));
        assert_eq!(a.num("rate").unwrap(), Some(2.4e6));
        assert_eq!(a.get("x"), None);
        assert_eq!(a.host_port(9).unwrap(), ("host".to_owned(), 1234));
        assert!(Args::parse("bias=maybe").flag("bias").is_err());
        assert!(Args::parse("rate=fast").num("rate").is_err());
        assert!(Args::parse("").host_port(1).is_err());
        assert_eq!(
            Args::parse("host=a.b, port=77").host_port(1).unwrap(),
            ("a.b".to_owned(), 77)
        );
        assert!(Args::parse("host=a:0").host_port(1).is_err());
        assert!(Args::parse("host=a:x").host_port(1).is_err());
    }

    #[test]
    fn numbers_and_hosts() {
        assert_eq!(parse_num("500k"), Some(500e3));
        assert_eq!(parse_num("1.5G"), Some(1.5e9));
        assert_eq!(parse_num("12"), Some(12.0));
        assert_eq!(parse_num("inf"), None);
        assert_eq!(parse_num(""), None);
        assert_eq!(split_host_port("[::1]:5555"), ("::1", Some("5555")));
        assert_eq!(split_host_port("::1"), ("::1", None));
        assert_eq!(split_host_port("tcp://h:2/"), ("h", Some("2")));
        assert_eq!(split_host_port("h"), ("h", None));
    }
}
