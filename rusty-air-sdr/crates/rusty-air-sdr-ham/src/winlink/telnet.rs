// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Winlink over Telnet to the CMS: the "Callsign :" / "Password :" login, then one B2F session with the mailbox. Ported from the C++
//! `TelnetLink` and `WinlinkStation` (`core/src/winlink/wl_station.cpp`).
//!
//! Telnet is off by default ([`WinlinkSettings::telnet_enabled`]). The session blocks: run it on a worker thread, never on the UI or
//! engine thread.

use super::b2f::{B2fConfig, B2fSession};
use super::mailbox::{Mailbox, MailboxHooks};
use serde::{Deserialize, Serialize};
use std::io::{ErrorKind, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

/// The Winlink settings.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct WinlinkSettings {
    pub mycall: String,
    /// The Winlink account password (secure login).
    pub password: String,
    pub locator: String,
    /// Off by default: nothing goes to the internet until the user turns this on.
    pub telnet_enabled: bool,
    pub host: String,
    pub port: u16,
    /// The CMS Telnet login password (the published value is "CMSTelnet").
    pub telnet_password: String,
    /// The session stops when nothing comes for this long.
    pub idle_timeout_s: u64,
}

impl Default for WinlinkSettings {
    fn default() -> Self {
        WinlinkSettings {
            mycall: String::new(),
            password: String::new(),
            locator: String::new(),
            telnet_enabled: false,
            host: "cms.winlink.org".into(),
            port: 8772,
            telnet_password: "CMSTelnet".into(),
            idle_timeout_s: 120,
        }
    }
}

/// The result of one session.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SessionReport {
    pub received: usize,
    pub sent: usize,
    pub bytes_in: u64,
    pub bytes_out: u64,
}

/// Connects to the CMS, logs in, and runs one B2F session against the mailbox. `log` gets the protocol trace. `cancel` stops the
/// session. Blocks until the end.
pub fn run_telnet_session(
    s: &WinlinkSettings,
    mb: &Mailbox,
    cancel: &AtomicBool,
    mut log: impl FnMut(&str),
) -> Result<SessionReport, String> {
    if !s.telnet_enabled {
        return Err("Telnet to the CMS is off: turn it on in the Winlink settings".into());
    }
    if s.mycall.trim().is_empty() {
        return Err("enter your call sign".into());
    }
    if s.host.trim().is_empty() {
        return Err("enter the Telnet host".into());
    }
    let addr = (s.host.trim(), s.port)
        .to_socket_addrs()
        .map_err(|e| format!("cannot find {}: {e}", s.host))?
        .next()
        .ok_or_else(|| format!("cannot find {}", s.host))?;
    log(&format!("!connecting to {}:{}", s.host, s.port));
    let mut sock = TcpStream::connect_timeout(&addr, Duration::from_secs(15))
        .map_err(|e| format!("cannot connect: {e}"))?;
    sock.set_read_timeout(Some(Duration::from_millis(200)))
        .map_err(|e| e.to_string())?;
    let _ = sock.set_nodelay(true);
    let mut wr = sock.try_clone().map_err(|e| e.to_string())?;
    let idle = Duration::from_secs(s.idle_timeout_s.max(5));
    let mut last = Instant::now();
    let mut buf = [0u8; 4096];

    // the CMS login: "Callsign :" then "Password :"; all after it belongs to B2F
    let mut login = Vec::<u8>::new();
    let mut call_sent = false;
    let rest: Vec<u8> = loop {
        if cancel.load(Ordering::Relaxed) {
            return Err("stopped".into());
        }
        if last.elapsed() > idle {
            return Err("no login prompt from the CMS".into());
        }
        match sock.read(&mut buf) {
            Ok(0) => return Err("the CMS closed the connection during the login".into()),
            Ok(n) => {
                login.extend_from_slice(&buf[..n]);
                last = Instant::now();
            }
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) =>
            {
                continue;
            }
            Err(e) => return Err(e.to_string()),
        }
        let lower = String::from_utf8_lossy(&login).to_ascii_lowercase();
        if !call_sent
            && let Some(pc) = lower.find("callsign")
            && let Some(c) = lower[pc..].find(':')
        {
            wr.write_all(format!("{}\r", s.mycall.trim().to_ascii_uppercase()).as_bytes())
                .map_err(|e| e.to_string())?;
            login.drain(..pc + c + 1);
            call_sent = true;
            continue;
        }
        let lower = String::from_utf8_lossy(&login).to_ascii_lowercase();
        if let Some(pp) = lower.find("password")
            && let Some(c) = lower[pp..].find(':')
        {
            wr.write_all(format!("{}\r", s.telnet_password).as_bytes())
                .map_err(|e| e.to_string())?;
            let mut r = login.split_off(pp + c + 1);
            let lead = r
                .iter()
                .take_while(|&&b| matches!(b, b' ' | b'\r' | b'\n'))
                .count();
            r.drain(..lead);
            break r;
        }
        if login.len() > 8192 {
            return Err("no login prompt from the CMS".into());
        }
    };
    log("!logged in");

    let cfg = B2fConfig {
        mycall: s.mycall.trim().to_ascii_uppercase(),
        target_call: "CMS".into(),
        locator: s.locator.clone(),
        password: s.password.clone(),
        ..Default::default()
    };
    let mut write_err: Option<String> = None;
    let werr = &mut write_err;
    let hooks = MailboxHooks::new(
        mb.clone(),
        |d: &[u8]| {
            if werr.is_none()
                && let Err(e) = wr.write_all(d)
            {
                *werr = Some(e.to_string());
            }
        },
        &mut log,
    );
    let mut ses = B2fSession::new(cfg, hooks);
    ses.start();
    if !rest.is_empty() {
        ses.on_bytes(&rest);
    }
    last = Instant::now();
    while !ses.done() && !ses.failed() {
        if cancel.load(Ordering::Relaxed) {
            ses.link_closed();
            break;
        }
        if last.elapsed() > idle {
            ses.link_closed();
            break;
        }
        match sock.read(&mut buf) {
            Ok(0) => {
                ses.link_closed();
                break;
            }
            Ok(n) => {
                last = Instant::now();
                ses.on_bytes(&buf[..n]);
            }
            Err(e)
                if matches!(
                    e.kind(),
                    ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted
                ) => {}
            Err(_) => {
                ses.link_closed();
                break;
            }
        }
    }
    let _ = sock.shutdown(std::net::Shutdown::Both);
    let report = SessionReport {
        received: ses.hooks.received,
        sent: ses.hooks.sent,
        bytes_in: ses.bytes_in(),
        bytes_out: ses.bytes_out(),
    };
    if let Some(e) = ses.hooks.errors.first() {
        return Err(e.clone());
    }
    if ses.failed() {
        let e = if cancel.load(Ordering::Relaxed) {
            "stopped".to_string()
        } else {
            ses.error().to_string()
        };
        return Err(e);
    }
    drop(ses);
    if let Some(e) = write_err {
        return Err(format!("the Telnet connection broke: {e}"));
    }
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::winlink::b2f::tests::{TestHooks, msg};
    use crate::winlink::b2f::{B2fConfig, B2fSession, Role};
    use crate::winlink::mailbox::Folder;
    use std::net::TcpListener;

    /// A fake CMS on 127.0.0.1, in this process only.
    /// What the fake CMS saw: the login call, the login password, the subjects received, and the secure login result.
    type CmsSaw = (String, String, Vec<String>, bool);

    fn fake_cms(pw: &'static str) -> (u16, std::thread::JoinHandle<CmsSaw>) {
        let ls = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = ls.local_addr().unwrap().port();
        let h = std::thread::spawn(move || {
            let (mut c, _) = ls.accept().unwrap();
            c.set_read_timeout(Some(Duration::from_millis(200)))
                .unwrap();
            let read_line = |c: &mut TcpStream| {
                let mut s = String::new();
                let mut b = [0u8; 1];
                for _ in 0..200 {
                    match c.read(&mut b) {
                        Ok(1) if b[0] == b'\r' => break,
                        Ok(1) => s.push(b[0] as char),
                        _ => break,
                    }
                }
                s
            };
            c.write_all(b"Callsign :\r\n").unwrap();
            let call = read_line(&mut c);
            c.write_all(b"Password :\r\n").unwrap();
            let lpw = read_line(&mut c);
            let mut hooks = TestHooks::default();
            hooks.outbox.push(msg(
                "LY1GW",
                "LY1ABC",
                "telnet test",
                &format!("Hello over TCP\r\n{}", "t".repeat(2000)),
                1_700_000_000,
            ));
            let wire = hooks.wire.clone();
            let cfg = B2fConfig {
                role: Role::Gateway,
                challenge: "1234".into(),
                expect_password: pw.into(),
                ..Default::default()
            };
            let mut g = B2fSession::new(cfg, hooks);
            g.start();
            let mut buf = [0u8; 1024];
            for _ in 0..300 {
                let out: Vec<u8> = wire.borrow_mut().drain(..).collect();
                if !out.is_empty() {
                    c.write_all(&out).unwrap();
                }
                if g.done() || g.failed() {
                    break;
                }
                match c.read(&mut buf) {
                    Ok(0) => break,
                    Ok(n) => g.on_bytes(&buf[..n]),
                    Err(_) => {}
                }
            }
            let got = g.hooks.got.iter().map(|m| m.subject()).collect();
            (call, lpw, got, g.login_ok())
        });
        (port, h)
    }

    #[test]
    fn off_by_default() {
        assert!(!WinlinkSettings::default().telnet_enabled);
        let mb = Mailbox::new(std::env::temp_dir().join("rusty-air-sdr-ham-unused"));
        let e = run_telnet_session(
            &WinlinkSettings::default(),
            &mb,
            &AtomicBool::new(false),
            |_| {},
        )
        .unwrap_err();
        assert!(e.contains("off"));
    }

    #[test]
    fn session_with_fake_cms() {
        let (port, srv) = fake_cms("SECRET");
        let d = std::env::temp_dir().join(format!("rusty-air-sdr-ham-telnet-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let mb = Mailbox::new(&d);
        mb.save(
            Folder::Outbox,
            &msg(
                "LY1ABC",
                "friend@example.com",
                "from telnet",
                "sent over TCP",
                1_700_000_001,
            ),
        )
        .unwrap();
        let s = WinlinkSettings {
            mycall: "ly1abc".into(),
            password: "SECRET".into(),
            locator: "KO24".into(),
            telnet_enabled: true,
            host: "127.0.0.1".into(),
            port,
            idle_timeout_s: 10,
            ..Default::default()
        };
        let mut trace = Vec::new();
        let r = run_telnet_session(&s, &mb, &AtomicBool::new(false), |l| {
            trace.push(l.to_string())
        });
        let (call, lpw, got, login_ok) = srv.join().unwrap();
        let r = r.unwrap_or_else(|e| panic!("{e}\n{}", trace.join("\n")));
        assert_eq!((r.received, r.sent), (1, 1));
        assert_eq!((call.as_str(), lpw.as_str()), ("LY1ABC", "CMSTelnet"));
        assert!(login_ok);
        assert_eq!(got, vec!["from telnet".to_string()]);
        assert_eq!(mb.list(Folder::Inbox).len(), 1);
        assert_eq!(mb.list(Folder::Sent).len(), 1);
        assert!(mb.list(Folder::Outbox).is_empty());
        let _ = std::fs::remove_dir_all(&d);
    }
}
