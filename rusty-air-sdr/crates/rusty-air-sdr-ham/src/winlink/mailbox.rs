// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Winlink mailbox on disk: one message per file, `<dir>/<folder>/<MID>.b2f` (the B2 bytes, the same form Pat keeps), and the
//! parts of messages that were cut off (`<dir>/partial/<MID>.part`). Ported from the C++ `core/src/winlink/wl_station.cpp`.

use super::b2f::{B2Proposal, B2fHooks, make_proposal};
use super::b2msg::{B2Message, encode_message, parse_message};
use std::fs;
use std::path::{Path, PathBuf};

/// A mailbox folder.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Folder {
    Inbox,
    Outbox,
    Sent,
    Archive,
}

impl Folder {
    pub const ALL: [Folder; 4] = [Folder::Inbox, Folder::Outbox, Folder::Sent, Folder::Archive];
    pub fn name(self) -> &'static str {
        match self {
            Folder::Inbox => "inbox",
            Folder::Outbox => "outbox",
            Folder::Sent => "sent",
            Folder::Archive => "archive",
        }
    }
}

/// One line of a folder list.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct MailEntry {
    pub mid: String,
    pub subject: String,
    pub from: String,
    pub to: Vec<String>,
    pub date: String,
    pub bytes: usize,
    pub files: usize,
}

fn safe_mid(mid: &str) -> bool {
    !mid.is_empty()
        && mid.len() <= 32
        && mid
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || c == b'_' || c == b'-')
}

/// The mailbox.
#[derive(Clone, Debug)]
pub struct Mailbox {
    dir: PathBuf,
}

impl Mailbox {
    pub fn new(dir: impl Into<PathBuf>) -> Self {
        Mailbox { dir: dir.into() }
    }
    pub fn dir(&self) -> &Path {
        &self.dir
    }
    fn path(&self, f: Folder, mid: &str) -> PathBuf {
        self.dir.join(f.name()).join(format!("{mid}.b2f"))
    }

    /// Writes through a temporary file and a rename.
    pub fn save(&self, f: Folder, m: &B2Message) -> Result<(), String> {
        if !safe_mid(m.mid()) {
            return Err("bad message ID".into());
        }
        fs::create_dir_all(self.dir.join(f.name())).map_err(|e| e.to_string())?;
        let p = self.path(f, m.mid());
        let tmp = p.with_extension("b2f.tmp");
        crate::write_synced(&tmp, &encode_message(m))
            .map_err(|e| format!("cannot write {}: {e}", tmp.display()))?;
        fs::rename(&tmp, &p).map_err(|e| e.to_string())
    }

    pub fn load(&self, f: Folder, mid: &str) -> Option<B2Message> {
        if !safe_mid(mid) {
            return None;
        }
        parse_message(&fs::read(self.path(f, mid)).ok()?).ok()
    }

    /// Newest first.
    pub fn list(&self, f: Folder) -> Vec<MailEntry> {
        let Ok(rd) = fs::read_dir(self.dir.join(f.name())) else {
            return Vec::new();
        };
        let mut v: Vec<MailEntry> = rd
            .flatten()
            .filter(|e| e.path().extension().is_some_and(|x| x == "b2f"))
            .filter_map(|e| {
                let b = fs::read(e.path()).ok()?;
                let m = parse_message(&b).ok()?;
                Some(MailEntry {
                    mid: m.mid().into(),
                    subject: m.subject(),
                    from: m.from().into(),
                    to: m.to().into_iter().map(String::from).collect(),
                    date: m.date().into(),
                    bytes: b.len(),
                    files: m.files.len(),
                })
            })
            .collect();
        v.sort_by(|a, b| (&b.date, &b.mid).cmp(&(&a.date, &a.mid)));
        v
    }

    pub fn move_to(&self, mid: &str, from: Folder, to: Folder) -> bool {
        safe_mid(mid)
            && fs::create_dir_all(self.dir.join(to.name())).is_ok()
            && fs::rename(self.path(from, mid), self.path(to, mid)).is_ok()
    }

    pub fn remove(&self, f: Folder, mid: &str) -> bool {
        safe_mid(mid) && fs::remove_file(self.path(f, mid)).is_ok()
    }

    /// In any folder (a gateway that offers it again gets "-").
    pub fn has(&self, mid: &str) -> bool {
        safe_mid(mid) && Folder::ALL.iter().any(|&f| self.path(f, mid).is_file())
    }

    fn partial_path(&self, mid: &str) -> PathBuf {
        self.dir.join("partial").join(format!("{mid}.part"))
    }

    pub fn save_partial(&self, p: &B2Proposal, held: &[u8]) -> bool {
        if !safe_mid(&p.mid)
            || held.is_empty()
            || fs::create_dir_all(self.dir.join("partial")).is_err()
        {
            return false;
        }
        let mut b = format!("OnAirPartial1 {} {} {}\n", p.code, p.size, p.csize).into_bytes();
        b.extend_from_slice(held);
        fs::write(self.partial_path(&p.mid), b).is_ok()
    }

    /// The held part, or nothing when the file belongs to another proposal (then it is removed).
    pub fn load_partial(&self, p: &B2Proposal) -> Vec<u8> {
        if !safe_mid(&p.mid) {
            return Vec::new();
        }
        let Ok(b) = fs::read(self.partial_path(&p.mid)) else {
            return Vec::new();
        };
        let ok = b.iter().position(|&c| c == b'\n').and_then(|nl| {
            let head = std::str::from_utf8(&b[..nl]).ok()?;
            let want = format!("OnAirPartial1 {} {} {}", p.code, p.size, p.csize);
            (head == want && b.len() - nl - 1 < p.csize).then(|| b[nl + 1..].to_vec())
        });
        match ok {
            Some(v) => v,
            None => {
                self.remove_partial(&p.mid);
                Vec::new()
            }
        }
    }

    pub fn remove_partial(&self, mid: &str) {
        if safe_mid(mid) {
            let _ = fs::remove_file(self.partial_path(mid));
        }
    }
}

/// The B2F hooks for a station with a mailbox: the outbox goes out, what comes in goes to the inbox, sent messages move to "sent".
pub struct MailboxHooks<W: FnMut(&[u8]), L: FnMut(&str)> {
    pub mb: Mailbox,
    pub write: W,
    pub log: L,
    pub received: usize,
    pub sent: usize,
    pub errors: Vec<String>,
}

impl<W: FnMut(&[u8]), L: FnMut(&str)> MailboxHooks<W, L> {
    pub fn new(mb: Mailbox, write: W, log: L) -> Self {
        MailboxHooks {
            mb,
            write,
            log,
            received: 0,
            sent: 0,
            errors: Vec::new(),
        }
    }
}

impl<W: FnMut(&[u8]), L: FnMut(&str)> B2fHooks for MailboxHooks<W, L> {
    fn send(&mut self, d: &[u8]) {
        (self.write)(d);
    }
    fn outbound(&mut self) -> Vec<B2Proposal> {
        self.mb
            .list(Folder::Outbox)
            .iter()
            .rev()
            .filter_map(|e| self.mb.load(Folder::Outbox, &e.mid))
            .map(|m| make_proposal(&m))
            .collect()
    }
    fn inbound_answer(&mut self, p: &B2Proposal) -> char {
        if self.mb.has(&p.mid) { '-' } else { '+' }
    }
    fn received(&mut self, m: B2Message, p: &B2Proposal) {
        self.mb.remove_partial(&p.mid);
        match self.mb.save(Folder::Inbox, &m) {
            Ok(()) => self.received += 1,
            Err(e) => self.errors.push(e),
        }
    }
    fn sent(&mut self, mid: &str, _rejected: bool) {
        if self.mb.move_to(mid, Folder::Outbox, Folder::Sent) {
            self.sent += 1;
        }
    }
    fn log(&mut self, line: &str) {
        (self.log)(line);
    }
    fn resume_data(&mut self, p: &B2Proposal) -> Vec<u8> {
        self.mb.load_partial(p)
    }
    fn partial(&mut self, p: &B2Proposal, held: &[u8]) {
        if held.is_empty() {
            self.mb.remove_partial(&p.mid);
        } else {
            self.mb.save_partial(p, held);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::winlink::b2f::tests::msg;

    pub fn temp_dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("rusty-air-sdr-ham-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn folders_and_partials() {
        let d = temp_dir("mailbox");
        let mb = Mailbox::new(&d);
        let a = msg("LY1ABC", "LY2XYZ", "one", "body", 1_700_000_000);
        let b = msg("LY1ABC", "LY2XYZ", "two", "body", 1_700_000_100);
        mb.save(Folder::Outbox, &a).unwrap();
        mb.save(Folder::Outbox, &b).unwrap();
        let l = mb.list(Folder::Outbox);
        assert_eq!(l.len(), 2);
        assert_eq!(l[0].subject, "two");
        assert!(mb.has(a.mid()));
        assert!(mb.move_to(a.mid(), Folder::Outbox, Folder::Sent));
        assert_eq!(mb.load(Folder::Sent, a.mid()).unwrap().subject(), "one");
        assert!(mb.save(Folder::Inbox, &B2Message::default()).is_err());
        let p = make_proposal(&a);
        assert!(mb.save_partial(&p, &p.cdata[..10]));
        assert_eq!(mb.load_partial(&p), p.cdata[..10].to_vec());
        let mut other = p.clone();
        other.csize += 1;
        assert!(mb.load_partial(&other).is_empty());
        assert!(mb.load_partial(&p).is_empty(), "the stale file is removed");
        let _ = fs::remove_dir_all(&d);
    }
}
