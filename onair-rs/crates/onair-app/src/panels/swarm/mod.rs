// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Network > LAN swarm: cooperation between the programs on this local
//! network (port of `app/panels/swarm_ui.cpp`; the core is
//! `onair_remote::swarm`). Discovery, the swarm view, pairing, the control
//! channel, pooled results and tracks, a coordinated scan and memory sync.
//!
//! The swarm is off each time the program starts. Before the user switches
//! it on, the panel shows the exact announce text. All network work runs on
//! worker threads: a node that does not answer never stops the window.

mod host;
#[cfg(test)]
mod tests;
mod ui;

use super::{NewMemory, Panel, PanelCtx, PanelGroup};
use egui::Ui;
use host::{AppHost, Ctl, unix_ms};
use onair_engine::Command;
use onair_remote::swarm::{
    Announce, CTL_PORT, Cap, MergeResult, MessageMerger, Msg, ScanOutcome, SwarmClient,
    SwarmCtlServer, SwarmHost, SwarmNet, TrackBoard, coordinate_scan, pull_results, pull_tracks,
    swarm_pair, sync_memories,
};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};

/// The panels of the LAN swarm.
pub fn panels() -> Vec<Box<dyn Panel>> {
    vec![Box::new(SwarmPanel::new(onair_store::default_root()))]
}

/// A node that this node may control.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Paired {
    node_id: String,
    name: String,
    token: String,
}

/// The file `swarm.txt` of the data folder: the stable node id and the
/// tokens. The tokens are secrets (mode 0600 on Unix).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
struct Book {
    own_id: String,
    /// (label, token): the peers that may control this node.
    ins: Vec<(String, String)>,
    outs: Vec<Paired>,
}

fn is_id(s: &str) -> bool {
    s.len() == 16
        && s.bytes()
            .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c))
}

impl Book {
    fn parse(text: &str) -> Book {
        let mut b = Book::default();
        for l in text.lines() {
            if let Some(id) = l.strip_prefix("id ").filter(|i| is_id(i)) {
                b.own_id = id.to_string();
            }
            match l.split('\t').collect::<Vec<_>>().as_slice() {
                ["in", label, token] => b.ins.push((label.to_string(), token.to_string())),
                ["out", id, name, token] => b.outs.push(Paired {
                    node_id: id.to_string(),
                    name: name.to_string(),
                    token: token.to_string(),
                }),
                _ => {}
            }
        }
        b
    }

    fn text(&self) -> String {
        let mut o = format!("id {}\n", self.own_id);
        for (label, token) in &self.ins {
            o.push_str(&format!("in\t{label}\t{token}\n"));
        }
        for p in &self.outs {
            o.push_str(&format!(
                "out\t{}\t{}\t{}\n",
                p.node_id,
                p.name.replace(['\t', '\n'], " "),
                p.token
            ));
        }
        o
    }

    /// Read the file; a missing or bad node id is made new and saved.
    fn load(path: &Path) -> Book {
        let mut b = Book::parse(&std::fs::read_to_string(path).unwrap_or_default());
        if !is_id(&b.own_id) {
            let mut r = [0u8; 8];
            onair_remote::swarm::system_random()(&mut r);
            b.own_id = r.iter().map(|x| format!("{x:02x}")).collect();
            b.save(path);
        }
        b
    }

    fn save(&self, path: &Path) {
        if let Some(dir) = path.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        if onair_store::util::write_atomic(path, self.text().as_bytes()).is_ok() {
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                let _ = std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o600));
            }
        }
    }
}

/// What the window and the worker threads share.
struct Pool {
    book: Book,
    merger: MessageMerger,
    board: TrackBoard,
    since: HashMap<String, u64>,
    /// The result line of the last action.
    note: String,
    scan: Option<ScanOutcome>,
}

struct Link {
    host: Arc<AppHost>,
    net: Mutex<SwarmNet>,
    pool: Mutex<Pool>,
    clients: Mutex<HashMap<String, Arc<Mutex<SwarmClient>>>>,
    /// A job (pair, sync, scan, a control) is running.
    busy: AtomicBool,
    /// Goes up at each switch on and off: a poll thread of an older number ends.
    epoch: AtomicU64,
    path: PathBuf,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

impl Link {
    fn pool(&self) -> MutexGuard<'_, Pool> {
        lock(&self.pool)
    }

    fn save(&self, pool: &Pool) {
        pool.book.save(&self.path);
    }

    /// The address and control port of a visible node.
    fn address(&self, id: &str) -> Option<(String, u16)> {
        let nodes = lock(&self.net).nodes();
        let n = nodes
            .iter()
            .find(|n| n.info.id == id && n.info.ctl_port > 0)?;
        Some((std::net::Ipv4Addr::from(n.ip).to_string(), n.info.ctl_port))
    }

    /// Send one request to a paired node (connects when needed).
    fn request(&self, id: &str, req: &str, timeout_ms: u64) -> Option<String> {
        let token = self
            .pool()
            .book
            .outs
            .iter()
            .find(|p| p.node_id == id)
            .map(|p| p.token.clone())?;
        let (ip, port) = self.address(id)?;
        let client = lock(&self.clients)
            .entry(id.to_string())
            .or_default()
            .clone();
        let mut c = lock(&client);
        if !c.connected() {
            c.connect(&ip, port, &token).ok()?;
        }
        c.set_timeout_ms(timeout_ms);
        c.request(req).ok()
    }

    /// Run a job on a worker thread; its text becomes the note. One job at a time.
    fn job(self: &Arc<Self>, f: impl FnOnce(&Link) -> String + Send + 'static) {
        if self.busy.swap(true, Ordering::SeqCst) {
            return;
        }
        let me = self.clone();
        let spawned = std::thread::Builder::new()
            .name("swarm-job".into())
            .spawn(move || {
                let note = f(&me);
                me.pool().note = note;
                me.busy.store(false, Ordering::SeqCst);
            });
        if spawned.is_err() {
            self.busy.store(false, Ordering::SeqCst);
        }
    }

    /// One round of the pooled results: this node's own, then each paired node's.
    fn poll_once(&self, own_since: &mut u64, epoch: u64) {
        let now = unix_ms();
        let own = self.host.messages_since(*own_since, 200);
        let own_tracks = self.host.tracks();
        let ids: Vec<String> = {
            let mut g = self.pool();
            let me = g.book.own_id.clone();
            for m in own {
                *own_since = (*own_since).max(m.seq);
                g.merger.add(
                    &Msg {
                        node_id: me.clone(),
                        ..m.m
                    },
                    now,
                );
            }
            for t in own_tracks {
                g.board
                    .update(&t.kind, &t.id, t.lat, t.lon, &me, t.time_ms, now);
            }
            g.board.expire(now);
            g.book.outs.iter().map(|p| p.node_id.clone()).collect()
        };
        let rq = |id: &str, req: &str| self.request(id, req, 20_000);
        for id in ids {
            if self.epoch.load(Ordering::SeqCst) != epoch {
                return;
            }
            let mut since = self.pool().since.get(&id).copied().unwrap_or(0);
            let mut local = MessageMerger::new(5000, 1000);
            let _ = pull_results(&rq, &id, &mut since, &mut local, now);
            let mut tb = TrackBoard::default();
            let _ = pull_tracks(&rq, &id, &mut tb, now);
            let mut g = self.pool();
            g.since.insert(id.clone(), since);
            for r in local.rows() {
                let _: MergeResult = g.merger.add(
                    &Msg {
                        kind: r.kind.clone(),
                        text: r.text.clone(),
                        node_id: id.clone(),
                        time_ms: r.time_ms,
                    },
                    now,
                );
            }
            for t in tb.list() {
                g.board
                    .update(&t.kind, &t.id, t.lat, t.lon, &id, t.time_ms, now);
            }
        }
    }
}

/// The settings that the app saves for the panel.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
struct Saved {
    /// The name of this node; empty: "RustyAir-" and four characters of the id.
    name: String,
    /// The range that the radio can tune, MHz (it is announced).
    lo_mhz: f64,
    hi_mhz: f64,
    tune_mhz: String,
    scan_lo: String,
    scan_hi: String,
    scan_step: String,
}

impl Default for Saved {
    fn default() -> Self {
        Saved {
            name: String::new(),
            lo_mhz: 24.0,
            hi_mhz: 1766.0,
            tune_mhz: "100.0".into(),
            scan_lo: "88".into(),
            scan_hi: "108".into(),
            scan_step: "100".into(),
        }
    }
}

struct SwarmPanel {
    s: Saved,
    link: Arc<Link>,
    ctl: Option<SwarmCtlServer>,
    on: bool,
    previewing: bool,
    err: String,
    /// The pairing code that this node shows, and when it ends.
    pair_code: String,
    pair_until: Option<Instant>,
    /// How many pairings the server had at the last frame.
    paired_seen: usize,
    /// The node that the user pairs with, and the code typed.
    pairing_with: Option<String>,
    code_in: String,
}

impl SwarmPanel {
    fn new(root: PathBuf) -> SwarmPanel {
        let path = root.join("swarm.txt");
        let pool = Pool {
            book: Book::default(),
            merger: MessageMerger::new(5000, 5000),
            board: TrackBoard::default(),
            since: HashMap::new(),
            note: String::new(),
            scan: None,
        };
        let link = Link {
            host: Arc::new(AppHost::new(root)),
            net: Mutex::new(SwarmNet::new()),
            pool: Mutex::new(pool),
            clients: Mutex::default(),
            busy: AtomicBool::new(false),
            epoch: AtomicU64::new(0),
            path,
        };
        SwarmPanel {
            s: Saved::default(),
            link: Arc::new(link),
            ctl: None,
            on: false,
            previewing: false,
            err: String::new(),
            pair_code: String::new(),
            pair_until: None,
            paired_seen: 0,
            pairing_with: None,
            code_in: String::new(),
        }
    }

    /// Read `swarm.txt` once (the first time the window is drawn or the swarm starts).
    fn load_book(&mut self) {
        let mut g = self.link.pool();
        if g.book.own_id.is_empty() {
            g.book = Book::load(&self.link.path);
        }
    }

    /// What this node announces now.
    fn describe(&self, cx: &PanelCtx<'_>) -> Announce {
        let id = self.link.pool().book.own_id.clone();
        let snap = cx.snapshot;
        let radio = matches!(
            cx.source,
            Some(
                onair_core::SourceKind::RtlTcp { .. }
                    | onair_core::SourceKind::RtlUsb { .. }
                    | onair_core::SourceKind::Device { .. }
            )
        );
        let name = if self.s.name.trim().is_empty() {
            format!("RustyAir-{}", id.get(..4).unwrap_or(""))
        } else {
            self.s.name.trim().to_string()
        };
        let (lo, hi) = if radio {
            (
                self.s.lo_mhz.max(0.0) * 1e6,
                self.s.hi_mhz.max(self.s.lo_mhz).max(0.0) * 1e6,
            )
        } else {
            (0.0, 0.0)
        };
        Announce {
            id,
            name,
            radio: if snap.source.is_empty() {
                "none".into()
            } else {
                snap.source.clone()
            },
            mode: if snap.running {
                onair_modes::registry::name(cx.mode).to_string()
            } else {
                "idle".into()
            },
            summary: if snap.running {
                format!("receiving {:.3} MHz", (cx.center + cx.offset) / 1e6)
            } else {
                "stopped".into()
            },
            lo_hz: lo,
            hi_hz: hi,
            load: 0,
            ctl_port: self.ctl.as_ref().map_or(0, |c| c.port()),
        }
    }

    fn switch_on(&mut self, cx: &PanelCtx<'_>) {
        self.err.clear();
        self.load_book();
        let mut ctl = SwarmCtlServer::new(self.link.host.clone());
        let link = self.link.clone();
        ctl.set_on_paired(move |token, peer| {
            let mut g = link.pool();
            g.book.ins.push((
                format!("paired {}", peer.split(':').next().unwrap_or(peer)),
                token.to_string(),
            ));
            link.save(&g);
            g.note = "A node paired with this node.".into();
        });
        for (label, token) in &self.link.pool().book.ins {
            ctl.add_token(token, label);
        }
        if let Err(e) = ctl.start(CTL_PORT, false).or_else(|_| ctl.start(0, false)) {
            self.err = e;
            return;
        }
        self.ctl = Some(ctl);
        let first = self.describe(cx);
        let own_id = first.id.clone();
        self.link.host.state().announce = first;
        let host = self.link.host.clone();
        if let Err(e) =
            lock(&self.link.net).start(&own_id, Box::new(move || host.state().announce.clone()))
        {
            self.err = e;
            self.ctl = None;
            return;
        }
        let epoch = self.link.epoch.fetch_add(1, Ordering::SeqCst) + 1;
        let link = self.link.clone();
        // The thread is not joined: it ends by itself when the epoch changes,
        // so a node that does not answer never holds the window.
        let _ = std::thread::Builder::new()
            .name("swarm-poll".into())
            .spawn(move || {
                let mut own_since = 0;
                loop {
                    for _ in 0..50 {
                        if link.epoch.load(Ordering::SeqCst) != epoch {
                            return;
                        }
                        std::thread::sleep(Duration::from_millis(100));
                    }
                    link.poll_once(&mut own_since, epoch);
                }
            });
        self.on = true;
    }

    fn switch_off(&mut self) {
        self.link.epoch.fetch_add(1, Ordering::SeqCst);
        lock(&self.link.net).stop();
        self.ctl = None;
        lock(&self.link.clients).clear();
        self.on = false;
        self.pair_code.clear();
        self.pair_until = None;
    }

    /// Run the controls that paired peers asked for, and add their memories.
    fn run_controls(&mut self, cx: &mut PanelCtx<'_>) {
        let (controls, mems) = {
            let mut g = self.link.host.state();
            (
                std::mem::take(&mut g.controls),
                std::mem::take(&mut g.new_mems),
            )
        };
        for c in controls {
            match c {
                Ctl::Start => cx.start_receiver(),
                Ctl::Stop => {
                    cx.send(Command::Stop);
                }
                Ctl::Frequency(hz) => cx.tune(Some(hz), Some(0.0)),
                Ctl::Mode(m) => cx.set_mode(m),
                Ctl::Gain(db) => {
                    cx.send(Command::SetGain(Some(db)));
                }
                Ctl::Rate(hz) => {
                    cx.send(Command::SetSampleRate(Some(hz)));
                }
            }
        }
        for m in mems {
            cx.add_memory(NewMemory {
                freq_hz: m.freq_hz,
                mode: m.mode,
                name: m.name,
                ..Default::default()
            });
        }
    }

    /// The capabilities of the paired nodes that are visible now.
    fn scan_caps(&self) -> Vec<Cap> {
        let outs = self.link.pool().book.outs.clone();
        let nodes = lock(&self.link.net).nodes();
        // The announce does not carry the bandwidth: 2 MHz is assumed.
        nodes
            .iter()
            .filter(|n| outs.iter().any(|p| p.node_id == n.info.id) && n.info.hi_hz > n.info.lo_hz)
            .map(|n| Cap {
                id: n.info.id.clone(),
                min_hz: n.info.lo_hz,
                max_hz: n.info.hi_hz,
                bw_hz: 2e6,
                load: n.info.load,
            })
            .collect()
    }
}

impl Panel for SwarmPanel {
    fn id(&self) -> &'static str {
        "net_swarm"
    }
    fn title(&self) -> &str {
        "LAN swarm"
    }
    fn group(&self) -> PanelGroup {
        PanelGroup::Network
    }
    fn tick(&mut self, cx: &mut PanelCtx<'_>) {
        if !self.on {
            return;
        }
        self.link.host.add_decodes(cx.new_decodes);
        let a = self.describe(cx);
        {
            let mut g = self.link.host.state();
            g.running = cx.snapshot.running;
            g.status = format!(
                "running={} {} {}",
                cx.snapshot.running as u8, a.mode, a.summary
            );
            g.announce = a;
        }
        self.run_controls(cx);
        if self.pair_until.is_some_and(|t| Instant::now() > t) {
            self.pair_code.clear();
            self.pair_until = None;
        }
    }
    fn ui(&mut self, ui: &mut Ui, cx: &mut PanelCtx<'_>) {
        self.draw(ui, cx);
    }
    fn save(&self) -> Option<String> {
        serde_json::to_string(&self.s).ok()
    }
    fn load(&mut self, saved: &str) {
        if let Ok(s) = serde_json::from_str(saved) {
            self.s = s;
        }
    }
}

impl Drop for SwarmPanel {
    fn drop(&mut self) {
        if self.on {
            self.switch_off();
        }
    }
}
