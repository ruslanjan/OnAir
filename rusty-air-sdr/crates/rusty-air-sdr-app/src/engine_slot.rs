// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The app's hold on the engine. The UI only calls the non-blocking parts of
//! the engine API (`send`, `snapshot`, `take_decodes`, `take_text`). If the engine fails
//! (a panic), the slot keeps the message for the status bar and the app goes
//! on without an engine until the user starts it again.

use rusty_air_sdr_core::{Decode, TextOut};
use rusty_air_sdr_engine::{Command, DecodeInjector, Engine, EngineConfig, Snapshot, Tap, TapId};
use std::any::Any;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;

#[derive(Default)]
pub struct EngineSlot {
    engine: Option<Engine>,
    error: Option<String>,
}

/// The text of a panic payload.
pub fn panic_text(p: &(dyn Any + Send)) -> String {
    if let Some(s) = p.downcast_ref::<&str>() {
        (*s).to_owned()
    } else if let Some(s) = p.downcast_ref::<String>() {
        s.clone()
    } else {
        "unknown error".to_owned()
    }
}

impl EngineSlot {
    pub fn spawn(cfg: EngineConfig, start_now: bool) -> Self {
        match catch_unwind(AssertUnwindSafe(|| Engine::spawn(cfg, start_now))) {
            Ok(e) => EngineSlot {
                engine: Some(e),
                error: None,
            },
            Err(p) => EngineSlot {
                engine: None,
                error: Some(format!("engine did not start: {}", panic_text(&*p))),
            },
        }
    }

    pub fn is_ok(&self) -> bool {
        self.engine.is_some()
    }

    /// Why there is no engine.
    pub fn error(&self) -> Option<&str> {
        self.error.as_deref()
    }

    fn guard<R>(&mut self, what: &str, f: impl FnOnce(&Engine) -> R) -> Option<R> {
        let e = self.engine.as_ref()?;
        match catch_unwind(AssertUnwindSafe(|| f(e))) {
            Ok(r) => Some(r),
            Err(p) => {
                self.error = Some(format!("engine failed in {what}: {}", panic_text(&*p)));
                if let Some(e) = self.engine.take() {
                    // its drop may fail too; the app must survive that
                    let _ = catch_unwind(AssertUnwindSafe(move || drop(e)));
                }
                None
            }
        }
    }

    /// Send a command. False when there is no engine or its queue is full.
    pub fn send(&mut self, cmd: Command) -> bool {
        #[cfg(test)]
        crate::hw_guard::check(&cmd);
        self.guard("send", |e| e.send(cmd)).unwrap_or(false)
    }

    pub fn snapshot(&mut self) -> Option<Arc<Snapshot>> {
        self.guard("snapshot", Engine::snapshot)
    }

    pub fn take_decodes(&mut self, max: usize) -> Vec<Decode> {
        self.guard("take_decodes", |e| e.take_decodes(max))
            .unwrap_or_default()
    }

    pub fn take_text(&mut self, max: usize) -> Vec<TextOut> {
        self.guard("take_text", |e| e.take_text(max))
            .unwrap_or_default()
    }

    /// Add a tap to the engine (platform panels). None without an engine.
    pub fn add_tap(&mut self, tap: Box<dyn Tap>) -> Option<TapId> {
        self.guard("add_tap", |e| e.add_tap(tap)).flatten()
    }

    /// Remove a tap. False without an engine.
    pub fn remove_tap(&mut self, id: TapId) -> bool {
        self.guard("remove_tap", |e| e.remove_tap(id))
            .unwrap_or(false)
    }

    pub fn decode_injector(&mut self) -> Option<DecodeInjector> {
        self.guard("decode_injector", Engine::decode_injector)
    }

    /// Ask the engine thread to stop and drop the handle.
    pub fn shutdown(&mut self) {
        self.send(Command::Shutdown);
        if let Some(e) = self.engine.take() {
            let _ = catch_unwind(AssertUnwindSafe(move || drop(e)));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn panic_payloads() {
        let a: Box<dyn Any + Send> = Box::new("boom");
        let b: Box<dyn Any + Send> = Box::new(String::from("bang"));
        let c: Box<dyn Any + Send> = Box::new(5u8);
        assert_eq!(panic_text(&*a), "boom");
        assert_eq!(panic_text(&*b), "bang");
        assert_eq!(panic_text(&*c), "unknown error");
    }

    #[test]
    fn empty_slot_is_harmless() {
        let mut s = EngineSlot::default();
        assert!(!s.is_ok());
        assert!(!s.send(Command::Start));
        assert!(s.snapshot().is_none());
        assert!(s.take_decodes(10).is_empty());
        assert!(s.take_text(10).is_empty());
        s.shutdown();
    }
}
