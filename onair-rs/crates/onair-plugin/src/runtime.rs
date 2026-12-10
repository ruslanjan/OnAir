// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One WebAssembly module of a plugin and its instances. The module is
//! checked one time when the plugin is loaded. Each receiver and each
//! speech decoder gets its own instance (its own memory), so the plugin can
//! keep its state in global variables and two channels never share state.
//!
//! The limits that keep the program safe from a bad plugin:
//! * memory: an instance cannot grow above `memory_mb` of the manifest;
//! * time: each call gets a quantity of "fuel" (one unit is about one
//!   WebAssembly instruction). A call that uses all of it is stopped, and
//!   the instance is not used again;
//! * a trap (a bad memory access, a division by zero, `unreachable`) stops
//!   only the instance. The program continues.

use crate::host_api;
use crate::output::Pending;
use onair_core::ModeId;
use onair_core::codec::SpeechDecoder;
use wasmi::{
    Config, Engine, Instance, Linker, Memory, Module, Store, StoreLimits, StoreLimitsBuilder,
    TrapCode, TypedFunc, WasmParams, WasmResults,
};

/// The largest WebAssembly file, bytes.
pub const MAX_WASM: u64 = 16 << 20;
/// Fuel for the start of an instance and for `onair_mode_open` / `onair_codec_open`.
pub const FUEL_OPEN: u64 = 400_000_000;
/// Fuel for a short call (a setting, a reset, the tuning).
pub const FUEL_CALL: u64 = 50_000_000;

/// The data of the host that belongs to one instance.
pub struct Host {
    limits: StoreLimits,
    pub out: Pending,
    /// The name of the plugin, for the log.
    pub name: String,
    /// The mode of the receiver that owns the instance (decodes carry it).
    pub mode: ModeId,
    /// The decoders that the plugin opened with `onair.codec_open`; the handle is the index + 1.
    pub decoders: Vec<Option<Box<dyn SpeechDecoder>>>,
}

/// The checked module of a plugin; cheap to copy.
#[derive(Clone)]
pub struct Code {
    engine: Engine,
    module: Module,
    linker: std::sync::Arc<Linker<Host>>,
    memory_bytes: usize,
    name: String,
}

impl Code {
    /// Checks the bytes of a WebAssembly file. `name` is the plugin id.
    pub fn new(name: &str, wasm: &[u8], memory_mb: u32) -> Result<Code, String> {
        let mut config = Config::default();
        config.consume_fuel(true);
        let engine = Engine::new(&config);
        let module = Module::new(&engine, wasm)
            .map_err(|e| format!("the WebAssembly file is not valid: {e}"))?;
        let mut linker = <Linker<Host>>::new(&engine);
        host_api::define(&mut linker).map_err(|e| format!("host functions: {e}"))?;
        let linker = std::sync::Arc::new(linker);
        let code = Code {
            engine,
            module,
            linker,
            memory_bytes: (memory_mb as usize) << 20,
            name: name.to_owned(),
        };
        // An instance must start one time, else the file is of no use.
        let mut g = code.instance(ModeId("plugin"))?;
        let abi = g
            .call::<(), i32>("onair_abi", (), FUEL_CALL)?
            .ok_or("it does not export the function onair_abi")?;
        if abi != crate::manifest::ABI as i32 {
            return Err(format!(
                "it was built for plugin interface version {abi}, this program has version {}",
                crate::manifest::ABI
            ));
        }
        Ok(code)
    }

    /// True when the module exports a function with this name.
    pub fn exports(&self, name: &str) -> bool {
        self.module
            .get_export(name)
            .is_some_and(|e| e.func().is_some())
    }

    /// A new instance with its own memory.
    pub fn instance(&self, mode: ModeId) -> Result<Guest, String> {
        let limits = StoreLimitsBuilder::new()
            .memory_size(self.memory_bytes)
            .memories(1)
            .tables(4)
            .table_elements(1 << 20)
            .instances(1)
            .build();
        let host = Host {
            limits,
            out: Pending::default(),
            name: self.name.clone(),
            mode,
            decoders: Vec::new(),
        };
        let mut store = Store::new(&self.engine, host);
        store.limiter(|h| &mut h.limits);
        store.set_fuel(FUEL_OPEN).map_err(|e| e.to_string())?;
        let instance = self
            .linker
            .instantiate_and_start(&mut store, &self.module)
            .map_err(|e| format!("it did not start: {}", explain(&e)))?;
        let memory = instance
            .get_export(&store, "memory")
            .and_then(|e| e.into_memory())
            .ok_or("it does not export its memory (\"memory\")")?;
        let alloc = instance
            .get_typed_func::<i32, i32>(&store, "onair_alloc")
            .map_err(|_| "it does not export the function onair_alloc")?;
        let mut g = Guest {
            store,
            instance,
            memory,
            alloc,
            buffers: Vec::new(),
            dead: None,
        };
        // the start function of a C library, when there is one
        g.call::<(), ()>("_initialize", (), FUEL_OPEN)?;
        Ok(g)
    }
}

/// A short text for an error of the interpreter.
pub fn explain(e: &wasmi::Error) -> String {
    match e.as_trap_code() {
        Some(TrapCode::OutOfFuel) => {
            "it used too much processor time in one call (a loop without an end?)".into()
        }
        Some(TrapCode::StackOverflow) => "its call stack became too deep".into(),
        Some(t) => format!("it stopped with a trap: {t}"),
        None => e.to_string(),
    }
}

/// One instance of a plugin module.
pub struct Guest {
    store: Store<Host>,
    instance: Instance,
    memory: Memory,
    alloc: TypedFunc<i32, i32>,
    /// The buffers in the memory of the plugin that the host writes to: (pointer, size).
    buffers: Vec<(u32, usize)>,
    /// Why the instance cannot be used again.
    dead: Option<String>,
}

impl Guest {
    pub fn host(&mut self) -> &mut Host {
        self.store.data_mut()
    }

    /// What the plugin reported and the receiver has not taken yet.
    pub fn out(&self) -> &Pending {
        &self.store.data().out
    }

    /// Why the instance stopped, if it did.
    pub fn dead(&self) -> Option<&str> {
        self.dead.as_deref()
    }

    /// An exported function with these types, or None when the plugin does not have it.
    pub fn func<P: WasmParams, R: WasmResults>(&self, name: &str) -> Option<TypedFunc<P, R>> {
        self.instance.get_typed_func::<P, R>(&self.store, name).ok()
    }

    /// Calls a function with a fuel limit. After an error the instance is dead.
    pub fn run<P: WasmParams, R: WasmResults>(
        &mut self,
        f: &TypedFunc<P, R>,
        params: P,
        fuel: u64,
    ) -> Result<R, String> {
        if let Some(why) = &self.dead {
            return Err(why.clone());
        }
        self.store.set_fuel(fuel).map_err(|e| e.to_string())?;
        f.call(&mut self.store, params).map_err(|e| {
            let why = explain(&e);
            self.dead = Some(why.clone());
            why
        })
    }

    /// Calls an exported function by name. `Ok(None)`: the plugin does not export it.
    pub fn call<P: WasmParams, R: WasmResults>(
        &mut self,
        name: &str,
        params: P,
        fuel: u64,
    ) -> Result<Option<R>, String> {
        match self.func::<P, R>(name) {
            Some(f) => self.run(&f, params, fuel).map(Some),
            None => Ok(None),
        }
    }

    /// The pointer of buffer number `slot` in the memory of the plugin, with room for `bytes`.
    /// The plugin gives the memory (`onair_alloc`); a buffer that is too small is replaced.
    pub fn buffer(&mut self, slot: usize, bytes: usize) -> Result<u32, String> {
        if self.buffers.len() <= slot {
            self.buffers.resize(slot + 1, (0, 0));
        }
        if self.buffers[slot].1 >= bytes && self.buffers[slot].0 != 0 {
            return Ok(self.buffers[slot].0);
        }
        let size = bytes.max(64).next_power_of_two();
        let alloc = self.alloc;
        let ptr = self.run(&alloc, size as i32, FUEL_CALL)? as u32;
        let end = ptr as usize + size;
        if ptr == 0 || end > self.memory.data_size(&self.store) {
            let why = format!("onair_alloc({size}) gave no memory");
            self.dead = Some(why.clone());
            return Err(why);
        }
        self.buffers[slot] = (ptr, size);
        Ok(ptr)
    }

    /// Copies bytes into the memory of the plugin.
    pub fn write(&mut self, ptr: u32, data: &[u8]) -> Result<(), String> {
        self.memory
            .write(&mut self.store, ptr as usize, data)
            .map_err(|_| "a host buffer is outside the memory of the plugin".to_owned())
    }

    /// Copies bytes from the memory of the plugin.
    pub fn read(&self, ptr: u32, out: &mut [u8]) -> Result<(), String> {
        self.memory
            .read(&self.store, ptr as usize, out)
            .map_err(|_| "a host buffer is outside the memory of the plugin".to_owned())
    }
}
