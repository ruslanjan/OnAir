// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// This file is included in `runtime::interp` and in `runtime::jit` (see runtime.rs): the
// same text is compiled one time for each WebAssembly runtime, with `vm` as that runtime.
// The module that includes it gives the small parts that are different in the two
// runtimes: `engine`, `instantiate`, `explain`, `host_err`, `val`, `as_i32`.

use crate::output::Pending;
use crate::runtime::{Arg, CodeApi, FUEL_CALL, FUEL_OPEN, Guest, GuestApi, Host};
use rusty_air_sdr_core::ModeId;
use std::sync::Arc;

/// The data of one instance: the limits of this runtime and the data of the host.
pub struct State {
    limits: vm::StoreLimits,
    host: Host,
}

/// The checked module of a plugin in this runtime.
pub struct VmCode {
    engine: vm::Engine,
    module: vm::Module,
    linker: Arc<vm::Linker<State>>,
    memory_bytes: usize,
    name: String,
}

impl VmCode {
    /// Checks (and, in the JIT runtime, compiles) the bytes of a WebAssembly file.
    pub fn new(name: &str, wasm: &[u8], memory_bytes: usize) -> Result<VmCode, String> {
        let engine = engine()?;
        let module = vm::Module::new(&engine, wasm)
            .map_err(|e| format!("the WebAssembly file is not valid: {}", explain(&e)))?;
        let mut linker = <vm::Linker<State>>::new(&engine);
        define(&mut linker).map_err(|e| format!("host functions: {e}"))?;
        Ok(VmCode {
            engine,
            module,
            linker: Arc::new(linker),
            memory_bytes,
            name: name.to_owned(),
        })
    }
}

impl CodeApi for VmCode {
    fn exports(&self, name: &str) -> bool {
        let has = |n: &str| self.module.get_export(n).is_some_and(|e| e.func().is_some());
        has(name) || crate::runtime::legacy_export(name).is_some_and(|n| has(&n))
    }

    fn instance(&self, mode: ModeId) -> Result<Guest, String> {
        let limits = vm::StoreLimitsBuilder::new()
            .memory_size(self.memory_bytes)
            .memories(1)
            .tables(4)
            .table_elements(1 << 20)
            .instances(1)
            .build();
        let host = Host {
            out: Pending::default(),
            name: self.name.clone(),
            mode,
            decoders: Vec::new(),
        };
        let mut store = vm::Store::new(&self.engine, State { limits, host });
        store.limiter(|s| &mut s.limits);
        store.set_fuel(FUEL_OPEN).map_err(|e| e.to_string())?;
        let instance = instantiate(&self.linker, &mut store, &self.module)
            .map_err(|e| format!("it did not start: {}", explain(&e)))?;
        let memory = instance
            .get_export(&mut store, "memory")
            .and_then(|e| e.into_memory())
            .ok_or("it does not export its memory (\"memory\")")?;
        let mut g = VmGuest {
            store,
            instance,
            memory,
            buffers: Vec::new(),
            dead: None,
        };
        if !g.has("rusty_air_sdr_alloc") {
            return Err("it does not export the function rusty_air_sdr_alloc".into());
        }
        // the start function of a C library, when there is one
        g.call("_initialize", &[], FUEL_OPEN)?;
        Ok(Box::new(g))
    }
}

/// One instance of a plugin module in this runtime.
struct VmGuest {
    store: vm::Store<State>,
    instance: vm::Instance,
    memory: vm::Memory,
    /// The buffers in the memory of the plugin that the host writes to: (pointer, size).
    buffers: Vec<(u32, usize)>,
    /// Why the instance cannot be used again.
    dead: Option<String>,
}

impl VmGuest {
    fn kill(&mut self, why: String) -> String {
        self.dead = Some(why.clone());
        why
    }

    /// The exported function `name`, else its name in a plugin made for OnAir SDR.
    fn func(&mut self, name: &str) -> Option<vm::Func> {
        if let Some(f) = self.instance.get_func(&mut self.store, name) {
            return Some(f);
        }
        let old = crate::runtime::legacy_export(name)?;
        self.instance.get_func(&mut self.store, &old)
    }
}

impl GuestApi for VmGuest {
    fn host(&mut self) -> &mut Host {
        &mut self.store.data_mut().host
    }

    fn out(&self) -> &Pending {
        &self.store.data().host.out
    }

    fn dead(&self) -> Option<&str> {
        self.dead.as_deref()
    }

    fn has(&mut self, name: &str) -> bool {
        self.func(name).is_some()
    }

    fn call(&mut self, name: &str, args: &[Arg], fuel: u64) -> Result<Option<i32>, String> {
        if let Some(why) = &self.dead {
            return Err(why.clone());
        }
        let Some(f) = self.func(name) else {
            return Ok(None);
        };
        let ty = f.ty(&self.store);
        if ty.params().len() != args.len() || ty.results().len() > 1 {
            return Err(self.kill(format!(
                "the function {name} of the plugin has the wrong parameters"
            )));
        }
        let args: Vec<vm::Val> = args.iter().map(val).collect();
        let mut results = vec![vm::Val::I32(0); ty.results().len()];
        self.store.set_fuel(fuel).map_err(|e| e.to_string())?;
        match f.call(&mut self.store, &args, &mut results) {
            Ok(()) => Ok(Some(results.first().and_then(as_i32).unwrap_or(0))),
            Err(e) => Err(self.kill(explain(&e))),
        }
    }

    fn buffer(&mut self, slot: usize, bytes: usize) -> Result<u32, String> {
        if self.buffers.len() <= slot {
            self.buffers.resize(slot + 1, (0, 0));
        }
        if self.buffers[slot].1 >= bytes && self.buffers[slot].0 != 0 {
            return Ok(self.buffers[slot].0);
        }
        let size = bytes.max(64).next_power_of_two();
        let ptr = self
            .call("rusty_air_sdr_alloc", &[Arg::I32(size as i32)], FUEL_CALL)?
            .unwrap_or(0) as u32;
        if ptr == 0 || ptr as usize + size > self.memory.data_size(&self.store) {
            return Err(self.kill(format!("rusty_air_sdr_alloc({size}) gave no memory")));
        }
        self.buffers[slot] = (ptr, size);
        Ok(ptr)
    }

    fn write(&mut self, ptr: u32, data: &[u8]) -> Result<(), String> {
        self.memory
            .write(&mut self.store, ptr as usize, data)
            .map_err(|_| "a host buffer is outside the memory of the plugin".to_owned())
    }

    fn read(&self, ptr: u32, out: &mut [u8]) -> Result<(), String> {
        self.memory
            .read(&self.store, ptr as usize, out)
            .map_err(|_| "a host buffer is outside the memory of the plugin".to_owned())
    }
}
