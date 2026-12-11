// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One WebAssembly module of a plugin and its instances. The module is
//! checked one time when the plugin is loaded. Each receiver and each
//! speech decoder gets its own instance (its own memory), so the plugin can
//! keep its state in global variables and two channels never share state.
//!
//! There are two runtimes ([`Runtime`]):
//! * the JIT compiler (`wasmtime`), on x86-64 and ARM64: the code of the
//!   plugin becomes machine code, about 2 times slower than built-in code;
//! * the interpreter (`wasmi`), on each target: small, much slower.
//!
//! The same text (`vm_guest.rs`, `vm_host.rs`) is compiled for each of
//! them, so the two have the same limits and the same host functions.
//!
//! The limits that keep the program safe from a bad plugin:
//! * memory: an instance cannot grow above `memory_mb` of the manifest;
//! * time: each call gets a quantity of "fuel" (one unit is about one
//!   WebAssembly instruction). A call that uses all of it is stopped, and
//!   the instance is not used again;
//! * a trap (a bad memory access, a division by zero, `unreachable`) stops
//!   only the instance. The program continues.

use crate::output::Pending;
use rusty_air_sdr_core::ModeId;
use rusty_air_sdr_core::codec::SpeechDecoder;
use std::sync::Arc;

/// The largest WebAssembly file, bytes.
pub const MAX_WASM: u64 = 16 << 20;
/// Fuel for the start of an instance and for `rusty_air_sdr_mode_open` / `rusty_air_sdr_codec_open`.
pub const FUEL_OPEN: u64 = 400_000_000;
/// Fuel for a short call (a setting, a reset, the tuning).
pub const FUEL_CALL: u64 = 50_000_000;
/// The most PCM samples that one coded frame gives.
pub const MAX_PCM: usize = 16_000;
/// The environment variable that selects the runtime: `jit` or `interpreter`.
pub const RUNTIME_ENV: &str = "RUSTYAIRSDR_PLUGIN_RUNTIME";
/// The import module of the host functions (`docs/PLUGINS.md`).
pub const HOST_MODULE: &str = "rusty_air_sdr";
/// The import module of plugins made for OnAir SDR. It is still accepted.
pub const LEGACY_HOST_MODULE: &str = "onair";

/// The export name that a plugin made for OnAir SDR uses for `name`
/// (`rusty_air_sdr_mode_open` gives `onair_mode_open`).
pub fn legacy_export(name: &str) -> Option<String> {
    name.strip_prefix("rusty_air_sdr_").map(|r| format!("onair_{r}"))
}

/// How the code of a plugin runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Runtime {
    /// Compiled to machine code (x86-64 and ARM64 only).
    Jit,
    /// Interpreted (each target).
    Interpreter,
}

impl Runtime {
    /// The runtimes of this build, the default first.
    pub fn available() -> &'static [Runtime] {
        if cfg!(any(target_arch = "x86_64", target_arch = "aarch64")) {
            &[Runtime::Jit, Runtime::Interpreter]
        } else {
            &[Runtime::Interpreter]
        }
    }

    /// The runtime for this run: the value of `RUSTYAIRSDR_PLUGIN_RUNTIME` when this
    /// build has that runtime, else the default of the build.
    pub fn selected() -> Runtime {
        if let Some(r) = FOR_THREAD.with(std::cell::Cell::get) {
            return r;
        }
        let want = std::env::var(RUNTIME_ENV).unwrap_or_default();
        *Runtime::available()
            .iter()
            .find(|r| r.name() == want.trim())
            .unwrap_or(&Runtime::available()[0])
    }

    /// Sets the runtime for the plugins that this thread loads from now on (None: the usual
    /// selection). For tests, which run the same plugin on each runtime.
    pub fn set_for_thread(runtime: Option<Runtime>) {
        FOR_THREAD.with(|c| c.set(runtime.filter(|r| Runtime::available().contains(r))));
    }

    /// `jit` or `interpreter`.
    pub fn name(self) -> &'static str {
        match self {
            Runtime::Jit => "jit",
            Runtime::Interpreter => "interpreter",
        }
    }
}

thread_local! {
    static FOR_THREAD: std::cell::Cell<Option<Runtime>> = const { std::cell::Cell::new(None) };
}

/// The data of the host that belongs to one instance.
pub struct Host {
    pub out: Pending,
    /// The name of the plugin, for the log.
    pub name: String,
    /// The mode of the receiver that owns the instance (decodes carry it).
    pub mode: ModeId,
    /// The decoders that the plugin opened with `rusty_air_sdr.codec_open`; the handle is the index + 1.
    pub decoders: Vec<Option<Box<dyn SpeechDecoder>>>,
}

/// An argument of a function of the plugin.
#[derive(Debug, Clone, Copy)]
pub enum Arg {
    I32(i32),
    F64(f64),
}

/// One instance of a plugin module, in the one or the other runtime.
pub trait GuestApi: Send {
    fn host(&mut self) -> &mut Host;
    /// What the plugin reported and the receiver has not taken yet.
    fn out(&self) -> &Pending;
    /// Why the instance stopped, if it did.
    fn dead(&self) -> Option<&str>;
    /// True when the plugin exports a function with this name.
    fn has(&mut self, name: &str) -> bool;
    /// Calls an exported function with a fuel limit. `Ok(None)`: the plugin does not
    /// export it. `Ok(Some(x))`: its `i32` result, or 0 when it has no result. After an
    /// error the instance is dead.
    fn call(&mut self, name: &str, args: &[Arg], fuel: u64) -> Result<Option<i32>, String>;
    /// The pointer of buffer number `slot` in the memory of the plugin, with room for
    /// `bytes`. The plugin gives the memory (`rusty_air_sdr_alloc`); a buffer that is too small
    /// is replaced.
    fn buffer(&mut self, slot: usize, bytes: usize) -> Result<u32, String>;
    /// Copies bytes into the memory of the plugin.
    fn write(&mut self, ptr: u32, data: &[u8]) -> Result<(), String>;
    /// Copies bytes from the memory of the plugin.
    fn read(&self, ptr: u32, out: &mut [u8]) -> Result<(), String>;
}

/// One instance of a plugin module.
pub type Guest = Box<dyn GuestApi>;

/// The checked module of a plugin, in the one or the other runtime.
pub trait CodeApi: Send + Sync {
    /// True when the module exports a function with this name.
    fn exports(&self, name: &str) -> bool;
    /// A new instance with its own memory.
    fn instance(&self, mode: ModeId) -> Result<Guest, String>;
}

/// The checked module of a plugin; cheap to copy.
#[derive(Clone)]
pub struct Code {
    inner: Arc<dyn CodeApi>,
    runtime: Runtime,
}

impl Code {
    /// Checks the bytes of a WebAssembly file for the runtime of this run
    /// ([`Runtime::selected`]). `name` is the plugin id. When the JIT runtime cannot
    /// take the file, the interpreter is tried.
    pub fn new(name: &str, wasm: &[u8], memory_mb: u32) -> Result<Code, String> {
        let first = Runtime::selected();
        match Code::with_runtime(name, wasm, memory_mb, first) {
            Err(e) if first == Runtime::Jit => {
                log::warn!(
                    "plugin {name}: the JIT runtime did not take it ({e}); the interpreter is tried"
                );
                Code::with_runtime(name, wasm, memory_mb, Runtime::Interpreter)
            }
            r => r,
        }
    }

    /// As [`Code::new`], for one runtime.
    pub fn with_runtime(
        name: &str,
        wasm: &[u8],
        memory_mb: u32,
        runtime: Runtime,
    ) -> Result<Code, String> {
        let bytes = (memory_mb as usize) << 20;
        let inner: Arc<dyn CodeApi> = match runtime {
            #[cfg(any(target_arch = "x86_64", target_arch = "aarch64"))]
            Runtime::Jit => Arc::new(jit::VmCode::new(name, wasm, bytes)?),
            #[cfg(not(any(target_arch = "x86_64", target_arch = "aarch64")))]
            Runtime::Jit => return Err("this build has no JIT runtime".into()),
            Runtime::Interpreter => Arc::new(interp::VmCode::new(name, wasm, bytes)?),
        };
        let code = Code { inner, runtime };
        // An instance must start one time, else the file is of no use.
        let mut g = code.instance(ModeId("plugin"))?;
        let abi = g
            .call("rusty_air_sdr_abi", &[], FUEL_CALL)?
            .ok_or("it does not export the function rusty_air_sdr_abi")?;
        if abi != crate::manifest::ABI as i32 {
            return Err(format!(
                "it was built for plugin interface version {abi}, this program has version {}",
                crate::manifest::ABI
            ));
        }
        Ok(code)
    }

    /// The runtime that runs this module.
    pub fn runtime(&self) -> Runtime {
        self.runtime
    }

    /// True when the module exports a function with this name.
    pub fn exports(&self, name: &str) -> bool {
        self.inner.exports(name)
    }

    /// A new instance with its own memory.
    pub fn instance(&self, mode: ModeId) -> Result<Guest, String> {
        self.inner.instance(mode)
    }
}

/// The interpreter (`wasmi`).
mod interp {
    use wasmi as vm;

    fn engine() -> Result<vm::Engine, String> {
        let mut config = vm::Config::default();
        config.consume_fuel(true);
        Ok(vm::Engine::new(&config))
    }

    fn instantiate(
        linker: &vm::Linker<State>,
        store: &mut vm::Store<State>,
        module: &vm::Module,
    ) -> Result<vm::Instance, vm::Error> {
        linker.instantiate_and_start(store, module)
    }

    fn host_err(message: &'static str) -> vm::Error {
        vm::Error::new(message)
    }

    /// A short text for an error of the runtime.
    fn explain(e: &vm::Error) -> String {
        match e.as_trap_code() {
            Some(vm::TrapCode::OutOfFuel) => super::TOO_LONG.into(),
            Some(vm::TrapCode::StackOverflow) => super::TOO_DEEP.into(),
            Some(t) => format!("it stopped with a trap: {t}"),
            None => e.to_string(),
        }
    }

    fn val(a: &super::Arg) -> vm::Val {
        match *a {
            super::Arg::I32(x) => vm::Val::I32(x),
            super::Arg::F64(x) => vm::Val::F64(x.into()),
        }
    }

    fn as_i32(v: &vm::Val) -> Option<i32> {
        v.i32()
    }

    include!("vm_guest.rs");
    include!("vm_host.rs");
}

/// The JIT compiler (`wasmtime` with Cranelift).
#[cfg(any(target_arch = "x86_64", target_arch = "aarch64"))]
mod jit {
    use wasmtime as vm;

    fn engine() -> Result<vm::Engine, String> {
        let mut config = vm::Config::new();
        config.consume_fuel(true);
        vm::Engine::new(&config).map_err(|e| format!("the JIT runtime did not start: {e}"))
    }

    fn instantiate(
        linker: &vm::Linker<State>,
        store: &mut vm::Store<State>,
        module: &vm::Module,
    ) -> Result<vm::Instance, vm::Error> {
        linker.instantiate(store, module)
    }

    fn host_err(message: &'static str) -> vm::Error {
        vm::Error::msg(message)
    }

    /// A short text for an error of the runtime.
    fn explain(e: &vm::Error) -> String {
        match e.downcast_ref::<vm::Trap>() {
            Some(vm::Trap::OutOfFuel) => super::TOO_LONG.into(),
            Some(vm::Trap::StackOverflow) => super::TOO_DEEP.into(),
            Some(t) => format!("it stopped with a trap: {t}"),
            // the first cause is the message; the rest is the call stack of the plugin
            None => e.root_cause().to_string(),
        }
    }

    fn val(a: &super::Arg) -> vm::Val {
        match *a {
            super::Arg::I32(x) => vm::Val::I32(x),
            super::Arg::F64(x) => vm::Val::F64(x.to_bits()),
        }
    }

    fn as_i32(v: &vm::Val) -> Option<i32> {
        v.i32()
    }

    include!("vm_guest.rs");
    include!("vm_host.rs");
}

const TOO_LONG: &str = "it used too much processor time in one call (a loop without an end?)";
const TOO_DEEP: &str = "its call stack became too deep";
