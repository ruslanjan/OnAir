// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CPU time of this process on Windows, for the "cpu" of the status
//! bar. Two functions of kernel32 are declared here, so no crate is added.

use std::ffi::c_void;

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct FileTime {
    low: u32,
    high: u32,
}

impl FileTime {
    /// 100 ns units to seconds.
    fn seconds(self) -> f64 {
        ((u64::from(self.high) << 32) | u64::from(self.low)) as f64 * 1e-7
    }
}

#[link(name = "kernel32")]
unsafe extern "system" {
    fn GetCurrentProcess() -> *mut c_void;
    fn GetProcessTimes(
        process: *mut c_void,
        creation: *mut FileTime,
        exit: *mut FileTime,
        kernel: *mut FileTime,
        user: *mut FileTime,
    ) -> i32;
}

/// Kernel + user CPU seconds of this process.
pub fn process_cpu_seconds() -> Option<f64> {
    let (mut creation, mut exit, mut kernel, mut user) = (
        FileTime::default(),
        FileTime::default(),
        FileTime::default(),
        FileTime::default(),
    );
    // SAFETY: the pseudo handle of the current process is always valid, and
    // the four pointers are to FILETIME-shaped values that live for the call.
    let ok = unsafe {
        GetProcessTimes(
            GetCurrentProcess(),
            &mut creation,
            &mut exit,
            &mut kernel,
            &mut user,
        )
    };
    (ok != 0).then(|| kernel.seconds() + user.seconds())
}
