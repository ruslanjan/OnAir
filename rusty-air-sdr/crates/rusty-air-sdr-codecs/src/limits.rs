// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Resource limits of the codec helper process (`host`). The helper runs
//! native code that RustyAirSDR did not build. A time limit (`guard`) stops a
//! plug-in that does not answer; these limits stop a plug-in that takes
//! too much memory, before it can make a small computer swap or start the
//! out-of-memory killer, which can stop RustyAirSDR itself.
//!
//! - Linux: the data memory of the helper (`RLIMIT_DATA`: heap and private
//!   mappings, not the code of the libraries) is at most [`MEM_LIMIT`].
//!   When the plug-in asks for more, the allocation fails, the helper
//!   ends, and `guard` stops only that codec.
//! - Unix: no core file (`RLIMIT_CORE` = 0), so a crash of a plug-in does
//!   not write the memory of the helper to the disk.
//! - Windows and other systems: no limit yet; the time limit stays.
//!
//! A limit that the system refuses is not an error: the helper goes on
//! with the time limit only.

/// The most data memory of one codec helper. A speech codec needs a few
/// megabytes; this leaves much space and still protects a computer with
/// 1 GB of memory.
pub const MEM_LIMIT: u64 = 256 * 1024 * 1024;

/// Sets the limits of this process. Call it in the helper before the
/// plug-in is loaded.
pub(crate) fn apply() {
    // The type of the resource number is not the same on all systems
    // (glibc: an unsigned enum), so a macro and not a function.
    #[cfg(unix)]
    macro_rules! set {
        ($res:expr, $value:expr) => {{
            let lim = libc::rlimit {
                rlim_cur: $value as libc::rlim_t,
                rlim_max: $value as libc::rlim_t,
            };
            // SAFETY: setrlimit reads one rlimit struct that lives on the stack during the call.
            let _ = unsafe { libc::setrlimit($res, &lim) };
        }};
    }
    #[cfg(unix)]
    set!(libc::RLIMIT_CORE, 0u64);
    #[cfg(any(target_os = "linux", target_os = "android"))]
    set!(libc::RLIMIT_DATA, MEM_LIMIT);
}
