// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Opens the links of the app (About, Help, "Report a bug") on Windows.
//!
//! egui gives a clicked link to the `webbrowser` crate. On Windows that crate
//! reads the command line of the default browser from the registry and puts
//! the address where it finds `%1`. A browser that is registered in another
//! way (no `%1` of its own in the command, a packaged app) then starts
//! without the address: a blank page. So on Windows the links are taken from
//! the frame here and given to the shell (`ShellExecuteW`), the same way as a
//! link clicked in any other program. One function of shell32 is declared
//! here, so no crate is added. The other systems keep the way of egui.

use egui::Context;

/// True for an address that may go to the shell: a web page only, never a file or a program.
#[cfg(any(windows, test))]
pub fn is_web_url(url: &str) -> bool {
    let rest = url.strip_prefix("https://").or_else(|| url.strip_prefix("http://"));
    rest.is_some_and(|r| !r.is_empty() && !url.chars().any(|c| c.is_control() || c.is_whitespace() || c == '"'))
}

/// Takes the links that were clicked in this frame out of the output of egui.
#[cfg(any(windows, test))]
fn take(ctx: &Context) -> Vec<String> {
    use egui::OutputCommand;
    ctx.output_mut(|o| {
        let mut urls = Vec::new();
        o.commands.retain(|c| match c {
            OutputCommand::OpenUrl(u) => {
                urls.push(u.url.clone());
                false
            }
            _ => true,
        });
        urls
    })
}

#[cfg(windows)]
#[link(name = "shell32")]
unsafe extern "system" {
    fn ShellExecuteW(hwnd: *mut std::ffi::c_void, operation: *const u16, file: *const u16, parameters: *const u16, directory: *const u16, show: i32) -> isize;
}

/// Opens a web address in the default browser through the shell.
#[cfg(windows)]
fn open(url: &str) {
    if !is_web_url(url) {
        log::warn!("link not opened (not a web address): {url}");
        return;
    }
    let wide = |s: &str| s.encode_utf16().chain(std::iter::once(0)).collect::<Vec<u16>>();
    let (verb, file) = (wide("open"), wide(url));
    // SAFETY: both strings end with a zero and live for the call; the other pointers may be null.
    let code = unsafe { ShellExecuteW(std::ptr::null_mut(), verb.as_ptr(), file.as_ptr(), std::ptr::null(), std::ptr::null(), 1) };
    if code <= 32 {
        log::warn!("cannot open {url}: ShellExecute error {code}");
    }
}

/// Call at the end of each frame. On Windows it opens the clicked links; elsewhere egui does.
pub fn end_frame(ctx: &Context) {
    #[cfg(windows)]
    for url in take(ctx) {
        open(&url);
    }
    #[cfg(not(windows))]
    let _ = ctx;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_links_of_the_app_are_web_addresses() {
        use rusty_air_sdr_core::{DISCORD_URL, FORK_URL, ISSUES_URL, RELEASES_URL};
        for u in [FORK_URL, ISSUES_URL, RELEASES_URL, DISCORD_URL, "https://on-air.dev"] {
            assert!(is_web_url(u), "{u}");
        }
        assert!(ISSUES_URL.ends_with("/RustyAirSDR/issues"));
        assert!(DISCORD_URL.starts_with("https://discord.gg/"));
    }

    #[test]
    fn files_and_programs_never_go_to_the_shell() {
        for u in ["", "https://", "file:///C:/Windows/system32/calc.exe", "calc.exe", "C:\\x.bat", "https://a b", "https://a\" & calc", "mailto:x@y.z"] {
            assert!(!is_web_url(u), "{u}");
        }
    }

    #[test]
    fn a_clicked_link_is_taken_once_and_other_commands_stay() {
        let ctx = Context::default();
        let mut out = ctx.run_ui(egui::RawInput::default(), |ui| {
            ui.ctx().open_url(egui::OpenUrl::new_tab(rusty_air_sdr_core::ISSUES_URL));
            ui.ctx().copy_text("x".into());
            assert_eq!(take(ui.ctx()), [rusty_air_sdr_core::ISSUES_URL]);
            assert!(take(ui.ctx()).is_empty());
            assert_eq!(ui.ctx().output(|o| o.commands.len()), 1);
        });
        assert_eq!(out.platform_output.commands.len(), 1);
        out.textures_delta.clear();
    }
}
