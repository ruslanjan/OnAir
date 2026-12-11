# Contributing to RustyAirSDR

RustyAirSDR is a separate Rust fork of OnAir SDR. The Rust code is in `rusty-air-sdr/` (it also uses the crates in `rust/`). The upstream C++ code is in `legacy/`: it is the porting reference and it is not built (`legacy/README.md`).

Thank you for helping! Bug reports, test results from your radio and pull requests are all welcome.

## Reporting a problem

Open an issue at https://github.com/ruslanjan/RustyAirSDR/issues (not on the upstream project). Push **Copy diagnostics** in the program and paste the text. Also say: what you did, what you expected, what happened, your operating system, your radio and the channel's standard (DVB-T2, DVB-T, ATSC, DAB). For the Rust app, the logs are in `%LOCALAPPDATA%\RustyAirSDR\logs` on Windows. A screenshot of the status bar and the constellations helps a lot. If a radio other than the HackRF behaves oddly, say so: those drivers are experimental.

## Building and testing

You need Rust 1.95 or later. On Linux, also install the ALSA, xkbcommon and GL development packages (see the README). Then, in `rusty-air-sdr/`:

```sh
cargo build --release --workspace
cargo test --release --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

From the repository root, `tools/gate/run.sh` runs the quick checks without a build (syntax, the 512-line rule of `rusty-air-sdr/tools/check_line_limit.py`, credits and licence coverage). CI runs the gate (`.github/workflows/gate.yml`) and the Rust build, tests and clippy on Linux with a build check on Windows (`.github/workflows/rust.yml`).

## Pull requests

- Keep a change focused, and explain **why** in the description. Small pull requests get reviewed faster.
- The gate and the Rust workflow must pass.
- A code file has a maximum of 512 lines. Split a larger file into modules.
- Add or extend a test when you change a receiver, the error correction or the player logic. The test-signal generators make most tests possible without a radio.
- Do not change the decoded output of a receiver unless that is the point of the change.
- When you port an upstream change, give the upstream commit in the commit message. Read the C++ code in `legacy/` (a comment such as "port of `core/src/x.cpp`" means `legacy/core/src/x.cpp`). Do not change `legacy/` to fix the fork.
- The Rust build must not read files in `legacy/`. Move a data file that a crate needs into that crate (the gate checks this).
- Match the style around you: short comments that say why, no large reformatting of lines you did not change.
- Say how you tested it, and on which system and radio.

## Licence

OnAir is released under the GNU General Public License v3.0 or later. By sending a contribution you agree that it is released under the same licence, including the attribution term in [ADDITIONAL-TERMS.md](ADDITIONAL-TERMS.md) (GPL section 7(b)). This is "inbound = outbound": you keep the copyright of your contribution, it is covered by the holder line "OnAir contributors" (see REUSE.toml and legacy/docs/PROVENANCE.md), and there is no copyright assignment. If your contribution contains code or data from another project, say so in the pull request with its licence; it needs a REUSE.toml entry and a THIRD_PARTY.md row.

What to keep when copying OnAir code is in [NOTICE.md](NOTICE.md); the name and logo policy is in [TRADEMARKS.md](TRADEMARKS.md).

## Sign-off (Developer Certificate of Origin)

New contributions from pull requests by people other than the maintainer carry a `Signed-off-by` line on every commit. It certifies the Developer Certificate of Origin 1.1 below: that you wrote the change or have the right to submit it under the licence above. It does not transfer any rights and does not put your earlier contributions under new terms.

Sign off with `git commit -s` (it adds `Signed-off-by: Your Name <you@example.com>`, using your git name and email). To fix a missing one: `git commit --amend -s` for the last commit, or `git rebase --signoff origin/main` for the whole branch, then `git push --force-with-lease`. A GitHub Action (`.github/workflows/dco.yml`) checks pull requests from forks and outside authors; it does not run on pushes and does not look at the maintainer's own branches.

```
Developer Certificate of Origin
Version 1.1

Copyright (C) 2004, 2006 The Linux Foundation and its contributors.

Everyone is permitted to copy and distribute verbatim copies of this
license document, but changing it is not allowed.


Developer's Certificate of Origin 1.1

By making a contribution to this project, I certify that:

(a) The contribution was created in whole or in part by me and I
    have the right to submit it under the open source license
    indicated in the file; or

(b) The contribution is based upon previous work that, to the best
    of my knowledge, is covered under an appropriate open source
    license and I have the right under that license to submit that
    work with modifications, whether created in whole or in part
    by me, under the same open source license (unless I am
    permitted to submit under a different license), as indicated
    in the file; or

(c) The contribution was provided directly to me by some other
    person who certified (a), (b) or (c) and I have not modified
    it.

(d) I understand and agree that this project and the contribution
    are public and that a record of the contribution (including all
    personal information I submit with it, including my sign-off) is
    maintained indefinitely and may be redistributed consistent with
    this project or the open source license(s) involved.
```

## Making a release

1. Set the version in `rusty-air-sdr/Cargo.toml` (workspace `version`) and commit it on `main`.
2. Make and push a tag: `git tag v0.1.0 && git push origin v0.1.0`.
3. The workflow `.github/workflows/release.yml` builds Windows, Linux (x86_64 and aarch64) and macOS (Apple silicon) archives and uploads them to the GitHub release of that tag. It makes the release if it is not there.
4. To build an existing tag again, run the "Release" workflow by hand (Actions > Release > Run workflow) and type the tag. Files with the same name are replaced.
