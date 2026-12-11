# rusty-air-sdr-rig

Rig, rotator and mount control without Hamlib.

Platform package `sdr`: see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md).

## What it does

- `Rig` (frequency, mode, PTT, split) has these implementations:
  - `rigctld`: a client of Hamlib's network daemon.
  - `civ`: Icom CI-V, with echo and transceive frames skipped.
  - `kenwood`: Kenwood, Elecraft and newer Yaesu text CAT. Every set is checked by reading the value back.
- `Rotator` (position, goto, stop, park) has these implementations:
  - `rotctld`: a client of Hamlib's rotator daemon.
  - `gs232`: Yaesu GS-232 over a serial port or TCP. It reads the position with `C2`; the C++ used `;` and `V`.
- `keeper::Keeper` watches the CAT link:
  - It reads the dial every 2 s.
  - When the rig stops answering, it opens the link again after 1, 2, 4 … 30 s. It does not do this while the transmitter is keyed.
  - If keying fails, it sets PTT off again.
  - If releasing PTT fails, it closes the link.
- `cal::Calibration` handles the north offset, travel limits, the shortest way round and the park position.
- `worker::RigWorker` and `worker::RotatorWorker` run the link on its own thread:
  - Commands go into a bounded queue. If the queue is full, the command is dropped and counted.
  - The UI reads a status snapshot, so it never waits.
- `spec` opens a rig or rotator from text, for example `kind=civ,device=/dev/ttyUSB0,baud=19200,addr=94`.
- `link` provides the transports: TCP, or a serial port with the `serialport` crate (MPL-2.0, without libudev; feature `serial`, default on).

PTT is in the `Rig` trait and in `Keeper::ptt`. The UI panel never keys the rig.

## C++ folders replaced

`core/src/source`: `rig_control.cpp` (RigKeeper), `rig_setup.cpp`, `hamlib_rig.cpp`, `source_hamlib.cpp`, `rotator.cpp`, `mount_driver.cpp` (the rotctld part). Hamlib's own CAT is replaced by the rigctld client and OnAir's own CI-V and Kenwood CAT.

## Tests

`cargo test -p rusty-air-sdr-rig`. All tests use loopback or in-memory fakes:

- A fake rigctld and a fake rotctld on loopback TCP.
- A GS-232 rotator over loopback TCP.
- A fake IC-7300 on a CI-V bus that echoes frames and sends transceive broadcasts.
- A fake TS-590 and a fake FT-991 that send auto-information lines.
- The keeper with a scripted clock: watching, the reconnect backoff, keying and VOX.
- The workers end to end.

## Not ported

- ASCOM Alpaca mounts and the rate loop of `mount_driver.cpp` / `mount_track.cpp`.
- FlRig.
- Finding the rig on a port by name and probe (`rigHintsForPort`, `detectRig`).
- Pairing the rig's sound card, and `CatRigIo` (the transmitter's rig I/O; it belongs with `rusty-air-sdr-tx`).
- PTT by RTS / DTR.
- Older Yaesu binary CAT (FT-817/857/897).
- The Icom IQ USB protocol (`source_icom.cpp`, `icom_r8600.cpp`).
- The rotator's JSON API (`apiStatusJson`).
