# AnalogAscention's engine

The analog 5.8 GHz receiver's engine from [AnalogAscention](https://github.com/abdukir/AnalogAscention)
(GPL-3.0-or-later, `LICENSE`), its main line after release v0.1.0-beta3 at commit b686cac (2026-12-02; the files
as they go into its next release): `engine/aa_engine.{c,h}`, `engine/ardsp.{c,h}` (with `frame_v3.inc` already
spliced in, as the release ships it), `engine/aa_latdbg.{c,h}`, `engine/aa_rxlog.{c,h}` and `engine/arlink_uapi.h`
(ar_libre's driver interface, unchanged). Since v0.1.0-beta3:
- the engine can be started and stopped any number of times in one process (below);
- the picture settings have wider ranges and more of them (`aa_picture_t`: gamma in hundredths, white level, colour
  temperature, tint; sharpness up to 7), and Colour OFF gives black and white;
- the receive gap no longer wanders into the picture after a long weak signal (the sweep's two guards);
- the read period of each stream frame is taken from its stamps, so the engine reads both the radio image of
  v0.1.0-beta3 (46 cycles a read, one chain) and the next one (chain B read as it is, 48 cycles), and per-line
  diversity's chain flags when an image sends them;
- reception options and a reception log (`aa_set_diversity`, `aa_set_weak_assist`, `aa_set_fade_hold`,
  `aa_rxlog_*`): there for later, kestrel-gnd does not call them yet, and each is off until called.

Not taken: its copy of ar_libre's client library (`engine/arlink.c`). The engine runs on the client kestrel-gnd
already links (ar_libre's `libar8030_client`), which has the three calls AnalogAscention added to its copy
(`arlink_post`, `arlink_set_heartbeat`, `arlink_devfd`) from ar_libre's `analog-native` branch on. `arlink.h` here is
that library's header.

Not changed for kestrel-gnd: the files are AnalogAscention's as they are. What kestrel-gnd needs (HD and analog in
one process) is AnalogAscention's own now: each `aa_start()` starts from scratch (queue, sequence counters, threads,
counters, gain, search), `aa_stop()` closes the sample socket (without that, arlink.ko stays in use and the radio
cannot be reloaded for HD), frees the demodulator, joins each thread once and may be called again, and a start that
fails after connecting lets the radio go (see `aa_engine.h`). AnalogAscention tests it with
`engine/tests/restart_test.c` (`make apptest`).

kestrel-gnd's side is `analog/` (the receiver: the radio switch, the engine, its fields to the renderer) and
`system/gnd/analog.hpp` (the part the HUD sees).
