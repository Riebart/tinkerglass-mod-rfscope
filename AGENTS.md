# AGENTS.md — tinkerglass-mod-sdr

## Project Goal
Build a standalone 5.8 GHz SDR / RF Analyzer mod for DJI Goggles 3 (`zv902`, firmware `1.0.1600`) on the Tinkerglass platform.
Read `docs/ARCHITECTURE.md` and `docs/UX-SPEC.md` before writing code.

## Workspace Layout (Sibling Reference Repos)
- `../tinkerglass` — Platform SDK (`device/sdk/tg_hub.h`, `device/lib/ui/tg_ui.h`, `docs/mods.md`, `./tg` CLI).
- `../tinkerglass-mod-analog` (PR #20 checked out) — Reference for Sparrow2 radio loading, `view/scan.c`, `spectrum.h`, and `view/service.c`.
- `../tinkerglass-mod-doom` — Reference for `core.hub` IMU head tracking (`src/doomgeneric_tg.c`, `tg_hub_open`, `TG_HUB_TOPIC_IMU`, `tg_hub_imu_ypr`).

## Build & Host Test Commands
Run from `../tinkerglass` or with `--dir=../tinkerglass-mod-sdr`:
- Pack/build standalone mod: `../tinkerglass/tg dev pack --dir="${PWD}"`
- Host unit tests: compile C test binaries with `-DTG_HOST -O1 -Wall -Wextra -std=gnu11` (see `../tinkerglass-mod-analog/test/spectrum.test.ts` for the exact pattern).

## Non-Negotiable Safety & Architecture Rules
1. **No `dji_glasses` preload hooks** unless explicitly required for an O4 armed-flight check. Keep `sdr` as an on-demand foreground binary.
2. **Always restore stock O4 firmware** on normal exit, `SIGTERM`/`SIGINT`, or crash (use a thin supervisor or signal/atexit cleanup calling `radio_stock()` + `gfsk_back()`).
3. **Shared Sparrow2 mutex:** Acquire an exclusive non-blocking `flock()` on `<run>/radio/sparrow2.lock` before loading `radio_hook.bin` or touching USB interface 10. Refuse cleanly if another mod (e.g., `analog`) holds it.
4. **O4 armed-flight gate:** Never reboot Sparrow2 while an O4 aircraft is armed/flying.
5. **Stay in 10 MHz bandwidth (`IQP_F_BW(4)`)** for sweeps (`IQP_FMT_IQ8_MRC4` for FFT/waterfall, `IQP_FMT_IQ8X4` for 4-antenna DF) to avoid the 20 MHz `spent` reload penalty.
6. **Direct pixel rendering:** Draw spectrum, waterfall, and polar DF directly into `uint32_t *tg_ui_pixels(ui)` (1920x1080 BGRA), using `tg_ui_text()`/`tg_ui_rect()` for HUD chrome.

## Implementation Order
- **Phase 1:** `src/lock.c` (`sparrow2.lock` + O4 safety check), `src/fft.c` (256-pt radix-2 Hann FFT, Welch averaging), `src/hdr.c` (Low/High/Auto/HDR bracketing), and host unit tests with synthetic I/Q frames.
- **Phase 2:** `src/ui.c` + `src/waterfall.c` (1920x1080 BGRA spectrum + scrolling waterfall + channel overlays + 5-way joystick quick-bar).
- **Phase 3:** `src/bench.c` (channel-centered lock e.g. R8 5917 MHz, carrier offset readout, ADC clip warning, Freeze Reference overlay).
- **Phase 4:** `src/df.c` + `src/imu.c` (`IQP_FMT_IQ8X4` 4-antenna DF + `tg_hub.h` 100 Hz IMU yaw -> 360° polar/compass heatmap + Zero Heading recenter).
