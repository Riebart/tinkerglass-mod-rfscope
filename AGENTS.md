# AGENTS.md — tinkerglass-mod-sdr

## Project Goal
Build a standalone 5.8 GHz SDR / RF Analyzer mod (`riebart_sdr`) for DJI Goggles 3 (`zv902`, firmware `1.0.1600`) on the Tinkerglass platform.

Read these before writing code:
1. `docs/DESIGN-GOALS.md` — Why this mod exists, non-goals, and key decisions.
2. `docs/ARCHITECTURE.md` — Radio lock, FFT/HDR pipeline, `core.hub` IMU, and `tg_ui_pixels()` rendering.
3. `docs/UX-SPEC.md` — The 3 modes, gain controls, and 5-way joystick UX.
4. `docs/TESTING.md` — Host test harness and on-device bench checklist.
5. **Open GitHub Issues** (`gh issue list`) — The authoritative work queue and acceptance criteria for Phases 1–4.

## Workspace Layout (Sibling Reference Repos)
- `../tinkerglass` — Platform SDK (`device/sdk/tg_hub.h`, `device/lib/ui/tg_ui.h`, `docs/mods.md`, `./tg` CLI).
- `../tinkerglass-mod-analog` (PR #20 checked out) — Reference for Sparrow2 radio loading, `view/scan.c`, `spectrum.h`, and `view/service.c`.
- `../tinkerglass-mod-doom` — Reference for `core.hub` IMU head tracking (`src/doomgeneric_tg.c`, `tg_hub_open`, `TG_HUB_TOPIC_IMU`, `tg_hub_imu_ypr`).

## Build & Host Test Commands
- Pack/build standalone mod: `../tinkerglass/tg dev pack --dir="${PWD}"`
- Host unit tests: compile C test binaries with `-DTG_HOST -O1 -Wall -Wextra -std=gnu11` (see `docs/TESTING.md`).

## Non-Negotiable Safety & Architecture Rules
1. **No `dji_glasses` preload hooks** unless explicitly required for an O4 armed-flight check. Keep `sdr` as an on-demand foreground binary.
2. **Always restore stock O4 firmware** on normal exit, `SIGTERM`/`SIGINT`, or crash (use a thin supervisor or signal/atexit cleanup calling `radio_stock()` + `gfsk_back()`).
3. **Shared Sparrow2 mutex:** Acquire an exclusive non-blocking `flock()` on `<run>/radio/sparrow2.lock` before loading `radio_hook.bin` or touching USB interface 10. Refuse cleanly if another mod (e.g., `analog`) holds it.
4. **O4 armed-flight gate:** Never reboot Sparrow2 while an O4 aircraft is armed/flying.
5. **Stay in 10 MHz bandwidth (`IQP_F_BW(4)`)** for sweeps (`IQP_FMT_IQ8_MRC4` for FFT/waterfall, `IQP_FMT_IQ8X4` for 4-antenna DF) to avoid the 20 MHz `spent` reload penalty.
6. **Direct pixel rendering:** Draw spectrum, waterfall, and polar DF directly into `uint32_t *tg_ui_pixels(ui)` (1920x1080 BGRA), using `tg_ui_text()`/`tg_ui_rect()` for HUD chrome.

## Workflow for Agents
- Pick the lowest-numbered open issue for the current phase (`gh issue list`).
- Write host unit tests for every DSP/state module before opening a PR or closing an issue.
- Keep commits scoped to a single issue and reference `Closes #<n>`.
