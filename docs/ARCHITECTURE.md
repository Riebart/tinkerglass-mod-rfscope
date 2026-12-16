# Architecture — tinkerglass-mod-sdr

## 1. Process Model & Radio Ownership
- **On-demand foreground process:** `sdr` runs only when opened from the Tinkerglass menu (`build.bins.sdr`). No persistent background daemon.
- **Shared radio lock (`<run>/radio/sparrow2.lock`):** Exclusive `flock(LOCK_EX | LOCK_NB)` coordinated with `tinkerglass-mod-analog` so both mods never contend for USB interface 10 or Sparrow2 RAM firmware.
- **Vendored Sparrow2 firmware:** `hook/radio_hook.bin` and `hook/cp_hook.bin` are bundled in this repo so O4-only pilots do not need `tinkerglass-mod-analog` installed, and future SDR-specific hook optimizations (e.g., on-CP FFT or fast retuning) never break `analog`.
- **Guaranteed restore:** On exit or unexpected child death (`PR_SET_PDEATHSIG`), restore stock DJI O4 firmware (`radio_stock()` / `gfsk_back()`) and release `sparrow2.lock`.
- **O4 armed gate:** Refuse to take over the radio if an O4 aircraft is armed/flying.

## 2. RF Capture & FFT Pipeline
- **Bandwidth & sample rate:** `IQP_F_BW(4)` (10 MHz passband) at `RADIO_RATE = 15.36 MSPS`.
- **Spectrum / Waterfall capture:** `RADIO_FLAGS | IQP_F_FOUR | IQP_F_CP_OFFLOAD` -> `IQP_FMT_IQ8_MRC4` (4-antenna MRC on Sparrow2 CP core, 8176 int8 `[I, Q]` samples per 0.53 ms frame).
- **FFT:** 256-point windowed (Hann) radix-2 FFT -> 60 kHz raw bin width. Welch-average 8–16 frames per tune, discard roll-off edges, and stitch the central 8 MHz into 0.5–1 MHz display slices (or keep raw 60 kHz bins in ±4 MHz live zoom).
- **Sweep steps:**
  - Full tunable band (`5472–5967 MHz`, 495 MHz): ~62 tunes at 8 MHz steps.
  - Common FPV bands (`5645–5945 MHz`, 300 MHz): ~38 tunes.
  - Focused sandbox (e.g., Race8 `5917 MHz ± 40 MHz`): ~10 tunes (sub-second refresh).
  - Live single-window zoom (`±4 MHz`): 0 retunes (10–30 Hz refresh).

## 3. Gain Modes & HDR Bracketing
- **Low (`-20 dB`):** Bench VTX and antenna alignment close to the goggles without ADC saturation.
- **High (`+10 dB`):** Maximum sensitivity for weak/distant site interference.
- **Auto:** Per-tune gain selection (start at `+10 dB`, drop to `-20 dB` if `peak > 1200`).
- **HDR (Bracketed):** Runs both High (`+10 dB`) and Low (`-20 dB`) passes on the same 8 MHz tune window and stitches non-clipped bins together, expanding effective dynamic range from ~40–45 dB (8-bit I/Q) to ~70–80 dB at ~2× sweep time.

## 4. Direction Finding & IMU (`core.hub`)
- **4-antenna capture:** Use `IQP_FMT_IQ8X4` (`RADIO_FLAGS | IQP_F_FOUR`) to receive all four Sparrow2 antennas simultaneously (two front fold-out + two headband) for front-vs-rear directional ratio.
- **100 Hz IMU heading:** Connect to `core.hub` via `tg_hub.h` (`tg_hub_open("sdr", ...)`, `tg_hub_subscribe(fd, TG_HUB_TOPIC_IMU)`). Convert unit quaternion with `tg_hub_imu_ypr(&msg.u.imu, &yaw, &pitch, &roll)`.
- **Sign convention (verified in `tg_hub.h`):** `+yaw` = right, `+pitch` = up, `+roll` = right ear down. Yaw drifts without a fixed reference, so always use `wrap_deg(yaw - yaw_ref)` with a user "Zero Heading" recenter action.

## 5. Rendering (`tg_ui`)
- Direct 1920x1080 BGRA framebuffer access via `tg_ui_pixels(ui)` + `tg_ui_present(ui)`.
- Waterfall uses a ring buffer of color-mapped rows (Viridis/Inferno LUT, `-95` to `-15 dBm` default scale) blitted directly into the lower canvas.
