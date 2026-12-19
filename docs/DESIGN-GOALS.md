# Design Goals & Non-Goals — tinkerglass-mod-sdr

## Why This Is a Separate Mod from `tinkerglass-mod-analog`
- **Different user jobs:** `tinkerglass-mod-analog` is a fast "pick a channel and fly" tool for analog pilots. `tinkerglass-mod-sdr` is a diagnostic RF instrument for site interference scouting, bench VTX/antenna alignment, and direction finding.
- **Broader audience:** O4 and other digital pilots need a 5.8 GHz spectrum/waterfall analyzer without installing or configuring analog video demodulation.
- **Clean evolution:** Vendoring `radio_hook.bin` and `cp_hook.bin` lets `sdr` later add SDR-specific Cortex-M7/CP optimizations (such as on-CP FFT or fast in-stream retuning) without risking regressions in `analog`.

## Core Design Decisions
- **FFT over complex I/Q (`IQP_FMT_IQ8_MRC4`), not wideband `peak`:** Stepping `radio_tune()` finely while reading `f->u.h.peak` only oversamples a blurry 10 MHz passband. Computing a 256-point Hann FFT over 15.36 MSPS `IQ8_MRC4` yields 60 kHz raw bins across 8 MHz per tune, giving true sub-MHz resolution at nearly the same tune count as channel scanning.
- **10 MHz bandwidth (`IQP_F_BW(4)`) over 20 MHz (`IQP_F_BW(5)`):** Staying in 10 MHz avoids Sparrow2's `spent` reload state (where 20 MHz streams break subsequent 10 MHz streams until reload) and keeps USB traffic lower.
- **HDR dual-gain bracketing:** 8-bit I/Q has ~40–45 dB instantaneous dynamic range. Stitching a High-gain (`+10 dB`) pass and a Low-gain (`-20 dB`) pass on the same 8 MHz window recovers ~70–80 dB effective dynamic range so weak spurs remain visible next to a strong VTX.
- **Shared `sparrow2.lock` mutex:** Both `analog` and `sdr` claim USB interface 10 and load Cortex-M7 RAM firmware. A shared `flock()` lock prevents collisions and enables clean handoff.
- **`core.hub` (`tg_hub.h`) for IMU heading:** Goggles 3 already exposes a shared 100 Hz MCU quaternion stream via `TG_HUB_TOPIC_IMU`. Using `core.hub` avoids raw sensor hacks and handles cleanup automatically.

## Explicit Non-Goals
- No analog CVBS video demodulation, OSD, or DVR recording.
- No `dji_glasses` UI/recorder preload hooks.
- No persistent background daemon when the SDR app is closed.
- No dependency on `tinkerglass-mod-analog` being installed.
