# tinkerglass-mod-rfscope

Standalone 5.8 GHz SDR / RF Analyzer mod for DJI Goggles 3 (`zv902`, firmware `1.0.1600`) built on the [Tinkerglass](https://github.com/tinkerglass-org/tinkerglass) platform.

## Overview

`tinkerglass-mod-rfscope` turns the goggles' built-in Sparrow2 5.8 GHz radio (`5470–5969 MHz`) into a portable RF diagnostic instrument for both analog and O4/digital pilots:

- **Spectrum + Waterfall (Site Monitor):** Full-screen 1920x1080 FFT trace with peak-hold, Analog/O4/Wi-Fi channel overlays, and a scrolling time-frequency waterfall to catch bursty interference.
- **Bench / RF Alignment Mode:** Lock onto a channel (such as Race8 at 5917 MHz) to check carrier center-frequency offset, ADC overload, and compare VTX/antenna combos against a frozen reference trace.
- **IMU-Assisted Direction Finder (DF):** Fast single-frequency updates using all four Sparrow2 antennas (`IQP_FMT_IQ8X4`) combined with 100 Hz head yaw from `core.hub` (`tg_hub.h`) to paint a 360-degree RF direction heatmap.
- **Selectable Gain & HDR Bracketing:** Choose `Low`, `High`, `Auto`, or `HDR` (exposure-bracketed dual-gain sweeps stitched into ~70–80 dB effective dynamic range).

## Safety Guarantees

- **On-demand only:** Runs as a foreground app with no persistent background daemon and no `dji_glasses` preload hooks.
- **Shared radio mutex:** Acquires `<run>/radio/sparrow2.lock` (`flock`) before touching USB interface 10 so it never collides with `tinkerglass-mod-analog`.
- **O4 armed-flight gate:** Refuses to take over Sparrow2 while an O4 aircraft is armed/flying.
- **Clean stock restore:** Always restores DJI's stock O4 radio firmware on normal exit, signal, or crash.

## Documentation & Roadmap

- [`AGENTS.md`](AGENTS.md) — Entry point and rules for contributors and AI coding agents.
- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — Radio lifecycle, FFT/HDR pipeline, IMU integration, and rendering.
- [`docs/DESIGN-GOALS.md`](docs/DESIGN-GOALS.md) — Design rationale, non-goals, and architectural boundaries.
- [`docs/UX-SPEC.md`](docs/UX-SPEC.md) — Screen modes and 5-way joystick controls.
- [`docs/TESTING.md`](docs/TESTING.md) — Host unit-test strategy and on-device bench verification checklist.
- **Implementation Plan:** Tracked in this repository's [GitHub Issues](https://github.com/Riebart/tinkerglass-mod-rfscope/issues).

## Building

From a sibling `tinkerglass` checkout:

```sh
../tinkerglass/tg dev pack --dir="${PWD}"
```

## License

`AGPL-3.0-or-later` (see `LICENSE`, `NOTICE`, `THIRD-PARTY-NOTICES`, and `radio/LICENSE.OpenDJI`).
