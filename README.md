# rfscope (`tinkerglass-mod-rfscope`)

**Turn your DJI Goggles 3 into a standalone 5.8 GHz spectrum analyzer, waterfall monitor, RF bench tool, and 360° direction finder—no external receiver or laptop required.**

Built on the [Tinkerglass](https://github.com/tinkerglass-org/tinkerglass) platform for DJI Goggles 3 (`zv902`, firmware `1.0.1600`), `rfscope` taps directly into the goggles' built-in Sparrow2 5.8 GHz radio (`5470–5969 MHz`) and 100 Hz head-tracking IMU for real-time site surveys, VTX bench alignment, and interference hunting right inside the headset.

![rfscope full-band 5.8 GHz spectrum and waterfall](screenshots/main_page.png)

## Screenshots

| Full-band scan & peak hold | Analog VTX on Race8 (5917 MHz) |
|---|---|
| ![Peak-hold and band scan](screenshots/max_hold_and_scan.png) | ![Race8 analog VTX carrier](screenshots/r8_analog.png) |
| **VTX power on/off waterfall history** | **Live narrowband zoom on Race8** |
| ![Race8 analog VTX toggling on and off](screenshots/r8_analog_on_off.png) | ![Full live zoom on Race8](screenshots/r8_full_zoom.png) |

## Key Features

- **Spectrum + Waterfall (Site Monitor):** Full-screen 1920×1080 Welch FFT trace with peak-hold, Analog/O4/Wi-Fi channel overlays, cleanest-channel readout, and a scrolling time-frequency waterfall to catch bursty interference.
- **Bench / RF Alignment Mode:** Lock onto a channel (such as Race8 at 5917 MHz) to inspect carrier center-frequency offset, ADC overload, and compare VTX or antenna setups against a frozen reference trace.
- **IMU-Assisted Direction Finder (DF):** Streams all four Sparrow2 antennas (`IQP_FMT_IQ8X4`) alongside 100 Hz head yaw from `core.hub` (`tg_hub.h`) to paint a 360° polar RSSI heatmap and strongest-antenna bar graph.
- **Selectable Gain & HDR Bracketing:** Switch between `Low`, `High`, `Auto` (hardware RXDFE AGC), and `HDR` (exposure-bracketed dual-gain sweeps stitched into ~70–80 dB effective dynamic range).
- **5-Way Joystick UX:** Pan cursor (`LEFT`/`RIGHT`), zoom spans (`UP`/`DOWN` across `Full 495M`, `Common 300M`, `Focus ±40M`, and `Live ±4M`), open the quickbar (`OK`), and exit cleanly (`BACK`).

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
