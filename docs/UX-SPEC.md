# UX Specification — tinkerglass-mod-sdr

## Primary Modes
1. **Spectrum + Waterfall (Default — Site Monitor)**
   - Top half: Live FFT trace, peak-hold line, and selectable overlays (Analog FPV bands, O4 channels, 5 GHz Wi-Fi).
   - Bottom half: Scrolling time-frequency waterfall for catching bursty interference.
2. **Bench / RF Alignment Mode (VTX & Antenna Check)**
   - Locks onto a chosen channel (e.g., Race8 5917 MHz) or narrow span.
   - Displays measured carrier center frequency, offset from nominal channel (MHz), peak level, and ADC overload/clip warning.
   - **Freeze Reference:** Saves the current trace as a static overlay to compare antennas or VTXs directly.
3. **Direction Finder / Foxhunt Mode**
   - Locks onto a single frequency/bin at 10–30 Hz update rate.
   - Large signal-strength bar + 4-antenna front/rear directional indicator.
   - 360° polar / compass-strip RF heatmap driven by `core.hub` IMU yaw, with one-press **Zero Heading** recenter.

## 5-Way Joystick Controls
- `LEFT / RIGHT`: Move frequency cursor or pan center frequency when zoomed.
- `UP / DOWN`: Step span/zoom (`Full` -> `Common` -> `±40 MHz` -> `±4 MHz` live zoom).
- `OK`: Open/close compact bottom quick-bar (Mode, Gain: `Auto / Low / High / HDR`, Freeze Reference, Zero Heading, Overlays, Antenna).
- `BACK`: Close quick-bar, reset zoom, or exit SDR and restore stock radio.
