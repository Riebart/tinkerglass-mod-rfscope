# Testing Strategy — tinkerglass-mod-sdr

## Host Unit Tests (No Hardware Required)
All DSP, gain/HDR stitching, lock, and DF math modules must be testable on a Linux host with `-DTG_HOST`:

```sh
cc -DTG_HOST -O1 -Wall -Wextra -std=gnu11 -Isrc -Iradio -o /tmp/sdr_test test/<test>.c src/<module>.c -lm -lpthread
/tmp/sdr_test
```

### Required Host Test Coverage
- **FFT (`src/fft.c`):** Feed synthetic complex int8 I/Q sinusoids at known baseband offsets (e.g., `+2.0 MHz`, `-3.5 MHz`) and verify peak bin index, Hann window scalloping loss, Welch averaging variance reduction, and dBm scaling.
- **HDR Bracketing (`src/hdr.c`):** Feed synthetic clipped High-gain (`peak > 1200`) + unclipped Low-gain (`-20 dB`) windows containing both a strong `-20 dBm` carrier and a weak `-85 dBm` spur; verify both appear accurately with no seam jump.
- **Radio Lock (`src/lock.c`):** Verify `flock()` exclusion across two processes, stale lock recovery, and refusal when O4 armed flag is present.
- **IMU / DF (`src/imu.c`, `src/df.c`):** Verify `wrap_deg(yaw - yaw_ref)` across `±180°` wrap-around, Zero Heading recenter, and 4-antenna directional ratio calculation.

## On-Device Bench Verification Checklist (Goggles 3, `zv902` `1.0.1600`)
Two hardware behaviors cannot be verified on host and are tracked in the Hardware Verification issue:
1. **Antenna index mapping (`0..3`):** Confirm which `IQP_FMT_IQ8X4` indices correspond to the two front fold-out antennas vs. the two headband antennas using a known directional 5.8 GHz source.
2. **Retune latency & HDR seam calibration:** Measure real-world ms/tune under `IQP_FMT_IQ8_MRC4` and verify the dB continuity between High (`+10 dB`) and Low (`-20 dB`) stitched bins on a bench VTX.
