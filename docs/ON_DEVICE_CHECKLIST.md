# On-Device Hardware Verification Checklist (DJI Goggles 3)

Run through this checklist on your DJI Goggles 3 after building with `./tg dev pack`. Use a disarmed bench setup. Do not start RF Analyzer while an aircraft is armed or flying.

## 1. Safety & Radio Lock
- [ ] **Armed-flight gate (host tests only for now):** Simulate armed, missing, stale, and invalid state. Verify startup refuses takeover without stopping the stock service or resetting Sparrow2. Do not test by launching the analyzer against an armed aircraft. Keep that test blocked until an authoritative state producer and an interlock covering the service-stop and reset boundaries are verified.
- [ ] **Mutual exclusion:** In a disarmed bench setup, launch the analog mod, then attempt to launch RF Analyzer. Confirm it exits cleanly (`rc = 2`) due to `<run>/radio/sparrow2.lock`.
- [ ] **Clean O4 restore:** Exit RF Analyzer normally (`BACK`) and verify the stock DJI O4 video link reconnects.
- [ ] **Worker crash recovery:** In a disarmed bench setup, terminate the analyzer worker and verify that the supervisor restores stock O4. This does not validate recovery after supervisor death; test that case separately after a surviving recovery owner is implemented.

## 2. RF & HDR Calibration
- [ ] **Noise floor & HDR seam:** Sweep `Full (495M)` in `Auto` and `HDR` modes; verify no step discontinuity around `-52..-46 dBm` and record actual retune latency per 8 MHz step.
- [ ] **Bench alignment (Race8):** Power a 25 mW VTX on Race8 (`5917 MHz`) with an attenuator; verify `Bench` mode reports `R8` and carrier offset within `±0.1 MHz`.
- [ ] **Overload warning:** Remove attenuation close to goggles; verify `OVERLOAD` triggers cleanly when ADC clips.
- [ ] **Reference delta:** Freeze Reference trace, swap VTX antenna, and verify `Ref Δ` tracks the power change.

## 3. Antenna Mapping & IMU Direction Finding
- [ ] **Antenna indices 0–3:** Shield/touch each physical Goggles 3 antenna one at a time while cycling `Ant 0..3` in DF mode and record the physical mapping in `docs/`.
- [ ] **IMU heading & polar rose:** Press `Zero Heading`, rotate 360° smoothly toward a weak VTX, and confirm the 360° polar RSSI rose peak bearing points back to the VTX.
