# On-Device Hardware Verification Checklist (DJI Goggles 3)

Run through this checklist on your DJI Goggles 3 after building `riebart_sdr.tgmod` with `./tg dev pack`:

## 1. Safety & Radio Lock
- [ ] **Armed-flight gate:** Arm an O4 air unit and launch `SDR Analyzer` from Tinkerglass menu -> confirm it refuses to start (`rc = 3`) without touching the live O4 link.
- [ ] **Mutual exclusion:** Launch `analog` mod, then attempt to launch `SDR Analyzer` -> confirm it exits cleanly (`rc = 2`) due to `<run>/radio/sparrow2.lock`.
- [ ] **Clean O4 restore:** Exit `SDR Analyzer` normally (`BACK`) and verify stock DJI O4 video link reconnects automatically.
- [ ] **Crash recovery:** `kill -9` the `sdr` worker PID over ADB -> confirm supervisor catches the crash and restores stock O4 firmware.

## 2. RF & HDR Calibration
- [ ] **Noise floor & HDR seam:** Sweep `Full (495M)` in `Auto` and `HDR` modes; verify no step discontinuity around `-52..-46 dBm` and record actual retune latency per 8 MHz step.
- [ ] **Bench alignment (Race8):** Power a 25 mW VTX on Race8 (`5917 MHz`) with an attenuator; verify `Bench` mode reports `R8` and carrier offset within `±0.1 MHz`.
- [ ] **Overload warning:** Remove attenuation close to goggles; verify `OVERLOAD` triggers cleanly when ADC clips.
- [ ] **Reference delta:** Freeze Reference trace, swap VTX antenna, and verify `Ref Δ` tracks the power change.

## 3. Antenna Mapping & IMU Direction Finding
- [ ] **Antenna indices 0–3:** Shield/touch each physical Goggles 3 antenna one at a time while cycling `Ant 0..3` in DF mode and record the physical mapping in `docs/`.
- [ ] **IMU heading & polar rose:** Press `Zero Heading`, rotate 360° smoothly toward a weak VTX, and confirm the 360° polar RSSI rose peak bearing points back to the VTX.
