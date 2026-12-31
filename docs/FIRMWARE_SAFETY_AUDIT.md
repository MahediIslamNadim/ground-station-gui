# ESP8266 Flight Controller Firmware Safety Audit (`esp8266_mpu6050.ino`)

This audit documents critical flight-safety, memory-safety, and telemetry bugs identified in `esp8266_mpu6050.ino` alongside verified C++17 ASan+UBSan regression tests in `tests/test_firmware_safety.cpp`.

## Critical Flight-Safety & Telemetry Findings

1. **RC Failsafe Overwrite & Division-by-Zero (`rcUpdate`)**
   - When `millis() - rc.last_update > RC_TIMEOUT_MS`, `rc.channels` is set to `eeprom_data.failsafe_values` (throttle `1000`), but execution falls through to the raw-channel mapping loop, immediately overwriting `rc.channels` with the stale pre-loss `rc.raw` throttle.
   - `rcUpdate()` also divides by `(max_val - min_val)` without checking `max_val <= min_val`.
   - **Fix:** Return early with failsafe values whenever `!rc.valid`, and guard `max_val <= min_val`.

2. **Full-Throttle Runaway in `motorMix()` (`throttle_expo`)**
   - `motorMix()` computes `t * t * t * throttle_expo` directly on raw PWM (`1000..2000`) instead of a normalized `[0, 1]` throttle, producing ~`3e8` which clamps to `MOTOR_MAXPWM` (`2000`) whenever `throttle_expo > 0` (default `0.3f`).
   - **Fix:** Normalize `tn = (t - 1000.0f) / 1000.0f` before applying cubic expo, then rescale to `1000..2000`.

3. **Stack Buffer Overflow in `sendServoOutput()` & Truncated `sendSysStatus()`**
   - `sendServoOutput()` declares `uint8_t buf[16]` and writes 17 bytes (`buf[0]` + 8 × 2B = 17B), overflowing 1 byte past the stack buffer and sending 16 bytes (dropped by the GUI decoder, which requires 17 bytes).
   - `sendSysStatus()` writes `buf[18]` (19th byte) but transmits only 18 bytes (dropped by the GUI decoder, which requires 19 bytes).
   - **Fix:** Use `uint8_t buf[17]` / length `17` in `sendServoOutput()` and length `19` (with `buf[5] = armed`, `buf[18] = failsafe`) in `sendSysStatus()`.

4. **BMP280 Temperature Scaling Bug (`bmp280Read`)**
   - Divides `bmp280_t_fine / 256.0f` (~500 °C at room temperature) instead of `(float)bmp280_compensate_T(adc_T) / 100.0f` (~25 °C) and does not guard `bmp_pressure <= 0.0f` before `pow()`.

5. **Madgwick Zero-Magnetometer `NaN` & `invSqrt` Strict-Aliasing UB**
   - `madgwickUpdate()` calls `invSqrt(0.0f)` if `mag` is `(0, 0, 0)`, poisoning the attitude quaternion with `NaN`.
   - `invSqrt()` uses `*(long *)&y` (strict-aliasing UB); replace with `x > 0.0f ? 1.0f / sqrtf(x) : 0.0f` and guard zero-norm vectors.

6. **Serial Command Parser Bugs & Web UI XSS (`handleSerialCommand`, `handleCmd`, `WEB_PAGE`)**
   - `SET_PID` checks `sscanf(...) == 3` instead of `== 4` (always fails) and uses unbounded `%s` into `char target[32]` (should be `%31s`).
   - `upper[128]` has no length cap against long HTTP `?c=` strings, and `MOTOR`/`SET_PID`/`LOG`/`BETA` read past NUL on bare commands.
   - `WEB_PAGE` `addLog()` uses `innerHTML += t + '<br>'` (DOM XSS); use `document.createTextNode(t)`.
