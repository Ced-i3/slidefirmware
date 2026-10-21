# S.L.I.D.E. experimental warning prototype

This firmware reports **experimental sensor conditions**, not a validated landslide prediction or public-safety warning. Do not expose its local HTTP server to the public internet. A fresh clone requires a unique setup key in the untracked `src/slide_local_secret.h` (copy and edit `src/slide_local_secret.h.example` before building).

## Operation

1. Build in the EIM ESP-IDF v6.1 PowerShell terminal: `cd C:\PIO\SLIDE_ESP32; idf.py build`.
2. After checking the board's serial port, flash and monitor manually: `idf.py -p COM6 flash monitor`. Nothing in the firmware build process flashes automatically.
3. Open the device IP shown on the LCD, or `http://192.168.4.1` while joined to its setup hotspot. The management key is the existing setup password shown on the LCD. Local HTTP is unencrypted.
4. In Settings, keep the MPU stationary and select **Calibrate MPU baseline**. Check progress and the result after approximately 10 seconds. The baseline supports any installation orientation. Large zero-rate offsets, including a stationary Y reading around +7 deg/s, fail calibration and require checking the module, mounting, wiring, and register setup.
5. TEST MODE starts **OFF on every boot**. Enable it only after a stable baseline. Tilt demo defaults are CAUTION 3 degrees for 10 seconds, WARNING 5 degrees for 5 seconds, and CRITICAL 10 degrees for 5 seconds. Each level has its own timer; the highest qualified level wins. A tilt event resolves only after a fresh measured tilt below 2 degrees for 30 continuous seconds. An acknowledged event remains active until it resolves. Invalid MPU samples reset pending timers and pause resolution; an MPU disconnection is a separate equipment event.
6. The soil and rain plate retain their raw ADC values. Capture observed dry and wet endpoints for each sensor; they must differ by at least 200 raw counts. Normalized wetness is then a percentage between those endpoints, automatically handling polarity. Optional ADC CAUTION events default to **disabled**, threshold 80% for 10 seconds, and resolve after 30 seconds below threshold minus 5 percentage points. These numbers are experimental, not physical water content, rainfall depth, or landslide risk.
7. The Alerts page shows a bounded, newest-first history of 12 events. History is in RAM and clears on reboot. Event timestamps and GPS last-update times use **device uptime**, not wall-clock time. A GPS fix is FRESH only within 15 seconds. Older validated coordinates are marked LAST_KNOWN with age; otherwise location is unavailable. Coordinates indicate the monitoring station.
8. Enable sound with a browser gesture if desired. The simulated notification button creates a clearly labeled, already-resolved event in history. It does not trigger the LCD or a sensor warning. Website polling is approximately every two seconds; browser background push notifications are not provided.

## API

Read-only: `GET /api/status`, `/api/readings`, `/api/sensors`, `/api/alerts`, `/api/calibration`, `/api/settings`, `/api/gps`, `/api/warning_readings`.

State-changing requests require the existing `X-SLIDE-Key` header. The browser sends URL-encoded forms to `POST /api/calibrate/mpu`, `/api/calibrate/adc`, `/api/settings/tilt`, `/api/settings/adc`, `/api/test-mode`, `/api/alerts/ack`, and `/api/alerts/test`. The custom header and same-origin policy limit cross-site form requests; the locally configured key and plain HTTP are unsuitable for an untrusted network.

## Tabletop checks after a clean build

Keep the MPU still for baseline calibration. Move it during a second calibration to confirm rejection, then calibrate again. Compare the relative tilt with the sideways-mounted starting position, and hold controlled tilts near each configured threshold long enough to see CAUTION, WARNING, and CRITICAL. Brief movements must not trigger. Hold below 2 degrees for 30 seconds to resolve. Confirm acknowledgment does not resolve an event. Disconnect the MPU and confirm the equipment event and that other sensors continue. Observe fresh GPS coordinates and then remove GPS reception to see LAST_KNOWN aging. Reboot to confirm TEST MODE is OFF and history clears. Check Wi-Fi reconnection, LCD priority pages, and web polling. These are manual hardware checks; compilation alone cannot validate them.

Gravity-vector tilt cannot detect yaw around gravity or translational ground displacement. The rain plate cannot measure rainfall accumulation or intensity. DHT11 is environmental context only.
