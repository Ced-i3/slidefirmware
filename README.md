# S.L.I.D.E. firmware

Experimental ESP32 monitoring firmware using ESP-IDF 6.1 and FreeRTOS. Sensors, GPS and LCD run in separate tasks; Wi-Fi provisioning and the HTTPS uploader use their own networking tasks. The experimental alert engine sends snapshots independently to the HTTPS delivery queue and the GSM SMS queue. GSM is disabled by default. This is a prototype, not a validated safety warning system.

The device reads soil and rain ADCs, DHT11, MPU-6500 and NEO-6M, displays local status, and supports the `SLIDE-SETUP-XXXX` Wi-Fi setup hotspot, stored credentials, reconnection, TLS telemetry and supported server commands. Existing TEST MODE and calibration govern experimental sensor alerts. Alert and SMS queues are RAM-only.

Start with [BUILDING.md](BUILDING.md), [WIRING.md](WIRING.md), [FLASHING_GUIDE.md](FLASHING_GUIDE.md), and [GSM_SETUP.md](GSM_SETUP.md). See [WIFI_DASHBOARD.md](WIFI_DASHBOARD.md), [EXPERIMENTAL_ALERTS.md](EXPERIMENTAL_ALERTS.md), [TROUBLESHOOTING.md](TROUBLESHOOTING.md), and [TEST_REPORT.md](TEST_REPORT.md). Credentials and recipient numbers belong only in the ignored local header and must not be committed. Firmware compiled with them also contains private data.
