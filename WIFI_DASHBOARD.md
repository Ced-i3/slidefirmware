# S.L.I.D.E. network setup and hosted dashboard

The hosted website at `https://slide.akios.site` is the monitoring dashboard. The ESP32 HTTP server runs only while the protected setup hotspot is active and serves network provisioning and recovery controls.

## Configure secrets before building

Copy `src/slide_local_secret.h.example` to the ignored `src/slide_local_secret.h`. Set a unique 8–16 character `SLIDE_SETUP_PASSWORD`, the configured `SLIDE_DEVICE_ID`, and a unique `SLIDE_DEVICE_TOKEN` of at least 32 characters. The server's `SLIDE_DEVICE_ID` and `SLIDE_DEVICE_TOKEN` environment values must match. Never commit the local header or share the token in logs or screenshots.

The device API base is currently restricted in firmware to `https://slide.akios.site/api/v1`. TLS hostname and certificate verification use the ESP-IDF certificate bundle. The device obtains network time with SNTP before making TLS requests; it will not disable certificate checks if time synchronization or HTTPS fails.

## First setup

1. Power on the ESP32 and read the protected `SLIDE-SETUP-XXXX` network name and setup key from the LCD.
2. Join that 2.4 GHz setup network and open `http://192.168.4.1`.
3. Enter the setup key, choose or type the router SSID, enter its Wi-Fi password, and submit the API endpoint.
4. The ESP32 connects to Wi-Fi and sends an authenticated HTTPS verification request. It saves the new SSID, password, and endpoint to NVS only after that request succeeds.
5. After a short handoff period, the setup hotspot and local HTTP page close. Rejoin the router Wi-Fi and open `https://slide.akios.site` to monitor the station.

The setup page reports Wi-Fi connection and server verification separately. A successful Wi-Fi connection alone does not close the hotspot. An old configuration without an endpoint opens setup mode so the server URL can be provisioned while the old saved credentials remain available.

## Recovery

- An incorrect Wi-Fi password or unavailable server leaves the setup hotspot available. Correct the fields and retry; a rejected candidate configuration does not replace the last saved configuration.
- On a configured boot, the ESP32 starts in station mode with the hotspot normally off. After repeated station or server-verification failures it enables the protected hotspot and setup page. It retains saved credentials and continues retrying with a delay.
- The hosted dashboard reports stale readings after 15 seconds and an offline device after 60 seconds without contact. Those labels are based on server receive time.
- The setup page exposes only connection state and nearby Wi-Fi scan results. It never returns the router password, device token, or setup key.

## Delivery and control behavior

The firmware reads sensors and evaluates experimental rules in their existing FreeRTOS tasks. A separate worker sends telemetry about every five seconds, polls authenticated maintenance commands, and uploads event revisions. TLS, server, and API failures do not block sensor acquisition.

Sensor readings are not written to a local upload queue. During an outage the website shows its last stored values as stale/offline; current telemetry resumes when the connection returns. Event delivery has a separate 24-entry RAM queue from the 12-item display history. Queued revisions for the same event coalesce to the newest state. Retries use capped jittered backoff. On overflow the oldest undelivered event is dropped and counted in telemetry; queued events are lost after reboot. TEST MODE remains off on each reboot. These alerts are experimental and do not predict landslides.

The authenticated hosted dashboard can request baseline calibration, TEST MODE changes, ADC endpoint capture, and threshold updates. Commands target the current boot session and expire after 120 seconds. A queued or delivered command is not shown as complete until the device reports its result. Do not use the setup portal for sensor monitoring or alert management.

## Build and physical verification

Use the project's configured ESP-IDF PowerShell environment and local secret header:

```powershell
idf.py build
```

Check the board port and partition fit before flashing. This source change has not been flashed or validated on hardware. Validate first boot, rejected Wi-Fi credentials, rejected HTTPS checks, hotspot shutdown, reboot reconnect, router/server loss and recovery, continued sensor sampling during TLS retries, GPS freshness, and event delivery. Record build size, heap, stack margins, and observed behavior; source inspection alone is not physical verification.

Local setup HTTP is unencrypted and must remain on the protected setup network. Router passwords stored in NVS are not encrypted by this firmware. Do not expose the ESP32 HTTP port to the internet.
