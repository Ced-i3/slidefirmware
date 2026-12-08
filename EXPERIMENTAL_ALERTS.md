# S.L.I.D.E. experimental alert behavior

Firmware events describe experimental sensor conditions. They are not a validated landslide prediction or public-safety warning. Monitoring and acknowledgment are handled by the authenticated hosted dashboard; the ESP32 page is limited to network setup and recovery.

## Current behavior

- TEST MODE starts **OFF on every boot** and requires a saved stable MPU baseline before it can be enabled.
- Tilt demonstration defaults are CAUTION at 3 degrees for 10 seconds, WARNING at 5 degrees for 5 seconds, and CRITICAL at 10 degrees for 5 seconds. Each level has an independent timer; the highest qualified level wins.
- A tilt event resolves only after fresh measured tilt stays below 2 degrees for 30 continuous seconds. Invalid MPU samples reset pending timers and pause resolution. MPU communication loss and unsupported sensor identity are equipment events.
- Soil and rain-plate values remain raw ADC readings until observed dry and wet endpoints are recorded for each sensor. Endpoints must differ by at least 200 counts. Normalized wetness is relative to those endpoints and accounts for sensor polarity.
- Optional soil/rain CAUTION events default to disabled. Their demonstration threshold defaults to 80% relative wetness for 10 seconds and resolve after 30 seconds below threshold minus 5 percentage points.
- Acknowledgment is stored by the hosted server and does not resolve an active device event. Simulated events are visibly labeled and do not trigger the sensor warning outputs.
- GPS never delays event creation. Event-time coordinates are included as FRESH for validated fixes no more than 15 seconds old, LAST_KNOWN with age for older validated fixes, or null when unavailable. Coordinates identify the monitoring station.

## Remote controls

The hosted dashboard can request calibration, TEST MODE, ADC endpoint capture, and threshold changes using expiring commands tied to the current boot ID. A command is complete only after the ESP32 reports success or failure. A reboot invalidates commands from the previous boot. TEST MODE always returns to OFF after restart.

## Delivery limits

The uploader runs independently from sensor acquisition and alert evaluation. It sends telemetry about every five seconds and coalesces telemetry during network outages instead of persisting an unbounded reading backlog. Event delivery uses a separate 24-entry RAM queue from the 12-item display history. Queued revisions for the same event coalesce to the newest state. The uploader retries failed event sends with capped jittered backoff and reports queue depth, overflow drops, retry count, and last accepted-upload uptime in telemetry. When full, the queue drops and counts its oldest undelivered event. Events queued at reboot are lost; the server cannot recover events the device never delivered.

## Verification on hardware

After building with the configured ESP-IDF environment and local secret header, check baseline calibration while stationary, rejection during movement, threshold timing, resolution timing, ADC calibration polarity, disabled-by-default ADC alerts, MPU disconnect events, GPS aging, and remote acknowledgment. Also verify sampling continues while TLS requests fail and that reboot turns TEST MODE off. Record observed results; build success does not establish these physical behaviors.

The rain plate does not measure rainfall depth or intensity. DHT11 data provides environmental context. Gravity-vector tilt cannot detect yaw around gravity or translational ground displacement.
