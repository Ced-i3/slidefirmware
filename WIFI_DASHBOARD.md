# S.L.I.D.E. local dashboard

The firmware serves a local dashboard from the ESP32. It does not need internet access or a phone app. It uses only ESP-IDF components; there is no additional dependency.

## First-time setup

1. Before building a fresh clone, copy `src/slide_local_secret.h.example` to `src/slide_local_secret.h`, remove its `#error` line, and replace the example with a unique 8–16 character WPA2 key. The local header is ignored by Git. Build and flash from the working EIM ESP-IDF PowerShell terminal (see commands below).
2. On the LCD, find `SETUP NETWORK` and `SETUP PASSWORD`. The locally configured setup password is also the management key for Wi-Fi changes. The pages rotate; allow a few seconds.
3. Join the protected `SLIDE-SETUP-XXXX` Wi-Fi network on a phone or laptop using that password.
4. Open `http://192.168.4.1` in a browser. Select **Wi-Fi settings**, enter the setup password, scan, select a **2.4 GHz** network, enter its password, and select **Connect to network**.
5. Watch the connection message. Credentials are stored only after the ESP32 obtains an IP address. The LCD and Serial Monitor show the local dashboard IP. Rejoin your home network and open `http://<device-ip>/`.

After a successful connection the setup hotspot closes after approximately 20 seconds. The dashboard works without internet access when your phone or computer is on the same local network. mDNS is not enabled; use the displayed IP address.

## Repeatable checks

- **Reboot:** Power cycle the device. It should reconnect using credentials saved in NVS and show its current IP on the LCD and Serial Monitor.
- **Change Wi-Fi:** Open the dashboard's Wi-Fi settings on the current local network. Enter the setup password, enable the setup hotspot if needed, then select and connect to a different network. If that network fails, the previous credentials remain saved.
- **Incorrect password:** Enter an incorrect router password and wait for the connection status to report failure. The protected setup hotspot remains available so you can retry.
- **Router loss:** Turn off the router temporarily. The ESP32 should retry with backoff, then make the protected setup hotspot available while retaining credentials. Sensor tasks and Serial diagnostics should keep running. Restore the router and allow a reconnect.
- **Dashboard:** Check `/api/status`, `/api/readings`, `/api/sensors`, and `/api/alerts` from a browser on the same local network. Freshness labels should become stale if updates stop. No API returns a Wi-Fi password or setup key.
- **Scan:** In Wi-Fi settings, use **Scan networks**. The list should include nearby 2.4 GHz SSIDs. A hidden SSID can be entered manually.

## Commands

Run in the activated EIM ESP-IDF PowerShell terminal from `C:\PIO\SLIDE_ESP32`:

```powershell
idf.py build
idf.py -p COM6 flash monitor
```

Verify COM6 is the ESP32 port before flashing. Exit the monitor with `Ctrl+]`. The project target is `esp32`.

## Security and limits

- The setup hotspot uses WPA2 and the password configured in the local, untracked header. Use a unique key for each device; anyone who knows it can join the hotspot when it is active.
- Management requests require that same password in an HTTP header. Local HTTP is **not encrypted**, so use only trusted local networks and do not expose port 80 to the internet. Router credentials stored in NVS are not encrypted by this firmware.
- Anyone with the setup password can change the saved network. Factory erasure of NVS removes saved router credentials but does not change the locally compiled setup password.
- Experimental sensor thresholds and calibration are documented in `EXPERIMENTAL_ALERTS.md`; this is not a validated landslide warning system.
- Hardware behavior, router compatibility, and reconnection timing require a board test.
