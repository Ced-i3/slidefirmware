# Troubleshooting

- **Missing local header / build error:** Copy the example to the ignored local filename, replace placeholders and remove `#error`; never send the resulting file to GitHub.
- **Component download fails:** Activate ESP-IDF 6.1 and check access to the Espressif component registry. The lock file pins the cJSON dependency.
- **Image too large:** Run `idf.py size` and compare with the configured partition and physical flash. Do not bypass the partition check.
- **No serial port or flash connection:** Check the USB data cable, driver, port ownership and board boot mode. Do not erase NVS as a routine fix.
- **Setup / server failure:** Check setup key, selected Wi-Fi credentials, internet and DNS, time synchronization, certificate validation and authorized server device credentials. The configured API base is restricted as described in BUILDING.md.
- **MODEM NOT FOUND:** Verify common ground, TX/RX direction, carrier power and startup, logic levels, and baud rate. PEN/NET/PWK are not driven.
- **NO SIM / SEARCHING NETWORK:** Check SIM readiness, PIN, service, antenna, coverage and operator support. No physical behavior is assumed.
- **SMS FAILED / uncertain:** Check modem logs and network/SIM state. An uncertain result after submission must be checked with the recipient before any manual retry. Queue overflow is reported in diagnostics.
