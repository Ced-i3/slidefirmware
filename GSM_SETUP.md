# GSM setup and controlled test

GSM is disabled unless `SLIDE_GSM_HARDWARE_TEST` is explicitly set to 1 in the ignored `src/slide_local_secret.h`. Set `SLIDE_GSM_BAUD` if the modem has a different configured UART rate. Set one or both `SLIDE_GSM_RECIPIENT_1` and `_2` to the intended authorized recipients in international form: `+` followed by 7–15 digits. Empty entries are unused. These values are compiled into the device image; never publish that image or the local header.

Verify the power and logic levels in WIRING.md. Install an activated SIM with SMS service, no pending PIN lock, appropriate network coverage and antenna. Automatic power-on of this specific carrier has not been established. With separate authorization, build and flash the enabled image; monitor at 115200 baud. Expected progression is `GSM INITIALIZING`, modem identification, then `GSM READY`; `NO SIM`, `SEARCHING NETWORK`, or `MODEM NOT FOUND` indicate checks are needed. CSQ 99 indicates unknown signal. Nothing in these expected messages constitutes a hardware test result.

For one explicitly authorized test SMS, connect to the protected setup hotspot while it is active. From a trusted local machine, send an authenticated POST to `http://192.168.4.1/api/gsm/test` with the `X-SLIDE-Key` header set to the setup password. For example, use an HTTP client that reads the key interactively rather than saving it in shell history. This local HTTP endpoint is not encrypted; use only the protected local setup network. A `queued` response means only queued. `SMS ACCEPTED` and a modem reference mean the modem accepted submission, not that the recipient received it. A timeout after Ctrl+Z is marked uncertain and is not automatically retried; verify with the recipient before deciding whether to send again.

For example, in Windows PowerShell, enter the key when prompted, after authorization to send:

```powershell
$key = Read-Host 'Setup key' -AsSecureString
$plain = [System.Net.NetworkCredential]::new('', $key).Password
Invoke-RestMethod -Method Post -Uri 'http://192.168.4.1/api/gsm/test' -Headers @{ 'X-SLIDE-Key' = $plain }
Remove-Variable plain, key
```

Experimental sensor events are generated under the existing TEST MODE and calibration rules and queued without a website connection. Only the first occurrence of each alert ID is queued; resolutions, equipment health and simulated events are not automatically sent. Queue capacity is eight, overflow is logged and counted. A minimum 60 seconds separates submission attempts. Pending jobs, duplicate history and counters are RAM-only and are lost on reset. A disconnected modem is polled with capped exponential backoff; a queued job is attempted only when ready. Automatic warning messages are experimental and must not be used as a sole safety measure.
