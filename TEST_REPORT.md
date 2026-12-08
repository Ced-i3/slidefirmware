# Verification record

## Build and resource use

- Baseline (provided verified checkpoint): application binary 1,135,680 bytes, application partition free 400,320 bytes, static IRAM 92,895 bytes, static DRAM 47,523 bytes.
- Integrated default-disabled build with local configuration: binary 1,136,336 bytes, partition free 399,664 bytes, static IRAM 92,895 bytes, static DRAM 47,587 bytes. The local binary contains private configuration and is not a distributable artifact.
- Separate clean source export with synthetic local configuration and GSM enabled: ESP-IDF 6.1 build passed; binary 1,141,136 bytes, partition free 394,864 bytes, static IRAM 92,895 bytes, static DRAM 47,595 bytes. This build uses the installed toolchain and component cache. The export was inside the workspace and Git metadata from its parent was visible to the build; it verifies the source and dependency build path, not a network clone or independently provisioned computer. Static figures exclude runtime allocations, task stacks and heap.
- A fresh GitHub clone of commit `41559b6cde10c9bddf7c7c0253ce5a8045fd8782` also built successfully with synthetic configuration and GSM disabled: app binary 1,136,368 bytes, partition free 399,632 bytes, static IRAM 92,895 bytes, static DRAM 47,587 bytes. Its host mock test also passed. This used the same machine, ESP-IDF installation and component cache; it is not a test on a teammate's computer.
- ESP-IDF emitted Kconfig and component include-directory warnings. Build success is not physical validation.

## Host mocks

`test/gsm_mock_test.c` includes the real GSM implementation with mocked UART, timer, FreeRTOS queue and task interfaces. With a host C compiler:

```sh
gcc -std=c11 -Wall -Wextra -Itest test/gsm_mock_test.c -o gsm_mock_test
./gsm_mock_test
```

The mock test passed for AT OK and error responses, timeout, registration URC, home/roaming and searching/denied registration, missing modem, SIM not ready, ready modem, CMGS prompt, Ctrl+Z, message reference with final OK, CMS error, missing reference/final response, pre-prompt failure, duplicate event suppression, and queue overflow. It does not emulate FreeRTOS scheduling, electrical behavior, radio conditions or an actual cellular network.

## Not verified

No ESP32 was flashed and no real SMS was sent. Physical sensors, LCD, GPS, Wi-Fi provisioning/reconnect, TLS server communication, remote commands, independent concurrent task behavior, network loss and recovery, modem disconnection/recovery, SMS recipient delivery, long-running rate limits, heap and stack headroom all require hardware/integration testing. Carrier board UART levels and automatic power-on remain unknown. The firmware is experimental and hardware-unverified.
