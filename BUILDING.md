# Building S.L.I.D.E.

Install Git and Espressif ESP-IDF 6.1 with the ESP32 target and its Python, CMake, Ninja and Xtensa tools. Open an activated ESP-IDF terminal. Check `idf.py --version`. Use a checkout path supported by ESP-IDF on your operating system (on Windows, prefer a short path without spaces).

```sh
git clone --branch feature/a7670c-gsm-integration https://github.com/Ced-i3/slidefirmware.git
cd slidefirmware
```

Copy `src/slide_local_secret.h.example` to `src/slide_local_secret.h`, replace the placeholders with a unique 8–16 character setup password, an authorized device ID and device token (32–128 URL-safe characters), and remove the `#error` line. Obtain the device ID and token from the service administrator; do not guess or publish them. The file is ignored by Git, but its values are compiled into the binary. Protect both the header and firmware binaries.

Leave `SLIDE_GSM_HARDWARE_TEST` at 0 for ordinary initial builds. See GSM_SETUP.md before enabling it. The Wi-Fi setup page accepts the existing trusted API base `https://slide.akios.site/api/v1`; the server operator must provision matching device credentials. The firmware currently restricts this endpoint in `slide_network.c` and validates the TLS certificate; changing services requires an intentional source change and server compatibility work.

```sh
idf.py build
idf.py size
```

The checked-in `sdkconfig` selects target `esp32` and a 2 MB flash layout with a 1500 KB factory application partition. Verify the actual flash capacity before programming. For a separate build directory use `idf.py -B <build-directory> build`; use the same `-B` in subsequent commands. PlatformIO is an alternative project entry point, but its platform must be configured to supply compatible ESP-IDF 6.1; the verified build uses native ESP-IDF.

See FLASHING_GUIDE.md for port selection and programming. Do not run `idf.py set-target` on this configured checkout without saving and restoring the project settings: it regenerates `sdkconfig` and can change the partition layout. See TEST_REPORT.md for actual verification.
