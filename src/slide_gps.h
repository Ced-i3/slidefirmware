#pragma once

// Starts the independent UART2/NMEA diagnostic task. GPS data is intentionally
// kept out of the dashboard until reception is checked on real hardware.
void slide_gps_start(void);
