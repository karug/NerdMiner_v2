#ifndef WIFIDIAG_H
#define WIFIDIAG_H

#include <stddef.h>

// Wifi diagnostics: logs disconnect reasons, RSSI and reconnections to Serial
// (prefix "[WIFIDIAG]") and keeps the last events in RAM for the /wifidiag route.

// Registers the wifi event handlers. Call before the wifi is started.
void wifiDiagBegin();

// Periodic RSSI/channel/BSSID log while connected. Call it often from the main loop.
void wifiDiagLoop();

// Writes the plain text report (state, counters, buffered events) into buf. Returns the length written.
size_t wifiDiagReport(char* buf, size_t size);

#endif // WIFIDIAG_H
