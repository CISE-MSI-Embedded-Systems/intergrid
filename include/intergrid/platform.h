// platform.h: what the intergrid library needs from the board it runs on.
//
// The library never touches hardware itself. Every platform (the ngspice
// simulator, the ESP32, the Raspberry Pi, the Arduino) provides these
// functions, and the library calls them when it wants something done.

#pragma once

#include <stdint.h>

// Position of one relay. Connected = closed = current can flow.
typedef enum {
  PF_RELAY_DISCONNECTED = 0,
  PF_RELAY_CONNECTED = 1,
} PfRelayState;

// The platform's own data (pins, sockets, simulator state...). Each platform
// defines what is inside; the library only ever passes a pointer around.
typedef struct Pf Pf;

// Send `len` bytes over the radio to every node in range.
void pf_radio_broadcast(Pf *pf, const uint8_t *data, uint8_t len);

// Open or close relay number `index` (the same number as the config line).
// Called often with an unchanged state; the platform must tolerate that.
void pf_set_relay(Pf *pf, uint8_t index, PfRelayState relay_state);

// Print text for a human (serial port, terminal...). Same format as printf.
void pf_printf(Pf *pf, const char *fmt, ...);
