#include <Arduino.h>
#include <LoRa.h>
#include <stdarg.h>
#include <stdio.h>

extern "C" {
#include "intergrid/platform.h"
}

#define PF_RELAYS_LEN 4

// inAir9 (SX1276) wiring and settings tested on the bench.
#define PF_RADIO_CS_PIN 10
#define PF_RADIO_RESET_PIN 9
#define PF_RADIO_DIO0_PIN 8
#define PF_RADIO_FREQUENCY 915E6
#define PF_RADIO_TX_DBM 2

struct Pf {
  uint8_t relay_pins[PF_RELAYS_LEN];
  PfRelayState relays[PF_RELAYS_LEN];
  bool radio_ok;
};

static Pf pf = {
    .relay_pins = {2, 3, 4, 5},
    .relays = {PF_RELAY_DISCONNECTED, PF_RELAY_DISCONNECTED,
               PF_RELAY_DISCONNECTED, PF_RELAY_DISCONNECTED},
    .radio_ok = false,
};

// ---------------------------------------------------------------------------
// include/intergrid/platform.h
// ---------------------------------------------------------------------------

void pf_printf(Pf *pf, const char *fmt, ...) {
  (void)pf;

  char buf[128];

  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  Serial.print(buf);
}

void pf_set_relay(Pf *pf, uint8_t index, PfRelayState relay_state) {
  if (index >= PF_RELAYS_LEN)
    return;

  digitalWrite(pf->relay_pins[index],
               relay_state == PF_RELAY_CONNECTED ? HIGH : LOW);
  pf->relays[index] = relay_state;
}

// Non-blocking: the packet is dropped if the previous one is still on air.
void pf_radio_broadcast(Pf *pf, const uint8_t *data, uint8_t len) {
  pf_printf(pf, "[radio] %u bytes:", len);
  for (uint8_t i = 0; i < len; i++)
    pf_printf(pf, " %02X", data[i]);

  if (!pf->radio_ok) {
    pf_printf(pf, " (no radio)\n");
    return;
  }
  if (!LoRa.beginPacket()) {
    pf_printf(pf, " (busy, dropped)\n");
    return;
  }
  LoRa.write(data, len);
  LoRa.endPacket(true);
  pf_printf(pf, " sent\n");
}

static bool radio_init(void) {
  LoRa.setPins(PF_RADIO_CS_PIN, PF_RADIO_RESET_PIN, PF_RADIO_DIO0_PIN);
  // 1 MHz: the 5 V -> 3.3 V resistor dividers round the SPI edges.
  LoRa.setSPIFrequency(1000000);
  if (!LoRa.begin(PF_RADIO_FREQUENCY))
    return false;
  // The inAir9 antenna is wired to RFO, not PA_BOOST.
  LoRa.setTxPower(PF_RADIO_TX_DBM, PA_OUTPUT_RFO_PIN);
  return true;
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

static void test_set_relay(void) {
  static PfRelayState state = PF_RELAY_DISCONNECTED;
  state = (state == PF_RELAY_CONNECTED) ? PF_RELAY_DISCONNECTED
                                        : PF_RELAY_CONNECTED;

  for (uint8_t i = 0; i < PF_RELAYS_LEN; i++) {
    pf_set_relay(&pf, i, state);

    int pin_level = digitalRead(pf.relay_pins[i]);
    int expected = (state == PF_RELAY_CONNECTED) ? HIGH : LOW;

    pf_printf(&pf, "[relay] %u -> %s (pin %u = %d) %s\n", i,
              state == PF_RELAY_CONNECTED ? "CONNECTED" : "DISCONNECTED",
              pf.relay_pins[i], pin_level,
              pin_level == expected ? "OK" : "FAIL");
  }

  // Out-of-range index must be a no-op.
  pf_set_relay(&pf, PF_RELAYS_LEN, PF_RELAY_CONNECTED);
}

static void test_radio_broadcast(void) {
  static uint8_t counter = 0;
  const uint8_t packet[] = {0x01, 0x02, 0xAB, counter++};
  pf_radio_broadcast(&pf, packet, sizeof(packet));
}

void setup() {
  Serial.begin(9600);

  for (uint8_t i = 0; i < PF_RELAYS_LEN; i++)
    pinMode(pf.relay_pins[i], OUTPUT);

  pf.radio_ok = radio_init();
  pf_printf(&pf, "[radio] init %s\n", pf.radio_ok ? "OK" : "FAIL");

  pf_printf(&pf, "Hello from pf_printf (%d, %s)\n", 42, "ok");
}

void loop() {
  pf_printf(&pf, "--- t=%lus ---\n", millis() / 1000);
  test_set_relay();
  test_radio_broadcast();

  delay(1000);
}
