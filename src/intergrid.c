// intergrid.c: starting a node.

#include "intergrid/intergrid.h"

#include <string.h>

// Copy the configuration in, fill in default protection settings, and put
// every line in its starting state: relay open, no timers running, no peers
// known. memset() zeroes the whole struct first, so every field not set below
// starts at 0 / false / IG_TIE_IDLE.
void ig_init(Ig *ig, const IgConfig *config) {
  memset(ig, 0, sizeof(*ig));
  ig->config = *config;

  // A zeroed protect config means "use the defaults".
  IgProtectConfig *pc = &ig->config.protect;
  if (pc->volts_hysteresis == 0 && pc->source_ok_s == 0 &&
      pc->overcurrent_margin == 0 && pc->overcurrent_trip_s == 0 &&
      pc->lockout_s == 0 && pc->max_trips == 0) {
    pc->volts_hysteresis = IG_PROTECT_DEFAULT_VOLTS_HYSTERESIS;
    pc->source_ok_s = IG_PROTECT_DEFAULT_SOURCE_OK_S;
    pc->overcurrent_margin = IG_PROTECT_DEFAULT_OVERCURRENT_MARGIN;
    pc->overcurrent_trip_s = IG_PROTECT_DEFAULT_OVERCURRENT_TRIP_S;
    pc->lockout_s = IG_PROTECT_DEFAULT_LOCKOUT_S;
    pc->max_trips = IG_PROTECT_DEFAULT_MAX_TRIPS;
  }

  // Every line starts with its relay open and no timers running.
  for (int i = 0; i < IG_CONFIG_LINES_MAX; i += 1) {
    ig->protect[i].state = IG_LINE_STATE_OFF;
    ig->protect[i].good_since = -1.0;
    ig->protect[i].on_since = -1.0;
    ig->protect[i].over_since = -1.0;
    ig->protect[i].lockout_until = -1.0;
  }
}
