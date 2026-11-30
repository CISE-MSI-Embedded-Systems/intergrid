// protect.c: deciding what every relay does.
//
// ig_on_protect() runs after every sample and after every radio message. It
// works in five steps:
//   1. sources: which of our sources can be trusted, and how many amps we have
//   2. demand:  which of our loads we could not feed on our own
//   3. receive: what a neighbor offers us over a tie line, if we have no source
//   4. loads:   share the amps among our loads and the neighbors' requests,
//               in priority order, and decide what we offer to neighbors
//   5. ties:    open or close the tie relays
// and then tells the other nodes over the radio if anything changed.
//
// The logic remembers each line's state between calls (IgLineProtect). That
// memory, with timers and hysteresis, is what keeps relays from chattering.

#include "intergrid/intergrid.h"
#include "intergrid/platform.h"

#include <stddef.h>

// Print one line when the protection logic changes something. Printing only on
// changes (not on every sample) keeps the output readable.
static void report(Pf *pf, double now, const char *what, int line,
                   float value) {
  pf_printf(pf, "[protect] t=%9.4fs %-15s line%d %8.4f\n", now, what, line,
            value);
}

// Amps to whole milliamps for the radio, clamped to what fits in 2 bytes.
static uint16_t amps_to_ma(float amps) {
  if (amps <= 0.0f)
    return 0;
  if (amps >= 65.535f)
    return 65535;
  return (uint16_t)(amps * 1000.0f + 0.5f);
}

// A load's priority level, capped at the last level we support.
static uint8_t load_level(const IgLineConfig *line) {
  return line->load.priority < IG_PRIORITY_LEVELS ? line->load.priority
                                                  : IG_PRIORITY_LEVELS - 1;
}

// ---------------------------------------------------------------------------
// Step 1: sources
// ---------------------------------------------------------------------------

// Is any tie line currently feeding us from a neighbor?
static bool tie_receiving(const Ig *ig) {
  for (int i = 0; i < ig->config.lines_len; i += 1)
    if (ig->config.lines[i].type == IG_LINE_TYPE_TIE &&
        ig->protect[i].tie_role == IG_TIE_RECEIVING)
      return true;
  return false;
}

// Decide, for every source, whether it is usable.
// Returns how many amps the usable sources can supply in total.
static float protect_sources(Ig *ig, Pf *pf) {
  const IgProtectConfig *pc = &ig->config.protect;
  const double now = ig->time;
  float available_amps = 0;

  ig->source_pending = false;

  for (int i = 0; i < ig->config.lines_len; i += 1) {
    const IgLineConfig *line = &ig->config.lines[i];
    IgLineProtect *st = &ig->protect[i];

    if (line->type != IG_LINE_TYPE_SOURCE)
      continue;

    const bool ready = ig->measurements.lines_ready[i];
    const float volts = ig->measurements.lines_volts_rms[i];
    const float min = line->source.min_volts;
    const float max = line->source.max_volts;

    if (st->state == IG_LINE_STATE_ON) {
      // A good source goes bad the moment it leaves [min, max].
      if (!ready || volts < min || volts > max) {
        st->state = IG_LINE_STATE_OFF;
        st->good_since = -1.0;
        report(pf, now, "SOURCE_LOST", i, volts);
      }
    } else {
      // A bad source must come back further inside the range (hysteresis)
      // and stay there for source_ok_s before we trust it again.
      const bool in_band = ready && volts >= min + pc->volts_hysteresis &&
                           volts <= max - pc->volts_hysteresis;
      if (!in_band) {
        st->good_since = -1.0;
      } else {
        if (st->good_since < 0.0)
          st->good_since = now;
        if (now - st->good_since >= pc->source_ok_s) {
          if (tie_receiving(ig)) {
            // The neighbor is still feeding us through a tie. Never connect
            // our source while that tie is closed: two sources would end up
            // in parallel. Open the tie first (below), connect next sample.
            ig->source_pending = true;
          } else {
            st->state = IG_LINE_STATE_ON;
            report(pf, now, "SOURCE_RESTORED", i, volts);
          }
        }
      }
    }

    if (st->state == IG_LINE_STATE_ON) {
      pf_set_relay(pf, i, PF_RELAY_CONNECTED);
      available_amps += line->source.max_amps;
    } else {
      // Isolate a bad source so it cannot feed the bus.
      pf_set_relay(pf, i, PF_RELAY_DISCONNECTED);
    }
  }

  return available_amps;
}

// ---------------------------------------------------------------------------
// Step 2: demand, the load we cannot feed from our own sources
// ---------------------------------------------------------------------------

// Walk the loads in priority order with only our own supply and add up, per
// priority level, the loads that do not fit. This is what we ask neighbors
// for. It counts loads already fed through a tie too, so the request stays
// the same while the help arrives (otherwise the help would cancel itself).
static void compute_demand(Ig *ig, float own_amps) {
  float remaining = own_amps;
  float demand[IG_PRIORITY_LEVELS] = {0};

  for (int level = 0; level < IG_PRIORITY_LEVELS; level += 1) {
    for (int i = 0; i < ig->config.lines_len; i += 1) {
      const IgLineConfig *line = &ig->config.lines[i];
      if (line->type != IG_LINE_TYPE_LOAD || load_level(line) != level)
        continue;
      const IgLineState state = ig->protect[i].state;
      if (state == IG_LINE_STATE_TRIPPED || state == IG_LINE_STATE_LOCKED_OUT)
        continue; // a faulty load is not worth asking for
      if (line->load.max_amps <= remaining)
        remaining -= line->load.max_amps;
      else
        demand[level] += line->load.max_amps;
    }
  }

  for (int level = 0; level < IG_PRIORITY_LEVELS; level += 1)
    ig->status.demand_ma[level] = amps_to_ma(demand[level]);
}

// ---------------------------------------------------------------------------
// Step 3: how much the neighbors give us
// ---------------------------------------------------------------------------

// A neighbor's offer counts only if we have no source of our own (and are not
// about to reconnect one), and the neighbor is alive and has a source.
// Returns the amps received over all tie lines.
static float tie_receive(Ig *ig, bool have_source) {
  float received = 0;

  for (int i = 0; i < ig->config.lines_len; i += 1) {
    const IgLineConfig *line = &ig->config.lines[i];
    if (line->type != IG_LINE_TYPE_TIE)
      continue;

    IgLineProtect *st = &ig->protect[i];
    const IgPeer *peer = ig_peer_find(ig, line->tie.node_id);

    float amps = 0;
    if (!have_source && !ig->source_pending && peer && peer->fresh &&
        peer->source_ok && peer->grant_to_us_ma > 0) {
      amps = peer->grant_to_us_ma / 1000.0f;
      if (amps > line->tie.max_amps)
        amps = line->tie.max_amps;
    }

    if (amps > 0) {
      st->tie_role = IG_TIE_RECEIVING;
      st->tie_amps = amps;
      received += amps;
    } else if (st->tie_role == IG_TIE_RECEIVING) {
      st->tie_role = IG_TIE_IDLE;
      st->tie_amps = 0;
    }
  }

  return received;
}

// ---------------------------------------------------------------------------
// Step 4: loads, and what we grant to neighbors
// ---------------------------------------------------------------------------

// Overcurrent and lockout handling for one load. Returns false if the load
// must stay disconnected (tripped or locked out).
static bool load_healthy(Ig *ig, Pf *pf, int i) {
  const IgProtectConfig *pc = &ig->config.protect;
  const double now = ig->time;
  const float max_amps = ig->config.lines[i].load.max_amps;
  const float amps = ig->measurements.lines_amps_rms[i];
  IgLineProtect *st = &ig->protect[i];

  // A tripped load gets another chance once its lockout time is over.
  if (st->state == IG_LINE_STATE_TRIPPED && now >= st->lockout_until) {
    st->state = IG_LINE_STATE_OFF;
    report(pf, now, "LOAD_RESET", i, amps);
  }

  // Overcurrent check, only for loads that are connected.
  if (st->state == IG_LINE_STATE_ON) {
    const float trip_amps = max_amps * (1.0f + pc->overcurrent_margin);
    if (ig->measurements.lines_ready[i] && amps > trip_amps) {
      if (st->over_since < 0.0)
        st->over_since = now;
      if (now - st->over_since >= pc->overcurrent_trip_s) {
        st->trips += 1;
        st->over_since = -1.0;
        if (st->trips >= pc->max_trips) {
          st->state = IG_LINE_STATE_LOCKED_OUT;
          report(pf, now, "LOAD_LOCKED_OUT", i, amps);
        } else {
          st->state = IG_LINE_STATE_TRIPPED;
          st->lockout_until = now + pc->lockout_s;
          report(pf, now, "LOAD_TRIPPED", i, amps);
        }
      }
    } else {
      st->over_since = -1.0;
      // A load that has behaved for a full lockout period gets a clean slate.
      if (st->trips > 0 && now - st->on_since >= pc->lockout_s)
        st->trips = 0;
    }
  }

  if (st->state == IG_LINE_STATE_TRIPPED ||
      st->state == IG_LINE_STATE_LOCKED_OUT) {
    pf_set_relay(pf, i, PF_RELAY_DISCONNECTED);
    return false;
  }
  return true;
}

// Can we help the neighbor on this tie line? Only if we have a source and the
// neighbor is alive and has none.
static const IgPeer *tie_needy_peer(Ig *ig, int i, bool have_source) {
  if (!have_source)
    return NULL;
  const IgPeer *peer = ig_peer_find(ig, ig->config.lines[i].tie.node_id);
  if (!peer || !peer->fresh || peer->source_ok)
    return NULL;
  return peer;
}

// Hand out the available amps in priority order. At each priority level, our
// own loads come first, then what neighbors without a source asked for at
// that level. Whatever does not fit is shed (our loads) or not granted
// (neighbors' requests). Each level of a request is granted whole or not at
// all.
static void protect_loads(Ig *ig, Pf *pf, float available_amps,
                          bool have_source) {
  const double now = ig->time;
  float remaining_amps = available_amps;

  float granted[IG_CONFIG_LINES_MAX] = {0}; // amps offered per tie line
  bool healthy[IG_CONFIG_LINES_MAX] = {0};  // loads allowed to be connected

  // Run the overcurrent checks first, so tripped loads take no budget.

  for (int i = 0; i < ig->config.lines_len; i += 1)
    if (ig->config.lines[i].type == IG_LINE_TYPE_LOAD)
      healthy[i] = load_healthy(ig, pf, i);

  for (int level = 0; level < IG_PRIORITY_LEVELS; level += 1) {
    // Our own loads at this level.
    for (int i = 0; i < ig->config.lines_len; i += 1) {
      const IgLineConfig *line = &ig->config.lines[i];
      if (line->type != IG_LINE_TYPE_LOAD || load_level(line) != level ||
          !healthy[i])
        continue;

      IgLineProtect *st = &ig->protect[i];
      const float max_amps = line->load.max_amps;
      const float amps = ig->measurements.lines_amps_rms[i];

      // Enough supply left for this load? Connect it and take its share.
      // Otherwise shed it. Report only real changes, not every sample.
      if (max_amps <= remaining_amps) {
        if (st->state == IG_LINE_STATE_OFF) {
          st->state = IG_LINE_STATE_ON;
          st->on_since = now;
          st->over_since = -1.0;
          report(pf, now, "LOAD_CONNECTED", i, amps);
        }
        remaining_amps -= max_amps;
        pf_set_relay(pf, i, PF_RELAY_CONNECTED);
      } else {
        if (st->state == IG_LINE_STATE_ON) {
          st->state = IG_LINE_STATE_OFF;
          report(pf, now, "LOAD_SHED", i, amps);
        }
        pf_set_relay(pf, i, PF_RELAY_DISCONNECTED);
      }
    }

    // Neighbors' requests at this level.
    for (int i = 0; i < ig->config.lines_len; i += 1) {
      if (ig->config.lines[i].type != IG_LINE_TYPE_TIE)
        continue;
      const IgPeer *peer = tie_needy_peer(ig, i, have_source);
      if (!peer)
        continue;

      const float want = peer->demand_ma[level] / 1000.0f;
      if (want <= 0)
        continue;
      if (want <= remaining_amps &&
          granted[i] + want <= ig->config.lines[i].tie.max_amps) {
        granted[i] += want;
        remaining_amps -= want;
      }
    }
  }

  // Record the grants in our status (they go out in the next message) and
  // set the role of each tie line.
  IgStatus *s = &ig->status;
  s->grants_len = 0;
  for (int i = 0; i < ig->config.lines_len; i += 1) {
    if (ig->config.lines[i].type != IG_LINE_TYPE_TIE)
      continue;
    IgLineProtect *st = &ig->protect[i];

    if (granted[i] > 0 && s->grants_len < IG_TIES_MAX) {
      s->grant_node_id[s->grants_len] = ig->config.lines[i].tie.node_id;
      s->grant_ma[s->grants_len] = amps_to_ma(granted[i]);
      s->grants_len += 1;
      // Close our end only once the neighbor says it closed its end. The
      // neighbor closes only while it has no source, so the tie can never put
      // two live sources in parallel.
      const IgPeer *peer = ig_peer_find(ig, ig->config.lines[i].tie.node_id);
      st->tie_role = peer && peer->receiving_from_us ? IG_TIE_SUPPLYING
                                                     : IG_TIE_OFFERED;
      st->tie_amps = granted[i];
    } else if (st->tie_role == IG_TIE_SUPPLYING ||
               st->tie_role == IG_TIE_OFFERED) {
      st->tie_role = IG_TIE_IDLE;
      st->tie_amps = 0;
    }
  }
}

// ---------------------------------------------------------------------------
// Step 5: tie relays
// ---------------------------------------------------------------------------

// Close a tie relay when it is supplying or receiving, open it otherwise, and
// report every change. Also list the ties we receive on, for our status.
static void protect_ties(Ig *ig, Pf *pf) {
  const double now = ig->time;
  IgStatus *s = &ig->status;
  s->accepts_len = 0;

  for (int i = 0; i < ig->config.lines_len; i += 1) {
    if (ig->config.lines[i].type != IG_LINE_TYPE_TIE)
      continue;
    IgLineProtect *st = &ig->protect[i];

    if (st->tie_role == IG_TIE_RECEIVING && s->accepts_len < IG_TIES_MAX)
      s->accept_node_id[s->accepts_len++] = ig->config.lines[i].tie.node_id;

    const bool closed = st->tie_role == IG_TIE_SUPPLYING ||
                        st->tie_role == IG_TIE_RECEIVING;
    const IgLineState want = closed ? IG_LINE_STATE_ON : IG_LINE_STATE_OFF;
    if (want != st->state) {
      st->state = want;
      report(pf, now,
             !closed                             ? "TIE_OPENED"
             : st->tie_role == IG_TIE_SUPPLYING ? "TIE_SUPPLYING"
                                                 : "TIE_RECEIVING",
             i, closed ? st->tie_amps : 0.0f);
    }
    pf_set_relay(pf, i, closed ? PF_RELAY_CONNECTED : PF_RELAY_DISCONNECTED);
  }
}

// The five steps, in order. See the comment at the top of the file.
void ig_on_protect(Ig *ig, Pf *pf) {
  // Forget neighbors we have not heard from for a while.
  ig_gossip_update_peers(ig, pf);

  const float own_amps = protect_sources(ig, pf);
  const bool have_source = own_amps > 0;

  compute_demand(ig, own_amps);
  const float received_amps = tie_receive(ig, have_source);
  protect_loads(ig, pf, own_amps + received_amps, have_source);
  protect_ties(ig, pf);

  // Tell the other nodes, if anything changed or the heartbeat is due.
  ig->status.source_ok = have_source;
  ig_gossip_send_status(ig, pf);
}
