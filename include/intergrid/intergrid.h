// intergrid.h: the data and entry points of one grid node.
//
// A node watches its lines (a source, loads and tie lines to other nodes),
// decides which relays to close, and talks to the other nodes over the radio.
// The platform feeds it with ig_on_sample() and ig_on_radio_rx(); everything
// else happens inside the library.

#pragma once

#include "intergrid/platform.h"

#include <stdbool.h>
#include <stdint.h>

#define IG_CONFIG_LINES_MAX 16
#define IG_RMS_WINDOW_SAMPLES 100

// Load priorities run from 0 (most important) to IG_PRIORITY_LEVELS - 1.
#define IG_PRIORITY_LEVELS 4

// Gossip
#define IG_PEERS_MAX 8          // other nodes this node can keep track of
#define IG_TIES_MAX 4           // tie lines one status message can grant over
#define IG_STATUS_PERIOD_S 0.2  // send a status message at least this often
#define IG_PEER_TIMEOUT_S 1.0   // a peer silent this long is considered gone
#define IG_GOSSIP_TTL 3         // how many times a message may be forwarded
#define IG_MSG_MAX_LEN 64       // largest message this library sends

// A "line" is one switched connection of the node, behind its own relay.
typedef enum {
  IG_LINE_TYPE_SOURCE, // where power comes from (the grid, a generator...)
  IG_LINE_TYPE_LOAD,   // something that uses power (a hospital, a house...)
  IG_LINE_TYPE_TIE,    // a link to a neighboring node's bus
} IgLineConfigType;

typedef struct {
  float min_volts; // the source is healthy while its RMS voltage stays
  float max_volts; // between these two values
  float max_amps;  // how much current it can supply
} IgLineConfigSource;

typedef struct {
  float max_amps;
  // Lower number = more important. Loads are fed in priority order, so when
  // supply is short the highest numbers are shed first. Ties keep list order.
  uint8_t priority;
} IgLineConfigLoad;

typedef struct {
  float min_volts;
  float max_volts;
  // Most current this tie line may carry in either direction.
  float max_amps;
  // The node at the other end of the tie line.
  uint32_t node_id;
} IgLineConfigTie;

typedef struct {
  IgLineConfigType type;
  union {
    IgLineConfigSource source;
    IgLineConfigLoad load;
    IgLineConfigTie tie;
  };
} IgLineConfig;

// Tuning of the protection logic. Leave the whole struct zeroed to get the
// defaults below.
typedef struct {
  // A lost source must come back this far inside its range before it counts
  // as good again (stops on/off flapping right at the limit).
  float volts_hysteresis;
  // ...and must stay good this long before it is reconnected.
  float source_ok_s;
  // A load trips above max_amps * (1 + overcurrent_margin)...
  float overcurrent_margin;
  // ...once it has stayed there this long.
  float overcurrent_trip_s;
  // A tripped load stays off this long before it may try again.
  float lockout_s;
  // After this many trips in a row the load stays off for good.
  uint8_t max_trips;
} IgProtectConfig;

#define IG_PROTECT_DEFAULT_VOLTS_HYSTERESIS 0.3f
#define IG_PROTECT_DEFAULT_SOURCE_OK_S 0.2f
#define IG_PROTECT_DEFAULT_OVERCURRENT_MARGIN 0.10f
#define IG_PROTECT_DEFAULT_OVERCURRENT_TRIP_S 0.05f
#define IG_PROTECT_DEFAULT_LOCKOUT_S 5.0f
#define IG_PROTECT_DEFAULT_MAX_TRIPS 3

typedef struct {
  // This node's id. Every node in the network needs a different, nonzero one.
  uint32_t node_id;
  IgLineConfig lines[IG_CONFIG_LINES_MAX];
  uint8_t lines_len;
  IgProtectConfig protect;
} IgConfig;

// Running RMS state for one signal (see measure.c): a ring buffer of the
// last samples and the sum of their squares.
typedef struct {
  double samples[IG_RMS_WINDOW_SAMPLES];
  double sum_squared;
  int index;
  int count;
} IgRmsSamples;

// Tracks samples and rising crossings for period and frequency measurements.
typedef struct {
  double previous_voltage;
  double previous_time;
  double last_crossing_time;

  bool has_previous_sample;
  bool has_previous_crossing;
} IgFrequencyState;

// Stores AC measurements for each line (RMS, Vpp, amplitude, DC offset,
// period and frequency).
typedef struct {
  IgRmsSamples lines_volts_rms_samples[IG_CONFIG_LINES_MAX];
  IgRmsSamples lines_amps_rms_samples[IG_CONFIG_LINES_MAX];

  float lines_amps_rms[IG_CONFIG_LINES_MAX];
  float lines_volts_rms[IG_CONFIG_LINES_MAX];

  float lines_volts_vpp[IG_CONFIG_LINES_MAX];
  float lines_volts_amplitude[IG_CONFIG_LINES_MAX];
  float lines_volts_dc_offset[IG_CONFIG_LINES_MAX];

  float lines_volts_period[IG_CONFIG_LINES_MAX];
  float lines_volts_frequency[IG_CONFIG_LINES_MAX];

  IgFrequencyState lines_frequency_state[IG_CONFIG_LINES_MAX];
  bool lines_frequency_valid[IG_CONFIG_LINES_MAX];

  // True once a line's RMS window is full. Before that the RMS value is
  // computed from a partial window and must not be used for decisions.
  bool lines_ready[IG_CONFIG_LINES_MAX];
  uint8_t lines_len;
} IgMeasurements;

typedef enum {
  IG_LINE_STATE_OFF,         // relay open, allowed to close
  IG_LINE_STATE_ON,          // relay closed
  IG_LINE_STATE_TRIPPED,     // relay open after overcurrent, waiting out lockout
  IG_LINE_STATE_LOCKED_OUT,  // relay open for good (too many trips)
} IgLineState;

// What a closed tie line is doing.
typedef enum {
  IG_TIE_IDLE,       // relay open
  IG_TIE_OFFERED,    // we offered power to the neighbor; relay still open
                     // until the neighbor says it closed its end
  IG_TIE_SUPPLYING,  // we have a source and feed the neighbor through the tie
  IG_TIE_RECEIVING,  // we have no source and the neighbor feeds us
} IgTieRole;

// What the protection logic remembers about one line between calls.
// Times are in seconds; a negative time means "not happening right now".
typedef struct {
  IgLineState state;
  double good_since;     // sources: when the voltage came back into range
  double on_since;       // loads: when the relay was last closed
  double over_since;     // loads: when the current first went over the limit
  double lockout_until;  // loads: when a tripped load may try again
  uint8_t trips;         // loads: trips in a row
  IgTieRole tie_role;    // ties: what the tie is doing
  float tie_amps;        // ties: amps granted (supplying) or received
} IgLineProtect;

// What this node knows about another node, from that node's status messages.
typedef struct {
  bool used;           // this slot holds a peer
  bool fresh;          // heard from within IG_PEER_TIMEOUT_S
  uint32_t node_id;
  uint16_t seq;        // sequence number of the newest message seen
  double last_rx;      // when that message arrived
  bool source_ok;      // the peer has a healthy source of its own
  // Amps of load the peer cannot feed itself, per priority level, in mA.
  uint16_t demand_ma[IG_PRIORITY_LEVELS];
  // Amps the peer offers to this node over a tie line, in mA (0 = none).
  uint16_t grant_to_us_ma;
  // The peer has accepted our offer and closed its end of the tie.
  bool receiving_from_us;
} IgPeer;

// The parts of our own status message, kept so we can tell when it changes.
typedef struct {
  bool source_ok;
  uint16_t demand_ma[IG_PRIORITY_LEVELS];
  uint8_t grants_len;
  uint32_t grant_node_id[IG_TIES_MAX];
  uint16_t grant_ma[IG_TIES_MAX];
  // Nodes whose offer we accepted: we closed our end of the tie to them.
  uint8_t accepts_len;
  uint32_t accept_node_id[IG_TIES_MAX];
} IgStatus;

typedef struct {
  IgConfig config;
  IgMeasurements measurements;
  IgLineProtect protect[IG_CONFIG_LINES_MAX];
  double time;  // time of the latest sample, in seconds

  // Set by the protection logic for the source restore sequence: a source is
  // ready to come back, so stop taking power from the neighbor first.
  bool source_pending;

  // Gossip
  IgPeer peers[IG_PEERS_MAX];
  uint16_t seq;               // sequence number of our last message
  double next_status_time;    // when the next periodic status is due
  IgStatus status;            // what we want to tell the others now
  IgStatus status_sent;       // what we told them last time
  bool status_ever_sent;
} Ig;

// Set up a node from its configuration. Call once before anything else.
void ig_init(Ig *ig, const IgConfig *config);

// A new configuration arrived (not implemented yet).
void ig_on_config(Ig *ig, Pf *pf, const uint8_t *buf, uint8_t len);

// The radio received `len` bytes. Parses the message, updates what we know
// about the sender, forwards it, and re-runs the protection logic.
void ig_on_radio_rx(Ig *ig, Pf *pf, const uint8_t *buf, uint8_t len);

// One new sample: the instantaneous voltage and current of every line, in the
// same order as the config lines, taken at `time` seconds. Updates the RMS
// values and runs the protection logic. Call at a fixed rate (1 kHz here).
void ig_on_sample(Ig *ig, Pf *pf, double time, const float *buf_volts,
                  const float *buf_amps, uint8_t len);

// Decide every relay from the latest measurements and radio news.
void ig_on_protect(Ig *ig, Pf *pf);

// Gossip helpers used by the protection logic (implemented in gossip.c).
IgPeer *ig_peer_find(Ig *ig, uint32_t node_id);
void ig_gossip_update_peers(Ig *ig, Pf *pf);
void ig_gossip_send_status(Ig *ig, Pf *pf);
