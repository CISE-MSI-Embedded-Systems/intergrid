#define _DEFAULT_SOURCE
#define _POSIX_C_SOURCE 200809L
#ifdef __APPLE__
#define _DARWIN_C_SOURCE
#endif

// Two test benches ("nodes" A and B) simulated in one ngspice circuit.
//
// Each node has a source, two loads and a tie line to the other node, each
// behind its own relay, and runs its own copy of the intergrid library. The
// two copies talk over a simulated radio with a delay, like LoRa would.

#include "intergrid/intergrid.h"
#include "intergrid/platform.h"

#include <errno.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include <ngspice/sharedspice.h>

#define NODES 2
#define NODE_LINES 4 // 0 = source, 1 = load 1, 2 = load 2, 3 = tie

#define GRID_TIMESTEP "1m"
#define GRID_DURATION "3600"
#define GRID_SAMPLE_PERIOD_S 0.001

#define GRID_SOURCE_VOLTAGE 16.97056275 // peak volts of 12 V RMS
#define GRID_LOAD_RESISTANCE 24.0       // 12 V / 24 ohm = 0.5 A = 6 W

// Simulated radio. A 20-30 byte LoRa packet spends roughly 55-75 ms on air at
// SF7 / 125 kHz / CR 4/5, so every message arrives this long after it is sent.
#define RADIO_LATENCY_S 0.060
#define RADIO_QUEUE_MAX 64

#define STATUS_PERIOD_S 1.0 // one [grid] line on screen per simulated second

#define SCENARIO_EVENTS_MAX 64

// ---------------------------------------------------------------------------
// Scenario: a list of timed changes to the grid ("at t=2 s A's source dies").
// ---------------------------------------------------------------------------

typedef enum {
  SC_A_SOURCE, // fraction of nominal source voltage (1 = healthy, 0 = dead)
  SC_A_LOAD1,  // resistance in ohms
  SC_A_LOAD2,
  SC_B_SOURCE,
  SC_B_LOAD1,
  SC_B_LOAD2,
  SC_RADIO,    // fraction of radio messages lost (0 = perfect, 1 = link down)
  SC_TARGETS,
} ScTarget;

static const char *const sc_target_names[SC_TARGETS] = {
    "a.source", "a.load1", "a.load2", "b.source", "b.load1", "b.load2",
    "radio",
};

typedef struct {
  double time;
  ScTarget target;
  double value;
  bool announced; // already printed?
} ScEvent;

typedef struct {
  ScEvent events[SCENARIO_EVENTS_MAX];
  int len;
} Scenario;

// The value a target has at a given time: the latest event at or before
// `time`, or `initial` if there is none yet. It depends only on `time`, so
// ngspice may ask in any order (it sometimes re-tries a time step).
static double scenario_value(const Scenario *sc, ScTarget target, double time,
                             double initial) {
  double value = initial;
  double latest = -1.0;
  for (int i = 0; i < sc->len; i += 1) {
    const ScEvent *ev = &sc->events[i];
    if (ev->target == target && ev->time <= time && ev->time >= latest) {
      latest = ev->time;
      value = ev->value;
    }
  }
  return value;
}

// File format: one event per line, "<time_s> <target> <value>".
// Blank lines and anything after '#' are ignored.
static int scenario_load(Scenario *sc, const char *path) {
  FILE *f = fopen(path, "r");
  if (!f) {
    perror(path);
    return -1;
  }

  char line[256];
  int line_no = 0;
  while (fgets(line, sizeof(line), f)) {
    line_no += 1;

    char *comment = strchr(line, '#');
    if (comment)
      *comment = '\0';

    double time, value;
    char target[32];
    int fields = sscanf(line, "%lf %31s %lf", &time, target, &value);
    if (fields <= 0)
      continue; // blank line
    if (fields != 3)
      goto bad_line;

    int t = 0;
    while (t < SC_TARGETS && strcmp(target, sc_target_names[t]) != 0)
      t += 1;
    if (t == SC_TARGETS || sc->len == SCENARIO_EVENTS_MAX)
      goto bad_line;
    const bool is_load = t == SC_A_LOAD1 || t == SC_A_LOAD2 ||
                         t == SC_B_LOAD1 || t == SC_B_LOAD2;
    if (is_load && value <= 0.0)
      goto bad_line; // a resistance of 0 would divide by zero in the circuit
    if (t == SC_RADIO && (value < 0.0 || value > 1.0))
      goto bad_line;

    sc->events[sc->len++] = (ScEvent){
        .time = time,
        .target = (ScTarget)t,
        .value = value,
    };
  }

  fclose(f);
  return 0;

bad_line:
  fprintf(stderr, "%s:%d: bad scenario line\n", path, line_no);
  fclose(f);
  return -1;
}

// ---------------------------------------------------------------------------
// Platform state
// ---------------------------------------------------------------------------

typedef struct {
  double deliver_at;
  int to; // index of the receiving node
  uint8_t len;
  uint8_t data[IG_MSG_MAX_LEN];
} RadioMessage;

// One simulated node: its own copy of the library and its own relays.
// The library only ever sees a pointer to this.
struct Pf {
  int index;         // 0 = A, 1 = B
  char name;         // 'A' or 'B'
  Ig ig;
  PfRelayState relays[NODE_LINES];

  // Latest instantaneous values from ngspice for this node's lines.
  double volts[NODE_LINES];
  double amps[NODE_LINES];
};

// Everything shared by both nodes.
static struct {
  Pf nodes[NODES];

  Scenario scenario;
  double time;
  double next_sample_time;
  double next_status_time;
  struct timespec wall_start;

  RadioMessage radio[RADIO_QUEUE_MAX];
  int radio_len;
  unsigned radio_sent, radio_lost;
  uint32_t rng; // random numbers for radio loss; fixed seed = repeatable runs
} world;

// Small, fast pseudo-random generator (xorshift32). Returns a number in [0, 1).
static double random_unit(void) {
  uint32_t x = world.rng;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  world.rng = x;
  return (x >> 8) / 16777216.0;
}

// ---------------------------------------------------------------------------
// Platform interface (what the intergrid library calls)
// ---------------------------------------------------------------------------

// Simulated LoRa broadcast: every other node gets a copy RADIO_LATENCY_S
// later, unless the scenario says the message is lost.
void pf_radio_broadcast(Pf *pf, const uint8_t *data, uint8_t len) {
  if (len > IG_MSG_MAX_LEN)
    return;

  const double loss = scenario_value(&world.scenario, SC_RADIO, world.time, 0);

  for (int to = 0; to < NODES; to += 1) {
    if (to == pf->index)
      continue;

    world.radio_sent += 1;
    if (random_unit() < loss) {
      world.radio_lost += 1;
      continue;
    }
    if (world.radio_len == RADIO_QUEUE_MAX) {
      world.radio_lost += 1;
      continue; // queue full: the radio drops the packet
    }

    RadioMessage *m = &world.radio[world.radio_len++];
    m->deliver_at = world.time + RADIO_LATENCY_S;
    m->to = to;
    m->len = len;
    memcpy(m->data, data, len);
  }
}

// Hand every message whose time has come to its node.
static void radio_deliver(void) {
  RadioMessage due[RADIO_QUEUE_MAX];
  int due_len = 0;

  // Take the due messages out of the queue first: delivering one may make the
  // receiver send another, which goes into the queue.
  int kept = 0;
  for (int i = 0; i < world.radio_len; i += 1) {
    if (world.radio[i].deliver_at <= world.time + 1e-9)
      due[due_len++] = world.radio[i];
    else
      world.radio[kept++] = world.radio[i];
  }
  world.radio_len = kept;

  for (int i = 0; i < due_len; i += 1) {
    Pf *node = &world.nodes[due[i].to];
    ig_on_radio_rx(&node->ig, node, due[i].data, due[i].len);
  }
}

// Remember the relay position. ngspice reads it back in get_vsrc_data().
void pf_set_relay(Pf *pf, uint8_t index, PfRelayState relay_state) {
  if (index >= NODE_LINES)
    return;

  pf->relays[index] = relay_state;
}

// Every line printed by a node starts with its name, e.g. "[A]".
void pf_printf(Pf *pf, const char *fmt, ...) {
  printf("[%c] ", pf->name);

  va_list args;
  va_start(args, fmt);
  vprintf(fmt, args);
  va_end(args);
}

// ---------------------------------------------------------------------------
// ngspice callbacks
// ---------------------------------------------------------------------------

// Called by ngspice when it has text to print.
static int send_char(char *message, int ident, void *user) {
  (void)ident;
  (void)user;

  printf("[ngspice] %s\n", message);
  return 0;
}

// Prints AC voltage measurements for a node's source line.
static void print_ac_measurements(const Pf *pf) {
  const IgMeasurements *m = &pf->ig.measurements;

  printf("[ac] t=%7.2fs | %c: ", world.time, pf->name);

  // Report measurements only when the sample window is full.
  if (m->lines_len == 0 || !m->lines_ready[0]) {
    printf("source measurements not ready\n");
    return;
  }

  printf("rms=%.3fV vpp=%.3fV amp=%.3fV dc=%.3fV ",
         m->lines_volts_rms[0],
         m->lines_volts_vpp[0],
         m->lines_volts_amplitude[0],
         m->lines_volts_dc_offset[0]);

  // Avoid reporting invalid period and frequency values.
  if (m->lines_frequency_valid[0]) {
    printf("period=%.6fs frequency=%.3fHz\n",
           m->lines_volts_period[0],
           m->lines_volts_frequency[0]);
  } else {
    printf("period=N/A frequency=N/A\n");
  }
}

// One [grid] line: both nodes' RMS values and relay positions.
static void print_grid_status(void) {
  printf("[grid] t=%7.2fs", world.time);
  for (int n = 0; n < NODES; n += 1) {
    const Pf *pf = &world.nodes[n];
    const IgMeasurements *m = &pf->ig.measurements;
    printf(" | %c: src=%5.2fV l1=%5.3fA l2=%5.3fA tie=%5.3fA relays=[%d %d %d %d]",
           pf->name, m->lines_volts_rms[0], m->lines_amps_rms[1],
           m->lines_amps_rms[2], m->lines_amps_rms[3], pf->relays[0],
           pf->relays[1], pf->relays[2], pf->relays[3]);
  }
  printf("\n");


  // Print source AC measurements for each node.
  for (int n = 0; n < NODES; n += 1) {
    print_ac_measurements(&world.nodes[n]);
  }
}

// Where each ngspice vector goes: node index, line, volts or amps.
typedef struct {
  const char *name;
  int node;
  int line;
  bool amps;
} Probe;

static const Probe probes[] = {
    {"src_a", 0, 0, false},           {"vsa0#branch", 0, 0, true},
    {"load_a1", 0, 1, false},         {"vsa1#branch", 0, 1, true},
    {"load_a2", 0, 2, false},         {"vsa2#branch", 0, 2, true},
    {"tie_a", 0, 3, false},           {"vsa3#branch", 0, 3, true},
    {"src_b", 1, 0, false},           {"vsb0#branch", 1, 0, true},
    {"load_b1", 1, 1, false},         {"vsb1#branch", 1, 1, true},
    {"load_b2", 1, 2, false},         {"vsb2#branch", 1, 2, true},
    {"tie_b", 1, 3, false},           {"vsb3#branch", 1, 3, true},
};

// Called by ngspice after every solved time step with all circuit values.
static int send_data(pvecvaluesall data, int count, int ident, void *user) {
  (void)count;
  (void)ident;
  (void)user;

  for (int i = 0; i < data->veccount; i++) {
    const char *name = data->vecsa[i]->name;
    double value = data->vecsa[i]->creal;

    if (strcmp(name, "time") == 0) {
      world.time = value;
      continue;
    }
    for (size_t p = 0; p < sizeof(probes) / sizeof(probes[0]); p += 1) {
      if (strcmp(name, probes[p].name) == 0) {
        Pf *pf = &world.nodes[probes[p].node];
        if (probes[p].amps)
          pf->amps[probes[p].line] = value;
        else
          pf->volts[probes[p].line] = value;
        break;
      }
    }
  }

  // Print each scenario change the first time the simulation passes it.
  for (int i = 0; i < world.scenario.len; i += 1) {
    ScEvent *ev = &world.scenario.events[i];
    if (!ev->announced && world.time >= ev->time) {
      ev->announced = true;
      printf("[scenario] t=%9.4fs %s -> %g\n", ev->time,
             sc_target_names[ev->target], ev->value);
    }
  }

  // ngspice sometimes takes extra, smaller steps right after a relay flips.
  // A real ADC samples at a fixed rate, so only pass on one sample per
  // GRID_SAMPLE_PERIOD_S and ignore the in-between steps.
  if (world.time + 1e-9 < world.next_sample_time)
    return 0;
  while (world.next_sample_time <= world.time + 1e-9)
    world.next_sample_time += GRID_SAMPLE_PERIOD_S;

  radio_deliver();

  for (int n = 0; n < NODES; n += 1) {
    Pf *pf = &world.nodes[n];
    float volts[NODE_LINES], amps[NODE_LINES];
    for (int l = 0; l < NODE_LINES; l += 1) {
      volts[l] = (float)pf->volts[l];
      amps[l] = (float)pf->amps[l];
    }
    ig_on_sample(&pf->ig, pf, world.time, volts, amps, NODE_LINES);
  }

  if (world.time + 1e-9 >= world.next_status_time) {
    print_grid_status();
    world.next_status_time += STATUS_PERIOD_S;
  }

  return 0;
}

// Called by ngspice once before the run with the list of vectors. Unused.
static int send_init_data(pvecinfoall data, int ident, void *userdata) {
  (void)data;
  (void)ident;
  (void)userdata;

  return 0;
}

// Called by ngspice whenever it needs the value of an EXTERNAL source.
// Names look like "vctrla0" (relay 0 of node A), "vampb" (source amplitude of
// node B) or "vresa1" (resistance of load 1 of node A).
static int get_vsrc_data(double *voltage, double time, char *name, int ident,
                         void *user) {
  (void)ident;
  (void)user;

  const Scenario *sc = &world.scenario;

  if (strncmp(name, "vctrl", 5) == 0) {
    // "vctrla0": relay 0 of node a
    const int node = name[5] - 'a';
    const int relay = name[6] - '0';
    if (node >= 0 && node < NODES && relay >= 0 && relay < NODE_LINES)
      *voltage =
          world.nodes[node].relays[relay] == PF_RELAY_CONNECTED ? 5.0 : 0.0;
  } else if (strncmp(name, "vamp", 4) == 0) {
    // "vampa": source amplitude of node a
    const ScTarget t = name[4] == 'a' ? SC_A_SOURCE : SC_B_SOURCE;
    *voltage = GRID_SOURCE_VOLTAGE * scenario_value(sc, t, time, 1.0);
  } else if (strncmp(name, "vres", 4) == 0) {
    // "vresa1": resistance of load 1 of node a
    const ScTarget first = name[4] == 'a' ? SC_A_LOAD1 : SC_B_LOAD1;
    const ScTarget t = name[5] == '2' ? first + 1 : first;
    *voltage = scenario_value(sc, t, time, GRID_LOAD_RESISTANCE);
  }

  return 0;
}

// Called by ngspice before each time step: sleep until the wall clock catches
// up with simulated time, so one simulated second takes one real second.
static int get_sync_data(double time, double *delta, double old_delta,
                         int redo_step, int ident, int location, void *user) {
  (void)delta;
  (void)old_delta;
  (void)redo_step;
  (void)ident;
  (void)location;
  (void)user;

  time_t seconds = (time_t)time;
  long nanoseconds = (long)((time - (double)seconds) * 1e9);

  struct timespec target = world.wall_start;
  target.tv_sec += seconds;
  target.tv_nsec += nanoseconds;

  if (target.tv_nsec >= 1000000000L) {
    target.tv_sec++;
    target.tv_nsec -= 1000000000L;
  }

  for (;;) {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    struct timespec remaining = {
        .tv_sec = target.tv_sec - now.tv_sec,
        .tv_nsec = target.tv_nsec - now.tv_nsec,
    };
    if (remaining.tv_nsec < 0) {
      remaining.tv_sec--;
      remaining.tv_nsec += 1000000000L;
    }
    if (remaining.tv_sec < 0)
      break;

    if (nanosleep(&remaining, NULL) == 0)
      break;
    if (errno != EINTR)
      break;
  }

  return 0;
}

// ---------------------------------------------------------------------------
// Circuit
// ---------------------------------------------------------------------------

// One bench, written once with X standing for the node letter.
//   source --[S0]-- bus --[S1]-- load 1
//                      --[S2]-- load 2
//                      --[S3]-- tie ==== to the other node's tie relay
#define BENCH(X)                                                             \
  "VAMP" X " amp_" X " 0 DC 0 EXTERNAL",                                     \
      "BS" X " srcraw_" X " 0 V = V(amp_" X ") * sin(376.99111843 * time)",   \
      "VS" X "0 srcraw_" X " src_" X " DC 0",                                \
      "VCTRL" X "0 ctrl_" X "0 0 DC 0 EXTERNAL",                             \
      "VCTRL" X "1 ctrl_" X "1 0 DC 0 EXTERNAL",                             \
      "VCTRL" X "2 ctrl_" X "2 0 DC 0 EXTERNAL",                             \
      "VCTRL" X "3 ctrl_" X "3 0 DC 0 EXTERNAL",                             \
      "S" X "0 src_" X " bus_" X " ctrl_" X "0 0 RELAY",                     \
      "S" X "1 bus_" X " load_" X "1 ctrl_" X "1 0 RELAY",                   \
      "S" X "2 bus_" X " load_" X "2 ctrl_" X "2 0 RELAY",                   \
      "S" X "3 bus_" X " tie_" X " ctrl_" X "3 0 RELAY",                     \
      "VRES" X "1 r_" X "1 0 DC 0 EXTERNAL",                                 \
      "VRES" X "2 r_" X "2 0 DC 0 EXTERNAL",                                 \
      "BL" X "1 load_" X "1 sense_" X "1 I = V(load_" X "1)/V(r_" X "1)",      \
      "VS" X "1 sense_" X "1 0 DC 0",                                        \
      "BL" X "2 load_" X "2 sense_" X "2 I = V(load_" X "2)/V(r_" X "2)",      \
      "VS" X "2 sense_" X "2 0 DC 0",                                        \
      "VS" X "3 tie_" X " tie_mid DC 0"

// The netlist handed to ngspice, one line per string, ending with NULL.
static char *circuit[] = {
    "* Intergrid power grid: two nodes joined by a tie line",

    BENCH("a"),
    BENCH("b"),

    ".model RELAY SW(Ron=0.01 Roff=1Meg Vt=2.5 Vh=0.1)",

    (".save time v(src_a) v(load_a1) v(load_a2) v(tie_a) "
     "i(vsa0) i(vsa1) i(vsa2) i(vsa3) "
     "v(src_b) v(load_b1) v(load_b2) v(tie_b) "
     "i(vsb0) i(vsb1) i(vsb2) i(vsb3)"),

    (".tran " GRID_TIMESTEP " " GRID_DURATION " 0 " GRID_TIMESTEP),
    ".end",
    NULL,
};

// ---------------------------------------------------------------------------
// main
// ---------------------------------------------------------------------------

// Both benches are configured the same; only the ids differ. Each node's tie
// line names the other node.
static IgConfig bench_config(uint32_t node_id, uint32_t peer_id) {
  return (IgConfig){
      .node_id = node_id,
      .lines =
          {
              (IgLineConfig){
                  .type = IG_LINE_TYPE_SOURCE,
                  .source = {.min_volts = 11.5f,
                             .max_volts = 13.5f,
                             .max_amps = 1.5f},
              },
              (IgLineConfig){
                  .type = IG_LINE_TYPE_LOAD,
                  .load = {.max_amps = 0.5f, .priority = 0}, // critical
              },
              (IgLineConfig){
                  .type = IG_LINE_TYPE_LOAD,
                  .load = {.max_amps = 0.5f, .priority = 1}, // noncritical
              },
              (IgLineConfig){
                  .type = IG_LINE_TYPE_TIE,
                  .tie = {.min_volts = 11.5f,
                          .max_volts = 13.5f,
                          .max_amps = 1.0f,
                          .node_id = peer_id},
              },
          },
      .lines_len = NODE_LINES,
  };
}

// Read the options, set up both nodes, run the simulation to the end.
int main(int argc, char **argv) {
  // Optional: --scenario FILE injects timed faults (see scenarios/).
  for (int i = 1; i < argc; i += 1) {
    if (strcmp(argv[i], "--scenario") == 0 && i + 1 < argc) {
      if (scenario_load(&world.scenario, argv[i + 1]) != 0)
        return 1;
      i += 1;
    } else {
      fprintf(stderr, "Usage: %s [--scenario FILE]\n", argv[0]);
      return 1;
    }
  }

  // Any nonzero seed works; a fixed one makes lossy runs repeatable.
  world.rng = 0x1234567u;
  world.next_status_time = STATUS_PERIOD_S;

  for (int n = 0; n < NODES; n += 1) {
    Pf *pf = &world.nodes[n];
    pf->index = n;
    pf->name = (char)('A' + n);
    const uint32_t id = (uint32_t)n + 1;     // A = 1, B = 2
    const uint32_t peer = (uint32_t)(2 - n); // A's peer is 2, B's is 1
    IgConfig config = bench_config(id, peer);
    ig_init(&pf->ig, &config);
  }

  // Hand ngspice our callbacks, load the circuit, and start it in its own
  // thread (bg_run).
  if (ngSpice_Init(send_char, NULL, NULL, send_data, send_init_data, NULL,
                   NULL) != 0) {
    fprintf(stderr, "Failed to initialize ngspice\n");
    return 1;
  }

  if (ngSpice_Init_Sync(get_vsrc_data, NULL, get_sync_data, NULL, NULL) != 0) {
    fprintf(stderr, "Failed to initialize ngspice synchronization\n");
    return 1;
  }

  if (ngSpice_Circ(circuit) != 0) {
    fprintf(stderr, "Failed to load ngspice circuit\n");
    return 1;
  }

  if (clock_gettime(CLOCK_MONOTONIC, &world.wall_start) != 0) {
    perror("clock_gettime");
    return 1;
  }

  if (ngSpice_Command("bg_run") != 0) {
    fprintf(stderr, "Failed to start ngspice simulation\n");
    return 1;
  }

  // ngspice runs in its own thread; wait here until it has finished.
  const struct timespec delay = {
      .tv_sec = 0,
      .tv_nsec = 1000000,
  };

  while (!ngSpice_running())
    nanosleep(&delay, NULL);

  while (ngSpice_running())
    nanosleep(&delay, NULL);

  printf("[radio] %u messages sent, %u lost\n", world.radio_sent,
         world.radio_lost);
  return 0;
}
