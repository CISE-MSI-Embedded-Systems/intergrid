# How the Intergrid two-node simulation works

This version runs **two test benches, nodes A and B**, in one simulated
circuit. Each node has a source, a critical load, a noncritical load and a tie
line to the other node. When one node loses its source, the two nodes agree
over the (simulated) radio to close the tie line, and the node that still has
power feeds the other node's critical load.

It builds on the protection and fault-injection changes from the previous
version and on the latest code in the repository (the Arduino platform and the
macOS fixes). Read it with the source open next to it. It assumes you know
basic C (variables, `if`, loops, functions) and explains everything else as it
comes up.

| Section | File | Changed in this version? |
| --- | --- | --- |
| 1 | The big picture | Yes: two nodes, radio |
| 2 | `platform.h` | Comments only |
| 3 | `intergrid.h` | Yes: node id, tie state, peers, status |
| 4 | `intergrid.c` | Comments only |
| 5 | `measure.c` | Comments only |
| 6 | `protect.c` | Yes: rewritten around five steps |
| 7 | `gossip.c` | New: the radio protocol |
| 8 | `platforms/ngspice/platform.c` | Rewritten for two benches |
| 9-11 | Running it, results, limits | |

## 1. The big picture

There are two kinds of code in this repo, kept deliberately apart:

| Part | Files | What it is |
| --- | --- | --- |
| The **library** | `include/intergrid/*.h`, `src/*.c` | One node's brain: measure, decide, switch relays, talk to neighbors. The same code runs on the ESP32, the Raspberry Pi and (in principle) the Arduino. |
| A **platform** | `platforms/ngspice/platform.c`, `platforms/arduino/...` | A node's body. The ngspice platform is fake: a circuit simulated on your computer. |

The library never touches hardware directly. When it wants something done in
the outside world it calls a function whose name starts with `pf_` (platform).
When the outside world has news, the platform calls a function whose name
starts with `ig_` (intergrid):

```
            platform  ──►  library               library  ──►  platform
   ig_on_sample(volts, amps)                pf_set_relay(index, on/off)
   ig_on_radio_rx(bytes)                    pf_radio_broadcast(bytes)
   ig_on_config(bytes)                      pf_printf(text)
```

**What is new:** the ngspice platform now runs *two* copies of the library,
one per bench, in one program. Each copy has its own `Pf` (its own relays),
and the two talk only through `pf_radio_broadcast` and `ig_on_radio_rx`,
exactly as two real boards would over LoRa. Neither copy can peek at the
other's memory.

```
      Node A (library copy 1)                     Node B (library copy 2)
  source ─[S0]─ bus ─[S1]─ load 1 (critical)  source ─[S0]─ bus ─[S1]─ load 1
                    ─[S2]─ load 2                           ─[S2]─ load 2
                    ─[S3]──────────── tie line ──────────[S3]─
               ▲                                                 ▲
               └──────────── simulated radio (60 ms) ────────────┘
```

The tie line has a relay at each end. Power flows through it only when *both*
ends are closed, and each node controls only its own end. That is why the two
nodes must agree before anything happens.

One simulated millisecond looks like this:

1. ngspice solves the circuit for the next millisecond.
2. The platform delivers any radio messages whose 60 ms flight time is over
   (`radio_deliver` → `ig_on_radio_rx` on the receiving node).
3. The platform gives each node its new voltages and currents
   (`ig_on_sample`).
4. Each node updates its RMS values, runs its protection logic, decides its
   relays and, if its situation changed, broadcasts a status message.
5. Before the next step, ngspice reads the relay positions back
   (`get_vsrc_data`), so the decisions change the circuit.

## 2. `include/intergrid/platform.h`: what the library may ask for

**No code changes in this version** (only comments). It declares the three
things the library may ask the platform to do:

```c
void pf_radio_broadcast(Pf *pf, const uint8_t *data, uint8_t len);
void pf_set_relay(Pf *pf, uint8_t index, PfRelayState relay_state);
void pf_printf(Pf *pf, const char *fmt, ...);
```

`typedef struct Pf Pf;` says "a type called `Pf` exists" without saying what is
inside it. The library only ever holds a *pointer* to a `Pf` and hands it back
to the platform. Each platform defines its own contents (sockets and ngspice
values here; GPIO pins on an ESP32). This is how the library stays
hardware-free. `PfRelayState` is an `enum`, a list of named numbers:
`PF_RELAY_CONNECTED` is clearer than writing `1`.

Because this file did not change, the Arduino platform added in the latest
repository code works with this version as it is.

## 3. `include/intergrid/intergrid.h`: the node's data

```c
#define IG_CONFIG_LINES_MAX 16
#define IG_RMS_WINDOW_SAMPLES 100
```

`#define` makes a named constant. A node handles at most 16 lines. RMS is
computed over the last 100 samples; at one sample per millisecond that is
100 ms, exactly six cycles of 60 Hz.

A **line** is one switched connection on the node: a source, a load, or a tie
to a neighbor.

```c
typedef struct { float min_volts; float max_volts; float max_amps; } IgLineConfigSource;
typedef struct { float max_amps; uint8_t priority; } IgLineConfigLoad;
```

A `struct` groups related values. A source is healthy when its voltage is
between `min_volts` and `max_volts`, and can supply `max_amps`. A load is
allowed to draw `max_amps`.

**New: `priority`.** Lower number means more important. The critical load is
priority 0. Before, importance was just "whichever comes first in the list".

```c
typedef struct {
  IgLineConfigType type;
  union {
    IgLineConfigSource source;
    IgLineConfigLoad load;
    IgLineConfigTie tie;
  };
} IgLineConfig;
```

A `union` stores *one* of its members in the same memory. A line is a source
*or* a load *or* a tie, never two at once, and `type` says which one to read.

```c
typedef struct {
  float volts_hysteresis;
  float source_ok_s;
  float overcurrent_margin;
  float overcurrent_trip_s;
  float lockout_s;
  uint8_t max_trips;
} IgProtectConfig;
```

**New.** The tuning knobs of the protection logic. Section 6 explains each.
Their default values are the `IG_PROTECT_DEFAULT_...` constants right below.

```c
typedef struct {
  double samples[IG_RMS_WINDOW_SAMPLES];
  double sum_squared;
  int index;
  int count;
} IgRmsSamples;
```

The memory for one running RMS: the last 100 samples, the sum of their
squares, where the next sample goes (`index`), and how many are stored so far
(`count`).

```c
typedef struct {
  ...
  float lines_amps_rms[IG_CONFIG_LINES_MAX];
  float lines_volts_rms[IG_CONFIG_LINES_MAX];
  bool lines_ready[IG_CONFIG_LINES_MAX];
  uint8_t lines_len;
} IgMeasurements;
```

The latest RMS voltage and current of every line.

**New: `lines_ready`.** True once the 100-sample window is full. Before that,
the RMS is computed from a partial window and is wrong (in the first 20 ms the
"RMS" of a healthy 12 V source reads anything from 0 to 12 V). The old code
decided on those values, which made the relays flap at startup.

```c
typedef enum {
  IG_LINE_STATE_OFF,
  IG_LINE_STATE_ON,
  IG_LINE_STATE_TRIPPED,
  IG_LINE_STATE_LOCKED_OUT,
} IgLineState;

typedef struct {
  IgLineState state;
  double good_since;
  double on_since;
  double over_since;
  double lockout_until;
  uint8_t trips;
} IgLineProtect;
```

**New, and the heart of the fix.** The old protection logic had no memory: on
every sample it looked only at the current measurements. Memory is what stops
chatter. For each line the node now remembers what state it is in and when
things started. A time of `-1` means "this timer is not running".

```c
typedef struct {
  IgConfig config;
  IgMeasurements measurements;
  IgLineProtect protect[IG_CONFIG_LINES_MAX];
  double time;
} Ig;
```

Everything one node knows, in one struct. `time` (new) is the time of the
latest sample; the timers above are compared against it.

The five `ig_...` declarations at the bottom are the functions the platform
may call.

### What is new in `intergrid.h` for two nodes

```c
#define IG_PRIORITY_LEVELS 4
#define IG_PEERS_MAX 8
#define IG_TIES_MAX 4
#define IG_STATUS_PERIOD_S 0.2
#define IG_PEER_TIMEOUT_S 1.0
#define IG_GOSSIP_TTL 3
#define IG_MSG_MAX_LEN 64
```

- Priorities now run from 0 to 3. A load with a higher number is treated as 3.
- A node can track up to 8 neighbors ("peers") and up to 4 tie lines.
- Every node sends a status message at least every 0.2 s. That message doubles
  as a **heartbeat**: a peer not heard from for 1 s is considered gone.
- A message may be forwarded at most 3 times (its **TTL**, time to live), so
  it can reach nodes out of the sender's radio range but cannot circle forever.
- No message is longer than 64 bytes, well under LoRa's ~255-byte limit.

```c
typedef struct {
  uint32_t node_id;
  IgLineConfig lines[IG_CONFIG_LINES_MAX];
  ...
} IgConfig;
```

**New: `node_id`.** Every node needs a different, nonzero number so the
others know who sent what. A tie line's config already had a `node_id`: the
node at the *other* end. A is node 1 and its tie names node 2; B is the
opposite.

```c
typedef enum {
  IG_TIE_IDLE,
  IG_TIE_OFFERED,
  IG_TIE_SUPPLYING,
  IG_TIE_RECEIVING,
} IgTieRole;
```

**New.** What a tie line is doing. *Idle*: relay open. *Offered*: we told the
neighbor it can have power, but our relay stays open until it confirms.
*Supplying*: we feed the neighbor. *Receiving*: the neighbor feeds us. Section
6 explains why the "offered" step exists. `IgLineProtect` gained two fields to
hold a tie's role and the amps involved.

```c
typedef struct {
  bool used;
  bool fresh;
  uint32_t node_id;
  uint16_t seq;
  double last_rx;
  bool source_ok;
  uint16_t demand_ma[IG_PRIORITY_LEVELS];
  uint16_t grant_to_us_ma;
  bool receiving_from_us;
} IgPeer;
```

**New.** Everything this node knows about one neighbor, copied from that
neighbor's latest status message:

- `fresh`: we heard from it in the last second.
- `seq` and `last_rx`: the newest message's sequence number and arrival time.
- `source_ok`: it has a healthy source of its own.
- `demand_ma`: how much load it cannot feed itself, per priority level, in
  milliamps. Milliamps fit in a 2-byte whole number, which is smaller and more
  portable over the radio than a `float`.
- `grant_to_us_ma`: how much it offers to feed us.
- `receiving_from_us`: it closed its end of the tie to take our power.

```c
typedef struct {
  bool source_ok;
  uint16_t demand_ma[IG_PRIORITY_LEVELS];
  uint8_t grants_len;
  uint32_t grant_node_id[IG_TIES_MAX];
  uint16_t grant_ma[IG_TIES_MAX];
  uint8_t accepts_len;
  uint32_t accept_node_id[IG_TIES_MAX];
} IgStatus;
```

**New.** Our own status message, before it is turned into bytes: whether we
have a source, our demand, the offers ("grants") we make to neighbors, and the
offers we took ("accepts"). The node keeps two copies, `status` (what is true
now) and `status_sent` (what it last told the others), so it can send a message
the moment anything changes.

The `Ig` struct gained the peer table, our sequence counter, the time the next
periodic message is due, the two status copies, and `source_pending`, which
section 6 explains.

## 4. `src/intergrid.c`: starting a node

```c
void ig_init(Ig *ig, const IgConfig *config) {
  memset(ig, 0, sizeof(*ig));
  ig->config = *config;
```

`Ig *ig` is a pointer: the address of a node struct owned by the caller.
`ig->config` means "the `config` field of the struct that `ig` points to".
`memset` fills the whole struct with zeros, then the caller's config is copied
in.

```c
  IgProtectConfig *pc = &ig->config.protect;
  if (pc->volts_hysteresis == 0 && ... && pc->max_trips == 0) {
    pc->volts_hysteresis = IG_PROTECT_DEFAULT_VOLTS_HYSTERESIS;
    ...
  }
```

If the caller left every protection knob at zero, fill in the defaults. This
keeps existing configs working without change.

```c
  for (int i = 0; i < IG_CONFIG_LINES_MAX; i += 1) {
    ig->protect[i].state = IG_LINE_STATE_OFF;
    ig->protect[i].good_since = -1.0;
    ...
  }
```

Every line starts with its relay open and no timers running.

## 5. `src/measure.c`: turning samples into RMS

A 12 V AC source swings between +17 V and -17 V sixty times a second, so a
single sample tells you almost nothing. **RMS** (root mean square) is the
standard way to give AC one steady number: square every sample, average the
squares, take the square root. For a healthy source it gives 12 V.

```c
static inline double rms_update(IgRmsSamples *rms, double sample) {
```

`static` means only this file can use the function. It takes one line's RMS
memory and one new sample, and returns the new RMS.

```c
  if (rms->count == IG_RMS_WINDOW_SAMPLES) {
    double old = rms->samples[rms->index];
    rms->sum_squared -= old * old;
  } else {
    rms->count++;
  }
```

If the window is already full, the slot we are about to overwrite holds the
oldest sample: remove its square from the sum. If the window is still filling,
just count one more.

```c
  rms->samples[rms->index] = sample;
  rms->sum_squared += sample * sample;
  rms->index = (rms->index + 1) % IG_RMS_WINDOW_SAMPLES;
```

Store the new sample, add its square, and move to the next slot. `%` is the
remainder: after slot 99 comes slot 0 again. This is a *ring buffer*. The
trick saves work: one subtraction and one addition per sample instead of
re-adding 100 squares.

```c
  if (rms->index == 0) {
    double sum = 0.0;
    for (int i = 0; i < rms->count; i += 1)
      sum += rms->samples[i] * rms->samples[i];
    rms->sum_squared = sum;
  }
```

**New.** Computers store decimals with tiny rounding errors. Adding and
subtracting millions of times lets those errors pile up. Once per trip around
the ring (every 100 samples) we rebuild the sum from scratch, so the error can
never grow.

```c
  if (rms->sum_squared < 0.0)
    rms->sum_squared = 0.0;
  return sqrt(rms->sum_squared / (double)rms->count);
```

**New guard:** rounding could leave the sum a hair below zero, and the square
root of a negative number is not a number. Then: mean of the squares, square
root. That is the RMS.

```c
void ig_on_sample(Ig *ig, Pf *pf, double time, const float *buf_volts,
                  const float *buf_amps, uint8_t len) {
  if (len > IG_CONFIG_LINES_MAX)
    len = IG_CONFIG_LINES_MAX;
  ig->time = time;
```

The platform calls this once per sample with one voltage and one current per
line. **New:** `len` is capped so a bad caller cannot write past the arrays,
and the sample's time is remembered.

```c
  for (int i = 0; i < len; i += 1) {
    m->lines_volts_rms[i] = rms_update(&m->lines_volts_rms_samples[i], buf_volts[i]);
    m->lines_amps_rms[i]  = rms_update(&m->lines_amps_rms_samples[i], buf_amps[i]);
    m->lines_ready[i] = m->lines_volts_rms_samples[i].count == IG_RMS_WINDOW_SAMPLES;
  }
  m->lines_len = len;
  ig_on_protect(ig, pf);
```

Update both RMS values of every line, mark the line ready once its window is
full, then run the protection logic on the fresh numbers.

## 6. `src/protect.c`: deciding what the relays do

`ig_on_protect` runs after every sample and after every radio message. It is
five steps in a fixed order, and then a status message:

```c
void ig_on_protect(Ig *ig, Pf *pf) {
  ig_gossip_update_peers(ig, pf);

  const float own_amps = protect_sources(ig, pf);
  const bool have_source = own_amps > 0;

  compute_demand(ig, own_amps);
  const float received_amps = tie_receive(ig, have_source);
  protect_loads(ig, pf, own_amps + received_amps, have_source);
  protect_ties(ig, pf);

  ig->status.source_ok = have_source;
  ig_gossip_send_status(ig, pf);
}
```

In words: forget neighbors that went quiet; check our sources; work out what
we cannot power ourselves; see what neighbors offer us; share the available
amps among our loads and the neighbors' requests; set the tie relays; and tell
everyone if anything changed.

At the top of the file, `report` prints one line, such as
`[A] [protect] t=   2.0073s SOURCE_LOST     line0  11.4896`, whenever the logic
*changes* something. `%9.4f` means "a decimal number, 9 characters wide, 4
decimals"; `%-15s` pads text to 15 characters so the columns line up.
`amps_to_ma` converts amps to whole milliamps for the radio, clamped to what
fits in 2 bytes. `load_level` returns a load's priority, capped at 3.

### Step 1: `protect_sources`

The same logic as the previous version, with one addition.

A source we currently trust is declared **lost** the moment its RMS voltage
leaves its range:

```c
    if (st->state == IG_LINE_STATE_ON) {
      if (!ready || volts < min || volts > max) {
        st->state = IG_LINE_STATE_OFF;
        st->good_since = -1.0;
        report(pf, now, "SOURCE_LOST", i, volts);
      }
    }
```

Coming back is deliberately harder: the voltage must return 0.3 V *inside* the
range (**hysteresis**) and stay there for 0.2 s (a **timer**: `good_since`
records when it came back, `-1` means "not running").

**New: the restore sequence.**

```c
        if (now - st->good_since >= pc->source_ok_s) {
          if (tie_receiving(ig)) {
            ig->source_pending = true;
          } else {
            st->state = IG_LINE_STATE_ON;
            report(pf, now, "SOURCE_RESTORED", i, volts);
          }
        }
```

Imagine A is being fed by B through the tie, and A's own source comes back. If
A simply closed its source relay, two live sources would be connected through
the tie. With real equipment that is dangerous unless they are synchronized.
So A first raises `source_pending`. That makes step 3 drop the tie, step 5 open
the tie relay, and only on the *next* sample (1 ms later) does
`tie_receiving` return false and the source reconnect. Engineers call this
**break-before-make**. The cost is that A's critical load is off for 1 ms.

`tie_receiving` simply checks whether any tie line is in the receiving role.

### Step 2: `compute_demand`

```c
  for (int level = 0; level < IG_PRIORITY_LEVELS; level += 1) {
    for (int i = 0; i < ig->config.lines_len; i += 1) {
      ...
      if (state == IG_LINE_STATE_TRIPPED || state == IG_LINE_STATE_LOCKED_OUT)
        continue;
      if (line->load.max_amps <= remaining)
        remaining -= line->load.max_amps;
      else
        demand[level] += line->load.max_amps;
    }
  }
```

A dry run: hand out *only our own* supply to our loads in priority order (all
priority-0 loads first, then priority 1, and so on), without touching any
relay. Whatever does not fit is added to `demand` at its priority level. That
is what we ask neighbors for. Faulty loads (tripped or locked out) are not
asked for.

A subtle point: the demand is computed as if the tie did not exist. When A is
already being fed through the tie, its loads are on, but its demand stays the
same. If A instead reported "I'm fine now", B would stop helping, A's loads
would go off, A would ask again, and the tie would flap on and off forever.

### Step 3: `tie_receive`

```c
    if (!have_source && !ig->source_pending && peer && peer->fresh &&
        peer->source_ok && peer->grant_to_us_ma > 0) {
      amps = peer->grant_to_us_ma / 1000.0f;
      if (amps > line->tie.max_amps)
        amps = line->tie.max_amps;
    }
```

We take a neighbor's offer only if all of this is true: we have no source of
our own, we are not about to reconnect one, the neighbor is alive (`fresh`),
it has a source, and it offers us something. The amount is capped at what the
tie line may carry. If so, the tie's role becomes **receiving** and the amps
are added to our budget. `&&` means "and"; the line goes false as soon as one
condition is false.

### Step 4: `protect_loads`

First, every load goes through `load_healthy`, which is the overcurrent logic
from the previous version: a load over its limit by 10% for 50 ms **trips**
and is held off for 5 s; after three trips in a row it is **locked out**. A
tripped or locked-out load stays disconnected and uses none of the budget.

Then the budget is handed out, one priority level at a time:

```c
  for (int level = 0; level < IG_PRIORITY_LEVELS; level += 1) {
    // Our own loads at this level.
    ...
    // Neighbors' requests at this level.
    ...
  }
```

**Our own loads at this level:** if a load fits in what is left, connect it and
subtract its share; if not, **shed** it. This replaces the insertion sort from
the previous version: looping over the levels visits the loads in priority
order just as well, and it lets neighbors' requests slot in between.

**Neighbors' requests at this level:**

```c
      const IgPeer *peer = tie_needy_peer(ig, i, have_source);
      ...
      const float want = peer->demand_ma[level] / 1000.0f;
      if (want <= remaining_amps &&
          granted[i] + want <= ig->config.lines[i].tie.max_amps) {
        granted[i] += want;
        remaining_amps -= want;
      }
```

`tie_needy_peer` returns the neighbor on a tie line only if we have a source
and the neighbor is alive and has none. Its request at this level is granted
whole if it fits in both our remaining amps and the tie's limit, otherwise
not at all.

This ordering is the poster's hospital scenario. Each bench has a 1.5 A
source and two 0.5 A loads. When A loses its source:

| Level | Who | Amps | B's remaining |
| --- | --- | --- | --- |
| 0 | B's critical load | 0.5 | 1.0 |
| 0 | A's critical load (request) | 0.5 | 0.5 |
| 1 | B's noncritical load | 0.5 | 0.0 |
| 1 | A's noncritical load (request) | 0.5 | does not fit |

A's critical load is fed before B's noncritical one, and at the same level a
node's own load comes first.

Finally the grants are written into our status:

```c
      const IgPeer *peer = ig_peer_find(ig, ig->config.lines[i].tie.node_id);
      st->tie_role = peer && peer->receiving_from_us ? IG_TIE_SUPPLYING
                                                     : IG_TIE_OFFERED;
```

**This is the safety handshake.** We do not close our end of the tie just
because we offered power. We wait until the neighbor's status says it took the
offer and closed its end. The neighbor closes its end only while it has no
source (step 3). So a closed tie always has a live source at one end and none
at the other. An earlier draft let the supplier close straight away; at
start-up both nodes briefly saw each other as sourceless, both closed their
ends, and the two live sources were tied together for 59 ms. The handshake
removed that.

`a ? b : c` means "if a then b else c".

### Step 5: `protect_ties`

Each tie relay is closed when its role is supplying or receiving, and open
otherwise (idle or merely offered). Each change is reported as
`TIE_SUPPLYING`, `TIE_RECEIVING` or `TIE_OPENED`. The same loop lists the ties
we receive on in our status (`accepts`), which is how the neighbor learns it
may close its end.

### Putting the steps together: A loses its source

| Time | Node | What happens |
| --- | --- | --- |
| 2.000 s | – | A's source dies (scenario) |
| 2.007 s | A | RMS drops below 11.5 V: `SOURCE_LOST`, both loads shed. Status sent: no source, demand 0.5 A at level 0 and 0.5 A at level 1 |
| 2.067 s | B | Message arrives (60 ms radio). B offers 0.5 A. Status sent: grant 0.5 A to A |
| 2.126 s | A | Offer arrives. A closes its tie end (`TIE_RECEIVING`) and its critical load relay. Status sent: accepting B |
| 2.186 s | B | Accept arrives. B closes its end (`TIE_SUPPLYING`). Power flows: A's critical load is on |

So A's critical load is back 186 ms after the fault, three radio trips of 60 ms
plus 7 ms of detection. A's noncritical load stays off.

## 7. `src/gossip.c`: the radio protocol

The old file just re-broadcast whatever it heard. With two nodes that would
never stop: A sends, B repeats it, A repeats it back, forever. This file now
implements a small **gossip** protocol: every node periodically tells
everyone its status, and passes on what it hears so it spreads across the
network.

### The message

The comment at the top of the file is the format, byte by byte:

```
offset  size  field
0       1     version
1       1     type (status)
2       4     origin node id
6       2     sequence number
8       1     ttl
9       1     flags: bit 0 = origin has a healthy source
10      8     demand per priority level 0..3, mA each
18      1     number of grants, n
19      6*n   grants: node id + mA offered to it
19+6n   1     number of accepts, m
20+6n   4*m   accepts: id of a node whose offer we took
```

A two-node status is 20 to 30 bytes. The **version** byte lets a future format
change be detected instead of misread.

`put_u16`, `put_u32`, `get_u16` and `get_u32` write and read numbers one byte
at a time, lowest byte first (**little-endian**). Copying a whole `struct`
into the message would be shorter to write, but the ESP32, the Pi and the
Arduino lay out structs differently in memory; byte-by-byte works on all of
them. `(uint8_t)v` keeps the lowest 8 bits; `v >> 8` shifts the next 8 bits
down; `|` combines them back.

### Sequence numbers

```c
static bool seq_newer(uint16_t a, uint16_t b) {
  return (int16_t)(uint16_t)(a - b) > 0;
}
```

Every message from a node carries a number one higher than its last. A
receiver keeps the newest number per origin and ignores anything not newer.
That stops duplicates: when B forwards A's message back to A, or when a
message reaches a node by two paths. The number is 16 bits, so after 65535 it
wraps to 0. Subtracting and reading the result as a signed number handles the
wrap: 2 − 65535 is −65533, which as a signed 16-bit number is +3, "newer".

### The peer table

`ig_peer_find` looks a node up by id. `peer_find_or_add` also claims a free
slot the first time a node is heard from. `ig_gossip_update_peers` runs at the
start of every protection pass and marks a peer **lost** when it has been
silent for more than 1 s, and **found** again when it is heard from. Both are
printed (`PEER_LOST`, `PEER_FOUND`).

### Sending: `ig_gossip_send_status`

```c
  const bool changed =
      !ig->status_ever_sent || !status_equal(&ig->status, &ig->status_sent);
  if (!changed && ig->time < ig->next_status_time)
    return;
```

Send when the status changed, or when 0.2 s have passed since the last
message. Sending on change is what makes coordination fast (the 186 ms above
instead of up to a second). The periodic message is the heartbeat. The rest of
the function fills the bytes in the order of the format and calls
`pf_radio_broadcast`.

### Receiving: `ig_on_radio_rx`

1. **Check the message.** Wrong version or type, or too short for the counts
   it claims: ignore it. Never trust bytes from the radio.
2. **Drop our own messages**, echoed back by a neighbor.
3. **Find or add the peer**, and drop the message if its sequence number is
   not newer.
4. **Copy the status** into the peer table: source, demand, and only the grant
   and accept that name *us*.
5. **Forward it** with the TTL lowered by one, if the TTL allows. With two
   nodes this does nothing useful (the copy comes back to its origin and is
   dropped in step 2), but with three or more nodes in a line it lets the ends
   hear each other.
6. **Run the protection logic** right away, instead of waiting up to 1 ms for
   the next sample.

`src/config.c` is unchanged: it still does nothing.

## 8. `platforms/ngspice/platform.c`: two simulated benches

ngspice is a circuit simulator used here as a library: our program starts it,
and ngspice *calls our functions back* (**callbacks**) after each time step
and whenever it needs a value only our program knows.

| Callback | ngspice calls it... | We use it to... |
| --- | --- | --- |
| `send_char` | when it has text to print | show ngspice's messages |
| `send_data` | after every solved time step | read values, deliver radio messages, feed both nodes |
| `get_vsrc_data` | when it needs an `EXTERNAL` source | relays, source amplitudes, load resistances |
| `get_sync_data` | before each time step | sleep, to pace the run to real time |

### The circuit

One bench is written once as a macro, `BENCH(X)`, where `X` is the node
letter, and used twice: `BENCH("a")` and `BENCH("b")`. In C, two string
literals side by side are joined into one, so `"VS" X "0"` with `X` = `"a"`
becomes `"VSa0"`. The macro expands to a list of netlist lines:

```
VAMPa amp_a 0 DC 0 EXTERNAL
BSa srcraw_a 0 V = V(amp_a) * sin(376.99111843 * time)
VSa0 srcraw_a src_a DC 0
```

The source: a 60 Hz sine (376.99 = 2π × 60) whose amplitude our program sets
through `VAMPa`, so a scenario can make it sag or die. `VSa0` is a 0-volt
source in series that works as an ammeter, because SPICE reports the current
through every voltage source.

```
VCTRLa0..3   relay coil voltages, set by our program (5 V = closed)
Sa0 src_a  bus_a    ...   source relay
Sa1 bus_a  load_a1  ...   load 1 relay
Sa2 bus_a  load_a2  ...   load 2 relay
Sa3 bus_a  tie_a    ...   tie relay
```

Four relays per bench, matching the four SSR channels on the real bench and
the four relay pins (2 to 5) of the Arduino platform.

```
VRESa1 r_a1 0 DC 0 EXTERNAL
BLa1 load_a1 sense_a1 I = V(load_a1)/V(r_a1)
VSa1 sense_a1 0 DC 0
```

Each load follows Ohm's law, I = V / R, with R set by our program, so a
scenario can overload it.

```
VSa3 tie_a tie_mid DC 0
```

The tie: A's tie relay leads to `tie_a`, then through ammeter `VSa3` to
`tie_mid`, the middle of the tie line. B's side is the mirror image. Current
flows from bus A to bus B only if both `Sa3` and `Sb3` are closed.

### Scenarios

Same format as before, `<time_s> <target> <value>`, with node-specific targets:

| Target | Value |
| --- | --- |
| `a.source`, `b.source` | fraction of the normal voltage (1 = healthy, 0 = dead) |
| `a.load1`, `a.load2`, `b.load1`, `b.load2` | resistance in ohms (24 = normal 0.5 A) |
| `radio` | fraction of messages lost (0 = perfect, 1 = link down) |

`scenario_load` reads the file and rejects bad lines with the file name and
line number. `scenario_value` answers "what is this target's value at this
time?" by keeping the most recent event at or before that time, so it is
correct even when ngspice retries an earlier time step.

### The state: `struct Pf` and `world`

```c
struct Pf {
  int index;
  char name;
  Ig ig;
  PfRelayState relays[NODE_LINES];
  double volts[NODE_LINES];
  double amps[NODE_LINES];
};
```

One per node: its name, its own copy of the library (`Ig ig`), its four relays
and its latest raw readings. The library only ever receives a pointer to its
own node's `Pf`.

`world` holds what both nodes share: the two nodes, the scenario, the clock,
and the radio queue. It is `static`, meaning it lives for the whole program
and is visible only in this file. ngspice's callbacks reach it directly, so
they no longer need the `user` pointer.

### The simulated radio

```c
void pf_radio_broadcast(Pf *pf, const uint8_t *data, uint8_t len) {
  const double loss = scenario_value(&world.scenario, SC_RADIO, world.time, 0);
  for (int to = 0; to < NODES; to += 1) {
    if (to == pf->index) continue;
    world.radio_sent += 1;
    if (random_unit() < loss) { world.radio_lost += 1; continue; }
    ...
    m->deliver_at = world.time + RADIO_LATENCY_S;
```

A broadcast puts a copy for every *other* node into the queue, to be delivered
60 ms later. With a loss fraction of 0.5, each copy has a 50% chance of
vanishing. `random_unit` is a tiny pseudo-random generator (**xorshift**)
with a fixed starting value, so a lossy run loses the same messages every time
and results can be reproduced.

`radio_deliver`, called once per sample, first moves all due messages out of
the queue and only then hands them to their nodes. The order matters:
receiving a message can make a node send one, which goes into the queue, and
the loop must not trip over the queue changing under it.

The UDP multicast socket of the previous versions is gone. It could only link
separate programs, and both benches have to share one circuit, so they now
live in one program.

### `send_data`: the main loop body

1. Copy each value ngspice reports into the right node and line, using the
   `probes` table (vector name → node, line, volts or amps). `strcmp` returns
   0 when two strings are equal.
2. Print each scenario event the first time simulated time passes it.
3. Keep one sample per millisecond and skip ngspice's extra in-between steps,
   as before.
4. Deliver due radio messages.
5. Give each node its four voltages and currents (`ig_on_sample`).
6. Once per simulated second print a `[grid]` line with both nodes' RMS values
   and relay states. (The earlier versions printed a status line on every
   step.)

### `get_vsrc_data`: reaching into the circuit

ngspice gives the source's name in lowercase. `"vctrla0"` is relay 0 of node
`a`: `name[5] - 'a'` turns the letter into 0 or 1, and `name[6] - '0'` turns
the digit into a number. The answer is 5 V for a closed relay, 0 V for open.
`"vampa"` and `"vresa1"` work the same way and read the scenario.

### `main`

1. Read `--scenario FILE` if given.
2. Configure both nodes with `bench_config`: one 1.5 A source (11.5 to 13.5 V),
   a 0.5 A critical load (priority 0), a 0.5 A noncritical load (priority 1),
   and a 1 A tie line naming the other node. A is node 1, B is node 2.
3. Start ngspice, run the circuit in a background thread, and wait until it
   finishes.
4. Print how many radio messages were sent and lost.

The real-time pacing in `get_sync_data` is the macOS-compatible version from
the latest repository code.

## 9. How to run it

```
mkdir -p ./build && cd ./build
cmake .. && make ngspice_platform
./ngspice_platform                                    # both nodes healthy
./ngspice_platform --scenario ../scenarios/a_outage.txt
```

If your CMake is older than 4.3, build directly instead:

```
gcc -std=c11 -Iinclude src/*.c platforms/ngspice/platform.c -lngspice -lm -o ngspice_platform
```

The program runs in real time for an hour; stop it with Ctrl+C. Every line a
node prints starts with `[A]` or `[B]`.

| Scenario | What happens |
| --- | --- |
| `a_outage` | A's source dies at 2 s and returns at 6 s |
| `b_outage` | The same for B |
| `both_outage` | Both die at 2 s; A returns at 4 s, B at 7 s |
| `radio_down` | A loses its source, then the radio fails from 4 s to 7 s |
| `lossy_radio` | A loses its source while half of all radio messages are lost |
| `a_undervoltage` | A's source sags to 85% from 2 s to 6 s |
| `a_overload` | A's load 1 draws 0.6 A from 2 s |
| `a_intermittent` | A's source drops out three times for 0.3 s |

## 10. Results

Each scenario was run for 12 simulated seconds on a test copy with the
real-time sleep turned off. Times are from the printed events. In no run were
both sources ever tied together (both source relays and both tie relays
closed at once); the test copy checked that on every millisecond.

| Scenario | Fault detected | Critical load fed again | Notes |
| --- | --- | --- | --- |
| No faults | – | – | Both nodes connect at 0.3 s; the tie is never used |
| `a_outage` | 7 ms | 186 ms after the fault | A's noncritical load stays off; B's loads never move. Source back at 6 s: tie opens, A runs alone 1 ms later |
| `b_outage` | 7 ms | 186 ms | Mirror image of `a_outage` |
| `a_undervoltage` | 29 ms | 208 ms | Same sequence; the sag just takes longer to detect |
| `a_intermittent` | 7 ms each | 186 ms each | Three dropouts, three tie-ins, three clean returns |
| `a_overload` | 98 ms (trip) | – | Only A's load 1 trips; no tie, B unaffected |
| `both_outage` | 7 ms | 416 ms after A's return | Nobody can help while both are dark; once A is back it feeds B's critical load |
| `radio_down` | – | – | Link lost at 4.0 s; A gives up on B at 4.93 s, B on A at 4.99 s, both open the tie. A's critical load is off until the link returns at 7 s and the tie closes again at 7.31 s |
| `lossy_radio` | 7 ms | 386 ms | 80 of 206 messages lost. One false "peer lost" at 3.33 s took A's critical load off for 265 ms; two more cut it for 1 ms |

These are **simulation** results with ideal sensors and a radio that always
takes exactly 60 ms. They show the coordination logic works; they are not
measurements of the physical benches.

### What the numbers say

- **186 ms** to feed a neighbor's critical load is detection (7 ms) plus three
  radio trips: request, offer, accept. That is well under the poster's 1 s
  target. The radio dominates, so a slower LoRa setting (higher spreading
  factor) would add directly to it.
- **Losing the radio is handled safely**: both ends open the tie within about
  a second instead of feeding a neighbor they can no longer talk to.
- **A lossy radio causes false alarms.** With a 0.2 s heartbeat and a 1 s
  timeout, a peer is declared lost after 5 missed messages in a row. At 50%
  loss that happens now and then. A longer timeout or a faster heartbeat trades
  this against how fast a real failure is noticed.

## 11. Limits, and what comes next

- **Exactly two nodes in the simulator.** The library is written for more
  (peer table, forwarding, several ties), but the circuit and the radio model
  have two benches and every message reaches the other node directly.
- **Ideal sensors** (no noise, offset or ADC resolution) and a fixed 60 ms
  radio delay.
- **No tie overcurrent protection.** The offer never exceeds the tie's 1 A
  limit, but nothing trips the tie if the current exceeds it anyway.
- **No security.** Any node can claim to have power or offer it; signed
  messages are on the Spring 2027 list.
- **A rebooted node restarts its sequence numbers at 1**, so the others ignore
  it until its numbers pass the old ones or it times out. A boot counter in the
  message would fix that.
- **The Arduino Uno cannot hold a node.** The library compiles for its chip,
  but one `Ig` takes about 14 KB on it (mostly the RMS buffers for 16 lines)
  and the Uno has 2 KB of RAM. This was already true before this change; the
  gossip part adds about 300 bytes. The ESP32 and the Pi are fine.
- The thresholds (10% margin, 50 ms, 5 s lockout, 3 trips, 0.2 s heartbeat,
  1 s timeout) are starting values, not tuned ones.
