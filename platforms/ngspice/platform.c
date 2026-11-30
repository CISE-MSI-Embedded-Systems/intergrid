#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <time.h>
#include <assert.h>

#include "intergrid/platform.h"
#include "intergrid/intergrid.h"

struct Pf {
  Ig ig;

  double bus_volts, source_volts, tie_volts;
  double source_relay, load1_relay, load2_relay, tie_relay;
  double source_amps, load1_amps, load2_amps, tie_amps;
};

void pf_radio_broadcast(Pf *pf, const uint8_t *data, uint8_t len) {
  // assert(pf->radio_fd >= 0);
  //
  // struct sockaddr_in addr = {
  //   .sin_family = AF_INET,
  //   .sin_port = htons(RADIO_PORT),
  //   .sin_addr.s_addr = inet_addr(RADIO_MCAST_ADDR),
  // };
  //
  // ssize_t sent =
  //   sendto(pf->radio_fd, data, len, 0, (struct sockaddr *)&addr, sizeof(addr));
  //
  // assert(sent == (ssize_t)len);
}

void pf_set_relay(Pf *pf, uint8_t index, PfRelayState relay_state) {
  assert(index < 4);

  double *index_to_relay_ptr[4] = {
    &pf->source_relay,
    &pf->load1_relay,
    &pf->load2_relay,
    &pf->tie_relay,
  };

  static float relay_to_dc[] = {
    [PF_RELAY_DISCONNECTED] = 0.f,
    [PF_RELAY_CONNECTED]    = 5.f,
  };

  *index_to_relay_ptr[index] =  relay_to_dc[relay_state];
}

void pf_printf(Pf *pf, const char *fmt, ...) {
  (void)pf;

  va_list args;
  va_start(args, fmt);
  vprintf(fmt, args);
  va_end(args);
}

#include <ngspice/sharedspice.h>

#define FPS 1200
#define FRAME_TIME (1.0 / FPS)

typedef struct {
  struct timespec start;

  Pf node_a, node_b;

  double vres1, vres2, vres3, vres4;

  double time;
  double next_frame;
} Simulation;

static void add_time(struct timespec *ts, double seconds) {
  time_t whole = (time_t)seconds;
  long ns = (long)((seconds - (double)whole) * 1000000000.0);

  ts->tv_sec += whole;
  ts->tv_nsec += ns;

  if (ts->tv_nsec >= 1000000000L) {
    ts->tv_sec++;
    ts->tv_nsec -= 1000000000L;
  }
}

static void sleep_until(const struct timespec *deadline) {
  int error;

  do {
    error = clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, deadline, NULL);
  } while (error == EINTR);

  if (error != 0)
    fprintf(stderr, "clock_nanosleep: %s\n", strerror(error));
}

static int send_char(char *message, int ident, void *user) {
  (void)ident;
  (void)user;

  fputs(message, stdout);
  fflush(stdout);

  return 0;
}

static int send_init_data(pvecinfoall data, int ident, void *user) {
  (void)data;
  (void)ident;
  (void)user;

  printf("------------------------------------------\n");
  for (int i = 0; i < data->veccount; i += 1) {
    printf("%s\n", data->vecs[i]->vecname);
  }
  printf("------------------------------------------\n");

  return 0;
}

static int send_data(pvecvaluesall data, int count, int ident, void *user) {
  (void)count;
  (void)ident;

  Simulation *sim = user;

  for (int i = 0; i < data->veccount; i++) {
    const char *name = data->vecsa[i]->name;
    double value = data->vecsa[i]->creal;

    if (strcmp(name, "time") == 0) {
      sim->time = value;
    } else if (strcmp(name, "vbusa") == 0) {
      sim->node_a.bus_volts = value;
    } else if (strcmp(name, "vbusb") == 0) {
      sim->node_b.bus_volts = value;
    } else if (strcmp(name, "v2v") == 0) {
      sim->node_a.source_volts = value;
    } else if (strcmp(name, "v3v") == 0) {
      sim->node_b.source_volts = value;
    } else if (strcmp(name, "tie_a") == 0) {
      sim->node_a.tie_volts = value;
    } else if (strcmp(name, "tie_b") == 0) {
      sim->node_b.tie_volts = value;
    } else if (strcmp(name, "v2#branch") == 0) {
      sim->node_a.source_amps = -value;
    } else if (strcmp(name, "v3#branch") == 0) {
      sim->node_b.source_amps = -value;
    } else if (strcmp(name, "vsense1#branch") == 0) {
      sim->node_a.load1_amps = -value;
    } else if (strcmp(name, "vsense2#branch") == 0) {
      sim->node_a.load2_amps = -value;
    } else if (strcmp(name, "vsense3#branch") == 0) {
      sim->node_b.load1_amps = -value;
    } else if (strcmp(name, "vsense4#branch") == 0) {
      sim->node_b.load2_amps = -value;
    } else if (strcmp(name, "v_tie#branch") == 0) {
      sim->node_a.tie_amps = -value;
      sim->node_b.tie_amps = value;
    }
  }

  float a_voltages[3] = {sim->node_a.source_volts, sim->node_a.bus_volts, sim->node_a.bus_volts};
  float a_currents[3] = {sim->node_a.source_amps, sim->node_a.load1_amps, sim->node_a.load2_amps};
  ig_on_sample(&sim->node_a.ig, &sim->node_a, sim->time, sim->node_a.bus_volts, a_voltages, a_currents, 3);

  float b_voltages[3] = {sim->node_b.source_volts, sim->node_b.bus_volts, sim->node_b.bus_volts};
  float b_currents[3] = {sim->node_b.source_amps, sim->node_b.load1_amps, sim->node_b.load2_amps};
  ig_on_sample(&sim->node_b.ig, &sim->node_b, sim->time, sim->node_b.bus_volts, b_voltages, b_currents, 3);

  if (sim->time >= sim->next_frame) {
    printf(
      "Time: %8.4f s\n"
      "  Node A | Bus: %8.4f V | Source: %8.4f V, %8.4f A\n"
      "         | Load1: %8.4f A | Load2: %8.4f A | Tie: %8.4f V, %8.4f A\n"
      "         | Relays: Source: %.1f | Load1: %.1f | Load2: %.1f | Tie: %.1f\n"
      "  Node B | Bus: %8.4f V | Source: %8.4f V, %8.4f A\n"
      "         | Load1: %8.4f A | Load2: %8.4f A | Tie: %8.4f V, %8.4f A\n"
      "         | Relays: Source: %.1f | Load1: %.1f | Load2: %.1f | Tie: %.1f\n",
      sim->time,

      sim->node_a.ig.measurements.bus_volts_rms,
      sim->node_a.ig.measurements.lines_volts_rms[0],
      sim->node_a.ig.measurements.lines_amps_rms[0],
      sim->node_a.ig.measurements.lines_amps_rms[1],
      sim->node_a.ig.measurements.lines_amps_rms[2],
      sim->node_a.ig.measurements.lines_volts_rms[4],
      sim->node_a.ig.measurements.lines_amps_rms[4],
      sim->node_a.source_relay,
      sim->node_a.load1_relay,
      sim->node_a.load2_relay,
      sim->node_a.tie_relay,

      sim->node_b.ig.measurements.bus_volts_rms,
      sim->node_b.ig.measurements.lines_volts_rms[0],
      sim->node_b.ig.measurements.lines_amps_rms[0],
      sim->node_b.ig.measurements.lines_amps_rms[1],
      sim->node_b.ig.measurements.lines_amps_rms[2],
      sim->node_b.ig.measurements.lines_volts_rms[4],
      sim->node_b.ig.measurements.lines_amps_rms[4],
      sim->node_b.source_relay,
      sim->node_b.load1_relay,
      sim->node_b.load2_relay,
      sim->node_b.tie_relay
    );

    do {
      sim->next_frame += FRAME_TIME;
    } while (sim->next_frame <= sim->time);
  }

  return 0;
}

static int sync_data(double time, double *delta, double old_delta, int redostep,
                     int ident, int loc, void *user) {
  (void)delta;
  (void)old_delta;
  (void)redostep;
  (void)ident;

  Simulation *sim = user;

  if (loc != 0 || redostep != 0)
    return 0;

  sim->time = time;

  struct timespec deadline = sim->start;
  add_time(&deadline, time);

  // sleep_until(&deadline);

  return 0;
}

static int get_vsrc_data(double *voltage, double time, char *name, int ident,
                         void *user) {
  (void)ident;

  Simulation *sim = user;

  *voltage = 0.0;

  if (strcmp(name, "vres1") == 0) {
    *voltage = sim->vres1;
  } else if (strcmp(name, "vres2") == 0) {
    *voltage = sim->vres2;
  } else if (strcmp(name, "vres3") == 0) {
    *voltage = sim->vres3;
  } else if (strcmp(name, "vres4") == 0) {
    *voltage = sim->vres4;
  } else if (strcmp(name, "vctrl1") == 0) {
    *voltage = sim->node_a.source_relay;
  } else if (strcmp(name, "vctrl2") == 0) {
    *voltage = sim->node_a.load1_relay;
  } else if (strcmp(name, "vctrl3") == 0) {
    *voltage = sim->node_a.load2_relay;
  } else if (strcmp(name, "vctrl4") == 0) {
    *voltage = sim->node_a.tie_relay;
  } else if (strcmp(name, "vctrl5") == 0) {
    *voltage = sim->node_b.source_relay;
  } else if (strcmp(name, "vctrl6") == 0) {
    *voltage = sim->node_b.load1_relay;
  } else if (strcmp(name, "vctrl7") == 0) {
    *voltage = sim->node_b.load2_relay;
  } else if (strcmp(name, "vctrl8") == 0) {
    *voltage = sim->node_b.tie_relay;
  }

  return 0;
}

const IgConfig base_config = {
  .lines =
    {
      (IgLineConfig){
        .type = IG_LINE_TYPE_SOURCE,
        .source =
          {
            .min_volts = 11.5f,
            .max_volts = 13.5f,
            .max_amps = 1.5f,
          },
      },
      (IgLineConfig){
        .type = IG_LINE_TYPE_LOAD,
        .load =
          {
            .max_amps = 0.5f,
          },
      },
      (IgLineConfig){
        .type = IG_LINE_TYPE_LOAD,
        .load =
          {
            .max_amps = 0.5f,
          },
      },
    },
  .lines_len = 3,
};

int main(void) {
  Simulation sim = {
    .node_a =
      {
        .bus_volts = 0.f, .source_volts = 0.f, .tie_volts = 0.f,
        .source_amps = 0.f, .load1_amps = 0.f, .load2_amps = 0.f, .tie_amps = 0.f,
        .source_relay = 0.f, .load1_relay = 0.f, .load2_relay = 0.f, .tie_relay = 0.f,
      },
    .node_b =
      {
        .bus_volts = 0.f, .source_volts = 0.f, .tie_volts = 0.f,
        .source_amps = 0.f, .load1_amps = 0.f, .load2_amps = 0.f, .tie_amps = 0.f,
        .source_relay = 0.f, .load1_relay = 0.f, .load2_relay = 0.f, .tie_relay = 0.f,
      },
    .vres1 = 24.f,
    .vres2 = 24.f,
    .vres3 = 24.f,
    .vres4 = 24.f,
    .next_frame = FRAME_TIME,
  };

  IgConfig config_a = base_config;
  config_a.node_id = 1;
  IgConfig config_b = base_config;
  config_a.node_id = 2;

  config_a.lines[config_a.lines_len++] = (IgLineConfig){
    .type = IG_LINE_TYPE_TIE,
    .tie = (IgLineConfigTie){
      .min_volts = 11.5f,
      .max_volts = 13.5f,
      .max_amps = 0.5f,
      .node_id = config_b.node_id,
    },
  };

  config_b.lines[config_b.lines_len++] = (IgLineConfig){
    .type = IG_LINE_TYPE_TIE,
    .tie = (IgLineConfigTie){
      .min_volts = 11.5f,
      .max_volts = 13.5f,
      .max_amps = 0.5f,
      .node_id = config_a.node_id,
    },
  };

  ig_init(&sim.node_a.ig, &config_a);
  ig_init(&sim.node_b.ig, &config_b);

  ngSpice_Init(send_char, NULL, NULL, send_data, send_init_data, NULL, &sim);

  ngSpice_Init_Sync(get_vsrc_data, NULL, sync_data, NULL, &sim);
  char *circuit[] = {
    "Intergrid power grid",

    ".model SW SW(Vt=2.5 Ron=0.01 Roff=1G Vh=0)",

    "VCTRL1 ctrl1 0 DC 0 EXTERNAL",
    "VCTRL2 ctrl2 0 DC 0 EXTERNAL",
    "VCTRL3 ctrl3 0 DC 0 EXTERNAL",
    "VCTRL4 ctrl4 0 DC 0 EXTERNAL",
    "VCTRL5 ctrl5 0 DC 0 EXTERNAL",
    "VCTRL6 ctrl6 0 DC 0 EXTERNAL",
    "VCTRL7 ctrl7 0 DC 0 EXTERNAL",
    "VCTRL8 ctrl8 0 DC 0 EXTERNAL",

    "VRES1 ctrl_r1 0 DC 0 EXTERNAL",
    "VRES2 ctrl_r2 0 DC 0 EXTERNAL",
    "VRES3 ctrl_r3 0 DC 0 EXTERNAL",
    "VRES4 ctrl_r4 0 DC 0 EXTERNAL",

    "S1 VBUSA V2V ctrl1 0 SW",
    "S2 VBUSA r1  ctrl2 0 SW",
    "S3 VBUSA r2  ctrl3 0 SW",
    "S4 VBUSA tie_a ctrl4 0 SW",
    "S5 VBUSB V3V ctrl5 0 SW",
    "S6 VBUSB r3  ctrl6 0 SW",
    "S7 VBUSB r4  ctrl7 0 SW",
    "S8 tie_b VBUSB ctrl8 0 SW",

    "V_TIE tie_a tie_b DC 0",

    "B_R1 r1 sense1 I=V(r1,NEUT)/V(ctrl_r1)",
    "B_R2 r2 sense2 I=V(r2,NEUT)/V(ctrl_r2)",
    "B_R3 r3 sense3 I=V(r3,NEUT)/V(ctrl_r3)",
    "B_R4 r4 sense4 I=V(r4,NEUT)/V(ctrl_r4)",

    "VSENSE1 sense1 NEUT DC 0",
    "VSENSE2 sense2 NEUT DC 0",
    "VSENSE3 sense3 NEUT DC 0",
    "VSENSE4 sense4 NEUT DC 0",

    "V1 +5V 0 DC 5",
    "V2 V2V NEUT SIN(0 16.97056275 60)",
    "V3 V3V NEUT SIN(0 16.97056275 60)",

    "RNEUT NEUT 0 1G",

    ".save v(VBUSA) v(VBUSB) v(V2V) v(V3V) v(tie_a) v(tie_b)",
    ".save i(V2) i(V3) i(V_TIE)",
    ".save i(VSENSE1) i(VSENSE2) i(VSENSE3) i(VSENSE4)",
    
    ".tran 500u 60s",
    ".end",
    NULL,
  };

  if (ngSpice_Circ(circuit) != 0)
    return 1;

  clock_gettime(CLOCK_MONOTONIC, &sim.start);

  ngSpice_Command("run");

  printf("\nSimulation finished.\n");
  printf("Final time: %.9f s\n", sim.time);

  ngSpice_Command("quit");

  return 0;
}
