// config.c: receiving a new configuration at run time.
//
// Not implemented yet: nodes are configured in code with ig_init(). The
// (void) casts tell the compiler the unused parameters are intentional.

#include "intergrid/intergrid.h"

void ig_on_config(Ig *ig, Pf *pf, const uint8_t *buf, uint8_t len) {
  (void)ig;
  (void)pf;
  (void)buf;
  (void)len;
  // TODO: parse it and update config
}
