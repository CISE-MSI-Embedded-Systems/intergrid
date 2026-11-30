// gossip.c: how nodes talk to each other over the radio.
//
// Every node broadcasts a short status message: whether it has a healthy
// source, how much load it cannot feed, what it offers to neighbors and which
// offers it took. It sends one whenever that changes, and at least every
// IG_STATUS_PERIOD_S as a heartbeat. Receivers keep a table of what each peer
// said, drop duplicates using sequence numbers, and forward messages a limited
// number of times (TTL) so they reach nodes out of the sender's radio range.

#include "intergrid/intergrid.h"
#include "intergrid/platform.h"

#include <string.h>

// ---------------------------------------------------------------------------
// Wire format of a status message. Multi-byte numbers are little-endian, so
// every platform (ESP32, Pi, Arduino, PC) reads them the same way.
//
//   offset  size  field
//   0       1     version (IG_MSG_VERSION)
//   1       1     type (IG_MSG_STATUS)
//   2       4     origin node id: the node that wrote the message
//   6       2     sequence number, +1 per message from that origin
//   8       1     ttl: how many more times the message may be forwarded
//   9       1     flags: bit 0 = origin has a healthy source
//   10      8     demand per priority level 0..3, mA each (2 bytes x 4)
//   18      1     number of grants that follow, n (0..IG_TIES_MAX)
//   19      6*n   grants: node id (4 bytes) + mA offered to it (2 bytes)
//   19+6n   1     number of accepts that follow, m (0..IG_TIES_MAX)
//   20+6n   4*m   accepts: id of a node whose offer we took (we closed our
//                 end of the tie to it)
// ---------------------------------------------------------------------------

#define IG_MSG_VERSION 1
#define IG_MSG_STATUS 1
#define IG_MSG_HEADER_LEN 19
#define IG_MSG_GRANT_LEN 6
#define IG_MSG_ACCEPT_LEN 4
#define IG_MSG_TTL_OFFSET 8

// Write / read numbers one byte at a time, lowest byte first. Copying whole
// structs would be shorter, but each board lays out memory differently.
static void put_u16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}

static uint16_t get_u16(const uint8_t *p) {
  return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t get_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}

// Is sequence number `a` newer than `b`? Works across the wrap from 65535 to 0
// by looking at the signed difference.
static bool seq_newer(uint16_t a, uint16_t b) {
  return (int16_t)(uint16_t)(a - b) > 0;
}

// The peer table entry for `node_id`, or NULL if we never heard from it.
IgPeer *ig_peer_find(Ig *ig, uint32_t node_id) {
  for (int i = 0; i < IG_PEERS_MAX; i += 1)
    if (ig->peers[i].used && ig->peers[i].node_id == node_id)
      return &ig->peers[i];
  return NULL;
}

// Find the peer, or claim a free slot for it. NULL if the table is full.
static IgPeer *peer_find_or_add(Ig *ig, uint32_t node_id) {
  IgPeer *peer = ig_peer_find(ig, node_id);
  if (peer)
    return peer;

  for (int i = 0; i < IG_PEERS_MAX; i += 1) {
    if (!ig->peers[i].used) {
      memset(&ig->peers[i], 0, sizeof(ig->peers[i]));
      ig->peers[i].used = true;
      ig->peers[i].node_id = node_id;
      return &ig->peers[i];
    }
  }
  return NULL;
}

// Mark peers that have gone quiet as gone, and report every change.
void ig_gossip_update_peers(Ig *ig, Pf *pf) {
  for (int i = 0; i < IG_PEERS_MAX; i += 1) {
    IgPeer *peer = &ig->peers[i];
    if (!peer->used)
      continue;

    bool fresh = ig->time - peer->last_rx <= IG_PEER_TIMEOUT_S;
    if (fresh != peer->fresh) {
      peer->fresh = fresh;
      pf_printf(pf, "[gossip]  t=%9.4fs %-15s node%lu\n", ig->time,
                fresh ? "PEER_FOUND" : "PEER_LOST",
                (unsigned long)peer->node_id);
    }
  }
}

// Did anything we would tell the others change?
static bool status_equal(const IgStatus *a, const IgStatus *b) {
  if (a->source_ok != b->source_ok || a->grants_len != b->grants_len ||
      a->accepts_len != b->accepts_len)
    return false;
  for (int i = 0; i < a->accepts_len; i += 1)
    if (a->accept_node_id[i] != b->accept_node_id[i])
      return false;
  for (int i = 0; i < IG_PRIORITY_LEVELS; i += 1)
    if (a->demand_ma[i] != b->demand_ma[i])
      return false;
  for (int i = 0; i < a->grants_len; i += 1)
    if (a->grant_node_id[i] != b->grant_node_id[i] ||
        a->grant_ma[i] != b->grant_ma[i])
      return false;
  return true;
}

// Broadcast our status if it changed, or if the periodic one is due.
// Sending on change is what makes coordination fast; the periodic message is
// the heartbeat that tells the others we are still alive.
void ig_gossip_send_status(Ig *ig, Pf *pf) {
  const bool changed =
      !ig->status_ever_sent || !status_equal(&ig->status, &ig->status_sent);
  if (!changed && ig->time < ig->next_status_time)
    return;

  const IgStatus *s = &ig->status;
  uint8_t msg[IG_MSG_MAX_LEN];

  ig->seq += 1;
  msg[0] = IG_MSG_VERSION;
  msg[1] = IG_MSG_STATUS;
  put_u32(&msg[2], ig->config.node_id);
  put_u16(&msg[6], ig->seq);
  msg[IG_MSG_TTL_OFFSET] = IG_GOSSIP_TTL;
  msg[9] = s->source_ok ? 1 : 0;
  for (int i = 0; i < IG_PRIORITY_LEVELS; i += 1)
    put_u16(&msg[10 + 2 * i], s->demand_ma[i]);
  msg[18] = s->grants_len;
  for (int i = 0; i < s->grants_len; i += 1) {
    uint8_t *g = &msg[IG_MSG_HEADER_LEN + IG_MSG_GRANT_LEN * i];
    put_u32(g, s->grant_node_id[i]);
    put_u16(g + 4, s->grant_ma[i]);
  }

  uint8_t *a = &msg[IG_MSG_HEADER_LEN + IG_MSG_GRANT_LEN * s->grants_len];
  a[0] = s->accepts_len;
  for (int i = 0; i < s->accepts_len; i += 1)
    put_u32(&a[1 + IG_MSG_ACCEPT_LEN * i], s->accept_node_id[i]);

  const uint8_t len = (uint8_t)(a + 1 + IG_MSG_ACCEPT_LEN * s->accepts_len - msg);
  pf_radio_broadcast(pf, msg, len);

  ig->status_sent = *s;
  ig->status_ever_sent = true;
  ig->next_status_time = ig->time + IG_STATUS_PERIOD_S;
}

// Handle one message from the radio. Steps: validate it, drop our own echoes
// and duplicates, copy the sender's status into the peer table, forward it,
// and re-run the protection logic.
void ig_on_radio_rx(Ig *ig, Pf *pf, const uint8_t *buf, uint8_t len) {
  // Ignore anything that is not a well-formed status message we understand.
  if (len < IG_MSG_HEADER_LEN || buf[0] != IG_MSG_VERSION ||
      buf[1] != IG_MSG_STATUS)
    return;
  const uint8_t grants_len = buf[18];
  if (grants_len > IG_TIES_MAX ||
      len < IG_MSG_HEADER_LEN + IG_MSG_GRANT_LEN * grants_len + 1)
    return;
  const uint8_t *accepts = &buf[IG_MSG_HEADER_LEN + IG_MSG_GRANT_LEN * grants_len];
  const uint8_t accepts_len = accepts[0];
  if (accepts_len > IG_TIES_MAX ||
      len < (accepts - buf) + 1 + IG_MSG_ACCEPT_LEN * accepts_len)
    return;

  const uint32_t origin = get_u32(&buf[2]);
  const uint16_t seq = get_u16(&buf[6]);
  const uint8_t ttl = buf[IG_MSG_TTL_OFFSET];

  // Our own message, echoed back by a neighbor: drop it.
  if (origin == ig->config.node_id || origin == 0)
    return;

  IgPeer *peer = peer_find_or_add(ig, origin);
  if (!peer)
    return; // peer table full

  // Already seen this one (or an older one) via another path: drop it. This
  // is what stops a message from bouncing around the network forever.
  if (peer->last_rx > 0.0 && !seq_newer(seq, peer->seq))
    return;

  // Remember the sender's status. last_rx must be above 0, because 0 means
  // "never heard from" in the duplicate check above.
  peer->seq = seq;
  peer->last_rx = ig->time > 0.0 ? ig->time : 1e-9;
  peer->source_ok = (buf[9] & 1) != 0;
  for (int i = 0; i < IG_PRIORITY_LEVELS; i += 1)
    peer->demand_ma[i] = get_u16(&buf[10 + 2 * i]);

  // Keep only the offer and the acceptance that name us.
  peer->grant_to_us_ma = 0;
  for (int i = 0; i < grants_len; i += 1) {
    const uint8_t *g = &buf[IG_MSG_HEADER_LEN + IG_MSG_GRANT_LEN * i];
    if (get_u32(g) == ig->config.node_id)
      peer->grant_to_us_ma = get_u16(g + 4);
  }

  peer->receiving_from_us = false;
  for (int i = 0; i < accepts_len; i += 1)
    if (get_u32(&accepts[1 + IG_MSG_ACCEPT_LEN * i]) == ig->config.node_id)
      peer->receiving_from_us = true;

  // Pass it on so nodes out of the origin's radio range hear it too.
  if (ttl > 1) {
    uint8_t copy[IG_MSG_MAX_LEN];
    const uint8_t n = len < IG_MSG_MAX_LEN ? len : IG_MSG_MAX_LEN;
    memcpy(copy, buf, n);
    copy[IG_MSG_TTL_OFFSET] = ttl - 1;
    pf_radio_broadcast(pf, copy, n);
  }

  // React right away instead of waiting for the next sample.
  ig_on_protect(ig, pf);
}
