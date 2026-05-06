/*
 * Anchor-to-anchor ranging mode (scheduled, collision-free).
 *
 * The node behaves as a normal TWR anchor for tag initiated transactions,
 * but it also periodically initiates TWR transactions towards other anchors
 * in a simple 8-slot TDMA schedule (derived from wall-clock ticks).
 *
 * Measured anchor-to-anchor distances are cached and can be reported back
 * to a tag by piggy-backing a short LPP management packet in TWR_ANSWER.
 */
/* uwb_twr_anchor_a2a.c: Uwb two way ranging anchor with anchor-to-anchor ranging */

#include "uwb.h"

#include <string.h>
#include <stdio.h>

#include "cfg.h"
#include "led.h"

#include "lpp.h"

#include "libdw1000.h"

#include "dwOps.h"
#include "mac.h"

// TWR packets
#define TWR_POLL   0x01
#define TWR_ANSWER 0x02
#define TWR_FINAL  0x03
#define TWR_REPORT 0x04

#define TYPE 0
#define SEQ  1

#define LPP_HEADER  2
#define LPP_TYPE    3
#define LPP_PAYLOAD 4

typedef struct {
  uint8_t pollRx[5];
  uint8_t answerTx[5];
  uint8_t finalRx[5];

  float pressure;
  float temperature;
  float asl;
  uint8_t pressure_ok;
} __attribute__((packed)) reportPayload_t;

static const double C = 299792458.0;          // Speed of light
static const double tsfreq = 499.2e6 * 128;   // Timestamp counter frequency

#define ANTENNA_OFFSET 154.6   // In meter
#define ANTENNA_DELAY  (ANTENNA_OFFSET*499.2e6*128)/299792458.0 // In radio tick

static packet_t rxPacket;
static packet_t txPacket;

static uwbConfig_t config;

// --- Responder timestamps (for tag->anchor and a2a responder role) ---
static dwTime_t poll_rx;
static dwTime_t answer_tx;
static dwTime_t final_rx;

// --- Initiator timestamps (for a2a initiator role) ---
static dwTime_t poll_tx;
static dwTime_t answer_rx;
static dwTime_t final_tx;
static dwTime_t report_rx;

static volatile uint8_t responder_peer = 0;   // current peer id when responding
static volatile uint8_t responder_seq = 0;

typedef enum {
  a2aIdle = 0,
  a2aWaitAnswer,
  a2aWaitReport,
} a2aState_t;

static a2aState_t a2aState = a2aIdle;
static uint8_t a2aSeq = 0;
static uint8_t a2aTargetId = 0;

// Cache of most recent distances (mm) from this anchor to others.
// Indexed by anchor-list index (0..anchorListSize-1).
static uint16_t a2aDistanceMm[MAX_ANCHORS];
static uint32_t a2aDistanceAgeMs[MAX_ANCHORS];

// Simple averaging: exponential moving average in mm (Q8.8 fixed point)
static uint32_t a2aAvgQ8_8[MAX_ANCHORS];
static uint8_t  a2aAvgInit[MAX_ANCHORS];

// --- Scheduling (8 anchors) ---
#define A2A_SLOTS        8
#define A2A_SLOT_MS      20u
#define A2A_FRAME_MS     (A2A_SLOTS * A2A_SLOT_MS)

static uint8_t mySlot = 0xff;
static uint32_t lastSlotStart = 0;
static uint32_t frameCounter = 0;

static uint8_t base_address[] = {0,0,0,0,0,0,0xcf,0xbc};

static int indexInAnchorList(uint8_t id)
{
  for (int i = 0; i < config.anchorListSize; i++) {
    if (config.anchors[i] == id) {
      return i;
    }
  }
  return -1;
}

static uint8_t pickTarget(uint32_t frame)
{
  // Rotate through all other anchors deterministically.
  // offset in [1..N-1]
  const uint8_t n = config.anchorListSize;
  if (n < 2) return 0;

  const uint8_t offset = (frame % (n - 1)) + 1;
  const uint8_t myIndex = mySlot;
  const uint8_t targetIndex = (myIndex + offset) % n;
  return config.anchors[targetIndex];
}

static void updateAverage(uint8_t peerId, uint16_t distanceMm)
{
  const int peerIndex = indexInAnchorList(peerId);
  if (peerIndex < 0 || peerIndex >= MAX_ANCHORS) return;

  // EMA with alpha=1/8 in Q8.8
  const uint32_t x = ((uint32_t)distanceMm) << 8;
  if (!a2aAvgInit[peerIndex]) {
    a2aAvgQ8_8[peerIndex] = x;
    a2aAvgInit[peerIndex] = 1;
  } else {
    const uint32_t y = a2aAvgQ8_8[peerIndex];
    a2aAvgQ8_8[peerIndex] = y - (y >> 3) + (x >> 3);
  }

  a2aDistanceMm[peerIndex] = distanceMm;
  a2aDistanceAgeMs[peerIndex] = HAL_GetTick();
}

static void buildDistanceLpp(uint8_t* payload, int* payloadLength)
{
  // Builds a SHORT_LPP message in txPacket payload at [LPP_HEADER..]
  // Returns additional bytes in payloadLength (starting from 2 for TYPE+SEQ).
  int p = LPP_PAYLOAD;

  payload[LPP_HEADER] = SHORT_LPP;
  payload[LPP_TYPE] = LPP_SHORT_ANCHOR_ANCHOR_DISTANCES;

  payload[p++] = config.address[0]; // srcId
  uint8_t* countPtr = &payload[p++];
  *countPtr = 0;

  // Append (dstId, distanceMmLE) for configured anchors, excluding self.
  for (int i = 0; i < config.anchorListSize; i++) {
    const uint8_t dst = config.anchors[i];
    if (dst == config.address[0]) continue;

    // Only include if we have at least one estimate
    if (!a2aAvgInit[i]) continue;

    const uint16_t mm = (uint16_t)(a2aAvgQ8_8[i] >> 8);

    // Need 3 bytes per entry.
    if (p + 3 > 128) break;

    payload[p++] = dst;
    payload[p++] = (uint8_t)(mm & 0xFF);
    payload[p++] = (uint8_t)((mm >> 8) & 0xFF);
    (*countPtr)++;
  }

  *payloadLength = p;
}

static void txcallback(dwDevice_t *dev)
{
  dwTime_t departure;
  dwGetTransmitTimestamp(dev, &departure);
  departure.full += (ANTENNA_DELAY/2);

  switch (txPacket.payload[TYPE]) {
    case TWR_ANSWER:
      answer_tx = departure;
      break;
    case TWR_POLL:
      poll_tx = departure;
      break;
    case TWR_FINAL:
      final_tx = departure;
      break;
    default:
      break;
  }
}

static void startRx(dwDevice_t *dev)
{
  dwNewReceive(dev);
  dwSetDefaults(dev);
  dwStartReceive(dev);
}

static void sendPacket(dwDevice_t *dev, int payloadLen)
{
  dwNewTransmit(dev);
  dwSetDefaults(dev);
  dwSetData(dev, (uint8_t*)&txPacket, MAC802154_HEADER_LENGTH + payloadLen);
  dwWaitForResponse(dev, true);
  dwStartTransmit(dev);
}

static void startA2aPoll(dwDevice_t *dev, uint8_t targetId)
{
  a2aTargetId = targetId;
  a2aSeq++;
  a2aState = a2aWaitAnswer;

  memcpy(txPacket.sourceAddress, config.address, 8);
  memcpy(txPacket.destAddress, base_address, 8);
  txPacket.destAddress[0] = targetId;

  txPacket.payload[TYPE] = TWR_POLL;
  txPacket.payload[SEQ] = a2aSeq;

  sendPacket(dev, 2);
}

static void handleRx(dwDevice_t *dev)
{
  dwTime_t arrival = {.full = 0};
  const int dataLength = dwGetDataLength(dev);
  if (dataLength == 0) return;

  bzero(&rxPacket, MAC802154_HEADER_LENGTH);
  dwGetData(dev, (uint8_t*)&rxPacket, dataLength);

  // Only process packets addressed to me
  if (memcmp(rxPacket.destAddress, config.address, 8)) {
    startRx(dev);
    return;
  }

  // If we are initiating an a2a exchange, handle that first.
  if (a2aState == a2aWaitAnswer && rxPacket.payload[TYPE] == TWR_ANSWER) {
    if (rxPacket.sourceAddress[0] != a2aTargetId || rxPacket.payload[SEQ] != a2aSeq) {
      startRx(dev);
      return;
    }

    // Send FINAL
    memcpy(txPacket.destAddress, rxPacket.sourceAddress, 8);
    memcpy(txPacket.sourceAddress, rxPacket.destAddress, 8);

    txPacket.payload[TYPE] = TWR_FINAL;
    txPacket.payload[SEQ] = a2aSeq;
    sendPacket(dev, 2);

    dwGetReceiveTimestamp(dev, &arrival);
    arrival.full -= (ANTENNA_DELAY/2);
    answer_rx = arrival;

    a2aState = a2aWaitReport;
    return;
  }

  if (a2aState == a2aWaitReport && rxPacket.payload[TYPE] == TWR_REPORT) {
    if (rxPacket.sourceAddress[0] != a2aTargetId || rxPacket.payload[SEQ] != a2aSeq) {
      startRx(dev);
      return;
    }

    reportPayload_t *report = (reportPayload_t *)(rxPacket.payload + 2);

    dwTime_t peer_poll_rx, peer_answer_tx, peer_final_rx;
    memcpy(&peer_poll_rx, &report->pollRx, 5);
    memcpy(&peer_answer_tx, &report->answerTx, 5);
    memcpy(&peer_final_rx, &report->finalRx, 5);

    dwGetReceiveTimestamp(dev, &arrival);
    arrival.full -= (ANTENNA_DELAY/2);
    report_rx = arrival;

    const double tround1 = (double)(answer_rx.low32 - poll_tx.low32);
    const double treply1 = (double)(peer_answer_tx.low32 - peer_poll_rx.low32);
    const double tround2 = (double)(peer_final_rx.low32 - peer_answer_tx.low32);
    const double treply2 = (double)(final_tx.low32 - answer_rx.low32);

    const double tprop_ctn = ((tround1*tround2) - (treply1*treply2)) /
                             (tround1 + tround2 + treply1 + treply2);
    const double tprop = tprop_ctn / tsfreq;
    const double distance = C * tprop;

    if (distance > 0.0 && distance < 100.0) {
      updateAverage(a2aTargetId, (uint16_t)(distance * 1000.0));
    }

    a2aState = a2aIdle;
    startRx(dev);
    return;
  }

  // If we're in the middle of an A2A initiator exchange, do not let any
  // other packet (e.g. a tag POLL) reach the responder role below: it would
  // overwrite responder_peer / poll_rx / answer_tx / final_rx and corrupt
  // both transactions. Drop the packet and keep the radio listening; the
  // peer will retry. The exchange is bounded by maybeStartScheduledA2a which
  // only fires inside our TDMA slot, so there's no deadlock risk.
  if (a2aState != a2aIdle) {
    startRx(dev);
    return;
  }

  // --- Responder role: reply to POLL and FINAL ---
  memcpy(txPacket.destAddress, rxPacket.sourceAddress, 8);
  memcpy(txPacket.sourceAddress, rxPacket.destAddress, 8);

  switch (rxPacket.payload[TYPE]) {
    case TWR_POLL:
    {
      responder_peer = rxPacket.sourceAddress[0];
      responder_seq = rxPacket.payload[SEQ];

      ledBlink(ledRanging, true);

      txPacket.payload[TYPE] = TWR_ANSWER;
      txPacket.payload[SEQ] = responder_seq;

      int payloadLen = 2;
      // Always prefer reporting a2a distances in this mode.
      int lppEnd = 0;
      buildDistanceLpp(txPacket.payload, &lppEnd);
      payloadLen = lppEnd;

      dwGetReceiveTimestamp(dev, &arrival);
      arrival.full -= (ANTENNA_DELAY/2);
      poll_rx = arrival;

      sendPacket(dev, payloadLen);
      return;
    }
    case TWR_FINAL:
    {
      if (rxPacket.sourceAddress[0] != responder_peer || rxPacket.payload[SEQ] != responder_seq) {
        startRx(dev);
        return;
      }

      dwGetReceiveTimestamp(dev, &arrival);
      arrival.full -= (ANTENNA_DELAY/2);
      final_rx = arrival;

      txPacket.payload[TYPE] = TWR_REPORT;
      txPacket.payload[SEQ] = responder_seq;

      reportPayload_t *out = (reportPayload_t *)(txPacket.payload + 2);
      memcpy(&out->pollRx, &poll_rx, 5);
      memcpy(&out->answerTx, &answer_tx, 5);
      memcpy(&out->finalRx, &final_rx, 5);
      out->pressure = 0.0f;
      out->temperature = 0.0f;
      out->asl = 0.0f;
      out->pressure_ok = 0;

      sendPacket(dev, 2 + sizeof(reportPayload_t));
      return;
    }
    case SHORT_LPP:
    {
      // Allow receiving management messages (from tag) while in this mode.
      if (dataLength - MAC802154_HEADER_LENGTH > 1) {
        lppHandleShortPacket((char*)&rxPacket.payload[1], dataLength - MAC802154_HEADER_LENGTH - 1);
      }
      startRx(dev);
      return;
    }
    default:
      startRx(dev);
      return;
  }
}

static void maybeStartScheduledA2a(dwDevice_t *dev)
{
  if (mySlot >= config.anchorListSize) return;
  if (config.anchorListSize != A2A_SLOTS) return; // scheduling constraint
  if (a2aState != a2aIdle) return;

  const uint32_t now = HAL_GetTick();
  const uint32_t slotStart = (now / A2A_SLOT_MS) * A2A_SLOT_MS;
  const uint8_t slot = (slotStart / A2A_SLOT_MS) % A2A_SLOTS;

  if (slotStart != lastSlotStart) {
    // Track frame count by observing slot wrap-around
    if (slot == 0) {
      frameCounter++;
    }
    lastSlotStart = slotStart;
  }

  if (slot != mySlot) return;

  // Start only at the beginning of the slot (guard: 2ms)
  if ((now - slotStart) > 2u) return;

  const uint8_t target = pickTarget(frameCounter);
  if (target == 0 || target == config.address[0]) return;

  startA2aPoll(dev, target);
}

static uint32_t twrAnchorA2aOnEvent(dwDevice_t *dev, uwbEvent_t event)
{
  switch(event) {
    case eventPacketReceived:
      handleRx(dev);
      return 5;
    case eventPacketSent:
      txcallback(dev);
      // After sending, go back to RX unless we are waiting for a2a response
      if (a2aState == a2aIdle) {
        startRx(dev);
      }
      return 5;
    case eventTimeout:
    case eventReceiveFailed:
    case eventReceiveTimeout:
      // Keep radio in receive and use timeouts to trigger scheduled a2a polls.
      maybeStartScheduledA2a(dev);
      if (a2aState == a2aIdle) {
        startRx(dev);
      }
      return 5;
    default:
      configASSERT(false);
  }

  return MAX_TIMEOUT;
}

static void twrAnchorA2aInit(uwbConfig_t * newconfig, dwDevice_t *dev)
{
  // Solid LED indicates this special mode.
  ledOn(ledMode);

  config = *newconfig;

  // Determine my slot from configured anchor list.
  const int idx = indexInAnchorList(config.address[0]);
  if (idx >= 0 && idx < A2A_SLOTS) {
    mySlot = (uint8_t)idx;
  } else {
    mySlot = 0xff;
  }

  // Init TX packet skeleton
  MAC80215_PACKET_INIT(txPacket, MAC802154_TYPE_DATA);
  txPacket.pan = 0xbccf;

  // Ensure address fields are set for responder
  memcpy(txPacket.sourceAddress, config.address, 8);

  // Start receiving immediately
  startRx(dev);
}

uwbAlgorithm_t uwbTwrAnchorA2aAlgorithm = {
  .init = twrAnchorA2aInit,
  .onEvent = twrAnchorA2aOnEvent,
};

