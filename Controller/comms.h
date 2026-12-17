#pragma once
// ============================================================================
// comms.h - ESP-NOW setup, callbacks (Core 3.x signatures), sending,
//           telemetry snapshot and link state.
//
// All data written by the Wi-Fi task callbacks is guarded by g_commMux.
// Nothing here prints from a callback.
// ============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_mac.h>
#include <string.h>
#include "config.h"
#include "protocol.h"

// Link state derived from telemetry age
enum LinkState : uint8_t { LINK_WAITING = 0, LINK_OK = 1, LINK_LOST = 2 };

// Latest telemetry + metadata (guarded by g_commMux)
struct TelemShared {
  TelemetryPacket pkt;
  uint32_t lastMs;     // millis() when received
  int8_t   rssi;       // dBm of last telemetry packet
  bool     everRx;     // any telemetry received since boot
  uint32_t rxCount;    // valid telemetry packets received
};

// Send/ack statistics (guarded by g_commMux)
struct CommsStats {
  uint32_t  txOk;        // esp_now_send() returned ESP_OK
  uint32_t  txErr;       // esp_now_send() returned an error
  uint32_t  ackOk;       // send callback: delivered
  uint32_t  ackFail;     // send callback: not delivered
  uint32_t  rxBad;       // telemetry with wrong length / wrong sender
  uint16_t  consecFail;  // consecutive failures (ack failures + send errors)
  esp_err_t lastTxErr;
};

static uint8_t  g_droneMac[6] = DRONE_MAC_INIT;   // active drone MAC (guarded by g_commMux)
static uint8_t  g_ownMac[6]   = {0, 0, 0, 0, 0, 0};
static TelemShared g_telem;                       // zero-initialised
static CommsStats  g_stats;                       // zero-initialised
static portMUX_TYPE g_commMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool g_radioOk = false;   // true when wifi+espnow+peer are all up
static bool g_wifiReady = false;          // service-task state only
static bool g_nowReady  = false;
static bool g_peerReady = false;

// ---------------------------------------------------------------------------
// Callbacks
// ---------------------------------------------------------------------------

// Shared body of both send-callback variants. Counts only, never prints.
static inline void commsHandleSendStatus(bool ok) {
  portENTER_CRITICAL(&g_commMux);
  if (ok) { g_stats.ackOk++; g_stats.consecFail = 0; }
  else    { g_stats.ackFail++; if (g_stats.consecFail < 0xFFFF) g_stats.consecFail++; }
  portEXIT_CRITICAL(&g_commMux);
}

// Send callback. Signature changed in Arduino-ESP32 3.3.0.
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 0)
static void onSent(const wifi_tx_info_t*, esp_now_send_status_t st) {
  commsHandleSendStatus(st == ESP_NOW_SEND_SUCCESS);
}
#else
static void onSent(const uint8_t*, esp_now_send_status_t st) {
  commsHandleSendStatus(st == ESP_NOW_SEND_SUCCESS);
}
#endif

// Receive callback (Core 3.x signature). Accepts only exactly-sized
// TelemetryPacket from the configured drone MAC (safest choice: ignores strays).
static void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (info == nullptr || data == nullptr || len != (int)sizeof(TelemetryPacket)) {
    portENTER_CRITICAL(&g_commMux); g_stats.rxBad++; portEXIT_CRITICAL(&g_commMux);
    return;
  }
  uint8_t mac[6];
  portENTER_CRITICAL(&g_commMux);
  memcpy(mac, g_droneMac, 6);
  portEXIT_CRITICAL(&g_commMux);
  if (memcmp(info->src_addr, mac, 6) != 0) {
    portENTER_CRITICAL(&g_commMux); g_stats.rxBad++; portEXIT_CRITICAL(&g_commMux);
    return;
  }
  TelemetryPacket tp;
  memcpy(&tp, data, sizeof(tp));
  int8_t rssi = 0;
  if (info->rx_ctrl != nullptr) rssi = (int8_t)info->rx_ctrl->rssi;
  uint32_t now = millis();

  portENTER_CRITICAL(&g_commMux);
  g_telem.pkt    = tp;
  g_telem.lastMs = now;
  g_telem.rssi   = rssi;
  g_telem.everRx = true;
  g_telem.rxCount++;
  portEXIT_CRITICAL(&g_commMux);
}

// ---------------------------------------------------------------------------
// Peer management
// ---------------------------------------------------------------------------

// Add 'mac' as unencrypted STA peer on WIFI_CHANNEL. Returns ESP_OK on success.
static inline esp_err_t commsAddPeer(const uint8_t mac[6]) {
  if (esp_now_is_peer_exist(mac)) esp_now_del_peer(mac);   // make add idempotent
  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, mac, 6);
  peer.channel = WIFI_CHANNEL;
  peer.ifidx   = WIFI_IF_STA;
  peer.encrypt = false;
  return esp_now_add_peer(&peer);
}

// Bring the radio up step by step (idempotent: safe to call again after a
// failure; completed steps are not repeated). Prints errors, never crashes.
static inline bool commsBringUp() {
  esp_err_t e;
  if (!g_wifiReady) {
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    e = esp_wifi_set_ps(WIFI_PS_NONE);
    if (e != ESP_OK) { Serial.printf("RADIO ERR: set_ps: %s\n", esp_err_to_name(e)); g_radioOk = false; return false; }
    e = esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (e != ESP_OK) { Serial.printf("RADIO ERR: set_channel: %s\n", esp_err_to_name(e)); g_radioOk = false; return false; }
    g_wifiReady = true;
  }
  if (!g_nowReady) {
    e = esp_now_init();
    if (e != ESP_OK) { Serial.printf("RADIO ERR: esp_now_init: %s\n", esp_err_to_name(e)); g_radioOk = false; return false; }
    e = esp_now_register_recv_cb(onRecv);
    if (e != ESP_OK) { Serial.printf("RADIO ERR: register_recv_cb: %s\n", esp_err_to_name(e)); esp_now_deinit(); g_radioOk = false; return false; }
    e = esp_now_register_send_cb(onSent);
    if (e != ESP_OK) { Serial.printf("RADIO ERR: register_send_cb: %s\n", esp_err_to_name(e)); esp_now_deinit(); g_radioOk = false; return false; }
    g_nowReady = true;
  }
  if (!g_peerReady) {
    uint8_t mac[6];
    portENTER_CRITICAL(&g_commMux); memcpy(mac, g_droneMac, 6); portEXIT_CRITICAL(&g_commMux);
    e = commsAddPeer(mac);
    if (e != ESP_OK) { Serial.printf("RADIO ERR: add_peer: %s\n", esp_err_to_name(e)); g_radioOk = false; return false; }
    g_peerReady = true;
  }
  g_radioOk = true;
  return true;
}

// Change the drone MAC at runtime: delete the old peer first, then add the new one.
// If the radio is not up yet the MAC is just stored (bring-up will add it).
static inline bool commsSetDroneMac(const uint8_t newMac[6]) {
  uint8_t oldMac[6];
  portENTER_CRITICAL(&g_commMux); memcpy(oldMac, g_droneMac, 6); portEXIT_CRITICAL(&g_commMux);
  if (g_nowReady) esp_now_del_peer(oldMac);
  portENTER_CRITICAL(&g_commMux);
  memcpy(g_droneMac, newMac, 6);
  g_telem.everRx = false;         // old drone's telemetry is no longer relevant
  g_stats.consecFail = 0;
  portEXIT_CRITICAL(&g_commMux);
  if (!g_nowReady) return true;
  esp_err_t e = commsAddPeer(newMac);
  if (e != ESP_OK) {
    Serial.printf("RADIO ERR: add_peer: %s (will retry)\n", esp_err_to_name(e));
    g_peerReady = false;
    g_radioOk = false;            // service retry re-adds the peer
    return false;
  }
  g_peerReady = true;
  return true;
}

// ---------------------------------------------------------------------------
// Sending (called from controlTask; never blocks, never prints)
// ---------------------------------------------------------------------------
static inline esp_err_t commsSend(const ControlPacket* p) {
  if (!g_radioOk) return ESP_ERR_ESPNOW_NOT_INIT;
  uint8_t mac[6];
  portENTER_CRITICAL(&g_commMux); memcpy(mac, g_droneMac, 6); portEXIT_CRITICAL(&g_commMux);
  esp_err_t r = esp_now_send(mac, (const uint8_t*)p, sizeof(ControlPacket));
  portENTER_CRITICAL(&g_commMux);
  if (r == ESP_OK) g_stats.txOk++;
  else {
    // Errors such as NO_MEM / NOT_FOUND are counted, never waited on.
    // They also count toward "NO ACK" so a bad peer is visible on the OLED.
    g_stats.txErr++;
    g_stats.lastTxErr = r;
    if (g_stats.consecFail < 0xFFFF) g_stats.consecFail++;
  }
  portEXIT_CRITICAL(&g_commMux);
  return r;
}

// ---------------------------------------------------------------------------
// Snapshots and derived state
// ---------------------------------------------------------------------------

// Thread-safe copy of the telemetry state.
static inline TelemShared commsGetTelem() {
  TelemShared t;
  portENTER_CRITICAL(&g_commMux); t = g_telem; portEXIT_CRITICAL(&g_commMux);
  return t;
}

// Thread-safe copy of the statistics.
static inline CommsStats commsGetStats() {
  CommsStats s;
  portENTER_CRITICAL(&g_commMux); s = g_stats; portEXIT_CRITICAL(&g_commMux);
  return s;
}

// WAITING (never received), OK, or LOST (was OK, now stale > 1000 ms).
static inline LinkState commsLinkState(const TelemShared& t, uint32_t now) {
  if (!t.everRx) return LINK_WAITING;
  int32_t age = (int32_t)(now - t.lastMs);
  if (age < 0) age = 0;                       // callback stamped after 'now' was read
  return (age > (int32_t)TELEM_STALE_MS) ? LINK_LOST : LINK_OK;
}

// True when more than ACK_FAIL_LIMIT consecutive sends failed.
static inline bool commsAckFailActive() {
  uint16_t c;
  portENTER_CRITICAL(&g_commMux); c = g_stats.consecFail; portEXIT_CRITICAL(&g_commMux);
  return c > ACK_FAIL_LIMIT;
}

// Read this board's Wi-Fi STA MAC (works before Wi-Fi is started).
static inline void commsReadOwnMac() {
  esp_read_mac(g_ownMac, ESP_MAC_WIFI_STA);
}

// Print a MAC as text and as a C array named 'arrayName'.
static inline void commsPrintMac(const uint8_t m[6], const char* label, const char* arrayName) {
  Serial.printf("%s: %02X:%02X:%02X:%02X:%02X:%02X\n", label, m[0], m[1], m[2], m[3], m[4], m[5]);
  Serial.printf("uint8_t %s[] = {0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X};\n",
                arrayName, m[0], m[1], m[2], m[3], m[4], m[5]);
}
