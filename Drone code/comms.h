#pragma once
/*
 * comms.h - bidirectional ESP-NOW (ESP32 Arduino Core 3.x).
 *   RX: ControlPacket from the controller (callback on the Wi-Fi task, Core 0)
 *   TX: TelemetryPacket back to the controller (sent from the IO task, Core 0)
 *
 * CONTROLLER MAC:
 *   - Leave CONTROLLER_MAC all zeros  -> "learn" mode: the first valid ControlPacket's
 *     sender becomes the peer (fine for bench work).
 *   - Put the controller's real MAC in    -> only that sender is accepted (recommended
 *     for flight). The controller sketch's `mac` command prints it as a C array.
 */
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "config.h"
#include "protocol.h"

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "This firmware targets ESP32 Arduino Core 3.x"
#endif

constexpr int WIFI_CHANNEL = 1;   // must match the controller
static uint8_t CONTROLLER_MAC[6] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

static bool g_macLocked = false;
static uint8_t g_peerMac[6] = {0};
static bool g_peerAdded = false;
static volatile bool g_peerPending = false;
static uint8_t g_learnedMac[6] = {0};

static portMUX_TYPE g_rxMux = portMUX_INITIALIZER_UNLOCKED;
static ControlPacket g_rxPkt = {};
static volatile uint32_t g_lastRxMs = 0;
static volatile uint32_t g_rxCount = 0, g_rxLost = 0, g_txFail = 0;
static uint32_t g_lastCounter = 0;
static bool g_haveCounter = false;

// --- receive callback: Core 3.x signature --------------------------------------
static void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (len != (int)sizeof(ControlPacket)) return;
  if (g_macLocked && memcmp(info->src_addr, CONTROLLER_MAC, 6) != 0) return;

  ControlPacket p;
  memcpy(&p, data, sizeof(p));
  const uint32_t now = millis();

  portENTER_CRITICAL(&g_rxMux);
  g_rxPkt = p;
  g_lastRxMs = now;
  portEXIT_CRITICAL(&g_rxMux);

  g_rxCount = g_rxCount + 1;
  if (g_haveCounter && p.packetCounter > g_lastCounter + 1) g_rxLost = g_rxLost + (p.packetCounter - g_lastCounter - 1);
  g_lastCounter = p.packetCounter;
  g_haveCounter = true;

  if (!g_macLocked && !g_peerAdded && !g_peerPending) {   // learn mode
    memcpy(g_learnedMac, info->src_addr, 6);
    g_peerPending = true;
  }
}

// --- send callback: signature changed in core 3.3 ------------------------------
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 0)
static void onSent(const wifi_tx_info_t*, esp_now_send_status_t st) { if (st != ESP_NOW_SEND_SUCCESS) g_txFail = g_txFail + 1; }
#else
static void onSent(const uint8_t*, esp_now_send_status_t st) { if (st != ESP_NOW_SEND_SUCCESS) g_txFail = g_txFail + 1; }
#endif

static bool commsAddPeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) esp_now_del_peer(mac);
  esp_now_peer_info_t pi = {};
  memcpy(pi.peer_addr, mac, 6);
  pi.channel = WIFI_CHANNEL;
  pi.ifidx = WIFI_IF_STA;
  pi.encrypt = false;
  if (esp_now_add_peer(&pi) != ESP_OK) return false;
  memcpy(g_peerMac, mac, 6);
  g_peerAdded = true;
  return true;
}

static bool commsBegin() {
  for (int i = 0; i < 6; i++) if (CONTROLLER_MAC[i] != 0) g_macLocked = true;

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);                                   // lowest latency
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) return false;
  esp_now_register_recv_cb(onRecv);
  esp_now_register_send_cb(onSent);
  if (g_macLocked) commsAddPeer(CONTROLLER_MAC);
  return true;
}

// Called from the IO task: finishes adding a peer learned in the callback.
static void commsServicePeer() {
  if (g_peerPending) {
    commsAddPeer(g_learnedMac);
    g_peerPending = false;
  }
}

// Snapshot of the latest ControlPacket. Returns false if none was ever received.
static bool commsGetControl(ControlPacket& out, uint32_t& ageMs) {
  portENTER_CRITICAL(&g_rxMux);
  out = g_rxPkt;
  const uint32_t t = g_lastRxMs;
  portEXIT_CRITICAL(&g_rxMux);
  ageMs = millis() - t;
  return t != 0;
}

static bool commsSendTelemetry(const TelemetryPacket& t) {
  if (!g_peerAdded) return false;
  return esp_now_send(g_peerMac, (const uint8_t*)&t, sizeof(t)) == ESP_OK;
}
