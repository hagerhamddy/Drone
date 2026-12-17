#pragma once
// ============================================================================
// storage.h - Preferences (NVS) load/save/reset, namespace "ctrl".
//
// Keys:  calOK (bool)  - a full valid calibration has been saved
//        mn0..mn3, mx0..mx3, ct0..ct3 (int)  - min / max / centre per axis
//        iv0..iv3 (bool) - invert flag per axis (saved independently of calOK)
//        dmac (6-byte blob) - drone MAC
//
// NOTE: flash writes can stall the CPU for a few ms. They only happen from
// the serial console (cal / inv / dronemac / reset), so do those on the ground.
// ============================================================================
#include <Arduino.h>
#include <Preferences.h>
#include "config.h"
#include "sticks.h"
#include "comms.h"

// Build a key such as "mn2".
static inline void nvsKey(char* buf, size_t n, const char* base, uint8_t i) {
  snprintf(buf, n, "%s%u", base, (unsigned)i);
}

// Load calibration + drone MAC at boot. Invalid data is ignored with a warning.
static inline void storageLoad() {
  AxisCal tmp[AX_COUNT];
  sticksSetDefaults(tmp);
  bool stored = false;
  char key[8];

  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) {
    Serial.println(F("WARNING: NVS open failed, using defaults"));
    sticksApplyCal(tmp, false);
    return;
  }

  // Invert flags are stored independently so "inv" works before calibration.
  for (uint8_t i = 0; i < AX_COUNT; i++) {
    nvsKey(key, sizeof(key), "iv", i);
    if (prefs.isKey(key)) tmp[i].inv = prefs.getBool(key, tmp[i].inv);
  }

  if (prefs.isKey("calOK") && prefs.getBool("calOK", false)) {
    AxisCal loaded[AX_COUNT];
    bool allValid = true;
    for (uint8_t i = 0; i < AX_COUNT; i++) {
      loaded[i] = tmp[i];
      nvsKey(key, sizeof(key), "mn", i); loaded[i].minV = prefs.getInt(key, DEF_MIN);
      nvsKey(key, sizeof(key), "mx", i); loaded[i].maxV = prefs.getInt(key, DEF_MAX);
      nvsKey(key, sizeof(key), "ct", i); loaded[i].ctr  = prefs.getInt(key, DEF_CTR);
      if (!calAxisValid(loaded[i], i == AX_THR)) allValid = false;
    }
    if (allValid) {
      for (uint8_t i = 0; i < AX_COUNT; i++) tmp[i] = loaded[i];
      stored = true;
    } else {
      Serial.println(F("WARNING: stored calibration looks invalid - ignored, using defaults"));
      sticksSetDefaults(tmp);
      for (uint8_t i = 0; i < AX_COUNT; i++) {          // keep saved invert flags
        nvsKey(key, sizeof(key), "iv", i);
        if (prefs.isKey(key)) tmp[i].inv = prefs.getBool(key, tmp[i].inv);
      }
    }
  }

  // Drone MAC: only override the default when a 6-byte blob exists.
  if (prefs.isKey("dmac") && prefs.getBytesLength("dmac") == 6) {
    uint8_t m[6];
    prefs.getBytes("dmac", m, 6);
    commsSetDroneMac(m);     // radio not up yet -> just stores the MAC
  }
  prefs.end();

  sticksApplyCal(tmp, stored);
  if (!stored) Serial.println(F("*** UNCALIBRATED - run cal ***"));
}

// Save full calibration (min/max/ctr/inv) and mark it valid.
static inline bool storageSaveCal() {
  AxisCal c[AX_COUNT];
  sticksGetCal(c);
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return false;
  char key[8];
  for (uint8_t i = 0; i < AX_COUNT; i++) {
    nvsKey(key, sizeof(key), "mn", i); prefs.putInt(key, c[i].minV);
    nvsKey(key, sizeof(key), "mx", i); prefs.putInt(key, c[i].maxV);
    nvsKey(key, sizeof(key), "ct", i); prefs.putInt(key, c[i].ctr);
    nvsKey(key, sizeof(key), "iv", i); prefs.putBool(key, c[i].inv);
  }
  prefs.putBool("calOK", true);
  prefs.end();
  return true;
}

// Save only the invert flags (used by the "inv" command).
static inline bool storageSaveInv() {
  AxisCal c[AX_COUNT];
  sticksGetCal(c);
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return false;
  char key[8];
  for (uint8_t i = 0; i < AX_COUNT; i++) {
    nvsKey(key, sizeof(key), "iv", i); prefs.putBool(key, c[i].inv);
  }
  prefs.end();
  return true;
}

// Save the active drone MAC.
static inline bool storageSaveMac(const uint8_t mac[6]) {
  Preferences prefs;
  if (!prefs.begin(NVS_NAMESPACE, false)) return false;
  size_t n = prefs.putBytes("dmac", mac, 6);
  prefs.end();
  return n == 6;
}

// Erase everything in the namespace and restore defaults (cal + drone MAC).
static inline bool storageReset() {
  Preferences prefs;
  bool ok = prefs.begin(NVS_NAMESPACE, false);
  if (ok) { prefs.clear(); prefs.end(); }
  AxisCal d[AX_COUNT];
  sticksSetDefaults(d);
  sticksApplyCal(d, false);
  g_filterReset = true;
  commsSetDroneMac(DRONE_MAC_DEFAULT);
  return ok;
}
