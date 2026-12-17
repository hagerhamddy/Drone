#pragma once
/*
 * logger.h - appends flight data to /flight_log.csv on the MicroSD card.
 * Only the IO task (Core 0) uses the SD card after setup(). If the card is
 * missing or fails, logging is simply disabled; flight is never affected.
 *
 * Columns: timestamp_ms,voltage,current_amps,mah_used,throttle,pitch,roll,yaw
 * (throttle = stick in us 1000..2000; pitch/roll/yaw = stick -500..+500)
 */
#include <SPI.h>
#include <SD.h>
#include "config.h"

static File g_logFile;
static bool g_sdOk = false;
static uint8_t g_sdFails = 0;

static bool loggerBegin() {
  SPI.begin(PIN_SD_SCK, PIN_SD_MISO, PIN_SD_MOSI, PIN_SD_CS);
  if (!SD.begin(PIN_SD_CS, SPI, SD_SPI_HZ)) return false;
  g_logFile = SD.open(LOG_FILE_NAME, FILE_APPEND);
  if (!g_logFile) return false;
  if (g_logFile.size() == 0) {
    g_logFile.println("timestamp_ms,voltage,current_amps,mah_used,throttle,pitch,roll,yaw");
    g_logFile.flush();
  }
  g_sdOk = true;
  return true;
}

static void loggerWriteRow(uint32_t tMs, float v, float a, float mah, int thr, int pit, int rol, int yaw) {
  if (!g_sdOk) return;
  char buf[96];
  const int n = snprintf(buf, sizeof(buf), "%lu,%.2f,%.2f,%.1f,%d,%d,%d,%d\n",
                         (unsigned long)tMs, v, a, mah, thr, pit, rol, yaw);
  if (n <= 0 || g_logFile.write((const uint8_t*)buf, n) != (size_t)n) {
    if (++g_sdFails > 5) g_sdOk = false;     // card removed / failing: stop trying
  }
}

static void loggerFlush() {
  if (g_sdOk) g_logFile.flush();
}
