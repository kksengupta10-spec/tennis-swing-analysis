#include <LittleFS.h>
#include "SimpleLab.h"
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
struct __attribute__((packed)) DiagnosticSample {
  int64_t time;
  int16_t x, y, z;
  uint8_t flags, cs;
};
constexpr size_t DIAG_CAPACITY = 5200;
DiagnosticSample diagnosticSamples[DIAG_CAPACITY];
size_t diagnosticCount = 0;
bool diagnosticActive = false;
int64_t diagnosticStart = 0;
void diagnosticRecord(uint8_t cs, int64_t t, int16_t x, int16_t y, int16_t z, uint8_t flags) {
  if (diagnosticActive && t >= diagnosticStart && t < diagnosticStart + 3000000 &&
      diagnosticCount < DIAG_CAPACITY)
    diagnosticSamples[diagnosticCount++] = {t, x, y, z, flags, cs};
}
SimpleSensor wrist(18, "WRIST"), elbow(19, "ELBOW");
// Default matches production order; bench A/B changes order without resetting sensors.
bool elbowFirst = false;

void drainArmSensors() {
  if (elbowFirst) {
    elbow.drain();
    wrist.drain();
  } else {
    wrist.drain();
    elbow.drain();
  }
}

constexpr uint8_t oledAddress = 0x3C;
constexpr unsigned oledWidth = 128, oledHeight = 64;
Adafruit_SSD1306 oled(oledWidth, oledHeight, &Wire, -1);
constexpr size_t oledFrameBytes = oledWidth * oledHeight / 8;
constexpr size_t oledChunkBytes = 32;
size_t oledFrameOffset = oledFrameBytes;
bool oledNeedsWindow = false;
uint32_t oledCompletedFrames = 0, oledTransferErrors = 0;

// A single I2C transaction per loop keeps FIFO polling between OLED chunks.
void sendOledChunk() {
  if (oledFrameOffset == oledFrameBytes)
    return;
  const bool settingWindow = oledNeedsWindow;
  Wire.beginTransmission(oledAddress);
  if (settingWindow) {
    const uint8_t window[] = {
        0x00, 0x20, 0x00, 0x21, 0, oledWidth - 1, 0x22, 0, oledHeight / 8 - 1};
    Wire.write(window, sizeof(window));
  } else {
    Wire.write(uint8_t(0x40));
    Wire.write(oled.getBuffer() + oledFrameOffset, oledChunkBytes);
  }
  if (Wire.endTransmission() != 0) {
    ++oledTransferErrors;
    oledFrameOffset = oledFrameBytes;
    return;
  }
  if (settingWindow)
    oledNeedsWindow = false;
  else {
    oledFrameOffset += oledChunkBytes;
    if (oledFrameOffset == oledFrameBytes)
      ++oledCompletedFrames;
  }
}
bool compactStorageFailed = false;
uint8_t wristRecordingFlags = 0, elbowRecordingFlags = 0;
bool compactManualCapture = false, compactShadowCapture = false;
bool haveOLED = false, synced = false, capturing = false, haveRacketResult = false;
uint32_t session = 0, swing = 0, syncSequence = 0;
int64_t syncT1 = 0, clockOffset = 0, lastSync = 0, bestRTT = INT64_MAX, startUs = 0;
int64_t lastLiveUs = 0;
LabPacket racketLive, racketResult;
WindowStats wristResult, elbowResult;

void clearResults() {
  swing = 0;
  capturing = haveRacketResult = compactShadowCapture = false;
  wristResult = WindowStats();
  elbowResult = WindowStats();
  racketResult = LabPacket();
}
void requestSync() {
  LabPacket p;
  p.type = SYNC_REQUEST;
  p.sequence = ++syncSequence;
  p.t1 = syncT1 = esp_timer_get_time();
  sendPacket(p);
}
void resetSession() {
  LabPacket p;
  p.type = RESET_REQUEST;
  p.session = session;
  if (session)
    for (int i = 0; i < 3; ++i)
      sendPacket(p);
  clearResults();
  synced = false;
  bestRTT = INT64_MAX;
  requestSync();
  Serial.println("Reset requested. Stop, wait for READY, then swing.");
}
void processRadio() {
  ReceivedPacket r;
  while (xQueueReceive(radioQueue, &r, 0) == pdTRUE) {
    const LabPacket &p = r.p;
    if (p.type == SYNC_REPLY && p.session && p.sequence == syncSequence && p.t1 == syncT1) {
      const int64_t rtt = (r.arrived - p.t1) - (p.t3 - p.t2);
      if (p.t3 < p.t2 || rtt < 0 || rtt > 20000)
        continue;
      if (session != p.session) {
        session = p.session;
        clearResults();
        lastLiveUs = 0;
        synced = false;
        bestRTT = INT64_MAX;
      }
      if (!synced || rtt < bestRTT || r.arrived - lastSync > 2000000) {
        clockOffset = ((p.t2 - p.t1) + (p.t3 - r.arrived)) / 2;
        bestRTT = rtt;
        lastSync = r.arrived;
        synced = true;
      }
    } else if (p.type == LIVE && p.session == session) {
      if (isfinite(p.x) && isfinite(p.y) && isfinite(p.z) && isfinite(p.gyro)) {
        racketLive = p;
        lastLiveUs = r.arrived;
      }
    } else if (p.type == SWING_EVENT && p.session == session && p.swing > swing &&
               !capturing) {
      if (!synced || r.arrived - lastSync > 5000000)
        continue;
      // Convert the racket trigger to the arm clock before reading the buffer.
      const int64_t localStart = p.t1 - clockOffset;
      if (localStart > r.arrived + 20000 || r.arrived - localStart > 700000)
        continue;
      compactManualCapture = compactShadowCapture = false;
      swing = p.swing;
      startUs = localStart;
      capturing = true;
      haveRacketResult = false;
      wristResult = WindowStats();
      elbowResult = WindowStats();
      racketResult = LabPacket();
      Serial.printf("SWING #%lu: collect common trigger window 0..1000ms\n",
                    (unsigned long)swing);
    } else if (p.type == SWING_RESULT && p.session == session && p.swing == swing && swing) {
      if (isfinite(p.peak) && isfinite(p.average) && isfinite(p.x) && isfinite(p.y) &&
          isfinite(p.z) && p.peak >= 0 && p.average >= 0) {
        racketResult = p;
        haveRacketResult = true;
      }
    }
  }
}
const char *resultReason(uint8_t flags, bool online) {
  if (flags & CORRUPT_SAMPLE)
    return "BAD SAMPLE";
  if (flags & FIFO_FULL)
    return "FIFO FULL";
  if (!online)
    return "OFFLINE";
  if (flags & INCOMPLETE)
    return "GAP";
  return "NO DATA";
}

void printResult(const char *name, float peak, float average, uint8_t flags, bool available,
                 uint8_t recordingFlags, bool online) {
  const uint8_t allFlags = flags | recordingFlags;
  if (!available) {
    oled.printf("%-6s waiting\n", name);
    return;
  }
  if (!(flags & VALID)) {
    oled.printf("%-6s %s\n", name, resultReason(allFlags, online));
    return;
  }
  oled.printf("%-6s %6.2f/%6.2f", name, peak, average);
  if (allFlags & CLIPPED)
    oled.print('!');
  if (allFlags & SUSPECT_SPIKE)
    oled.print('?');
  oled.println();
}
bool racketRecordingGood() {
  constexpr uint8_t faults = FIFO_FULL | CLIPPED | INCOMPLETE;
  return haveRacketResult && (racketResult.flags & VALID) &&
         (racketResult.flags & RECORDING_SAVED) && !(racketResult.flags & faults);
}

void printRecordingCheck() {
  if (!swing) {
    oled.println("DATA: WAIT");
    return;
  }
  constexpr uint8_t faults = FIFO_FULL | CLIPPED | INCOMPLETE;
  const bool racketGood =
      compactShadowCapture
          ? haveRacketResult && (racketResult.flags & VALID) && !(racketResult.flags & faults)
          : racketRecordingGood();
  const bool wristGood = (compactShadowCapture || !compactStorageFailed) &&
                         (wristResult.flags & VALID) &&
                         !((wristResult.flags | wristRecordingFlags) & faults);
  const bool elbowGood = (compactShadowCapture || !compactStorageFailed) &&
                         (elbowResult.flags & VALID) &&
                         !((elbowResult.flags | elbowRecordingFlags) & faults);
  if (racketGood && wristGood && elbowGood) {
    oled.println("DATA: YES");
    return;
  }
  oled.print("DATA: NO -");
  if (!racketGood)
    oled.print(" R");
  if (!wristGood)
    oled.print(" W");
  if (!elbowGood)
    oled.print(" E");
  oled.println();
}

const char *liveFaultCode(uint8_t flags) {
  if (flags & LIVE_BAD_ID)
    return "ID";
  if (flags & LIVE_BAD_FIFO)
    return "BF";
  return "NS";
}

void printLiveCheck(int64_t now, bool liveFresh) {
  const bool racketOnline = liveFresh && (racketLive.flags & VALID);
  const bool wristOnline = wrist.fresh(now);
  const bool elbowOnline = elbow.fresh(now);
  if (racketOnline && wristOnline && elbowOnline) {
    oled.println("LIVE OK  PEAK / AVG");
    return;
  }
  oled.print("LIVE");
  if (!racketOnline)
    oled.printf(" R:%s", liveFresh ? liveFaultCode(racketLive.flags) : "RF");
  if (!wristOnline)
    oled.printf(" W:%s", liveFaultCode(wrist.liveFault));
  if (!elbowOnline)
    oled.printf(" E:%s", liveFaultCode(elbow.liveFault));
  oled.println();
}

void runValidationCommand(String cmd);
void finishDiagnostic() {
  diagnosticActive = false;
  Serial.printf("DIAG_BEGIN count=%u duration_us=3000000\n", (unsigned)diagnosticCount);
  Serial.println("sensor,time_us,x_raw,y_raw,z_raw,flags");
  for (size_t i = 0; i < diagnosticCount; ++i) {
    const auto &s = diagnosticSamples[i];
    Serial.printf("%c,%lld,%d,%d,%d,%u\n", s.cs == 18 ? 'W' : 'E',
                  (long long)(s.time - diagnosticStart), s.x, s.y, s.z, s.flags);
    if (i % 128 == 0)
      yield();
  }
  for (uint8_t cs : {uint8_t(18), uint8_t(19)}) {
    double sum[3] = {0, 0, 0};
    unsigned count = 0;
    for (size_t i = 0; i < diagnosticCount; ++i) {
      const auto &s = diagnosticSamples[i];
      if (s.cs != cs)
        continue;
      sum[0] += calibratedAxis(cs, 0, s.x);
      sum[1] += calibratedAxis(cs, 1, s.y);
      sum[2] += calibratedAxis(cs, 2, s.z);
      ++count;
    }
    if (count)
      Serial.printf("CAL_MEAN %s n=%u xyz=%.8f,%.8f,%.8f\n", cs == 18 ? "wrist" : "elbow",
                    count, sum[0] / count, sum[1] / count, sum[2] / count);
  }
  Serial.println("DIAG_END");
  drainArmSensors();
}
#include "CompactStorage.h"
#include "ValidationCommands.h"
void drawScreen(int64_t now) {
  if (!haveOLED)
    return;
  const bool liveFresh = lastLiveUs && now - lastLiveUs < 1500000;
  const unsigned long shownSwing = max(swing, racketLive.swing);
  oled.clearDisplay();
  oled.setCursor(0, 0);
  if (!compactFsReady)
    oled.println("ARM STORAGE ERROR");
  else if (compactStorageFailed)
    oled.printf("ARM SAVE FAIL #%lu\n", shownSwing);
  else if (armFreeBytes < ARM_STORAGE_WARNING_BYTES)
    oled.printf("ARM LOW %uK #%lu\n", (unsigned)(armFreeBytes / 1024), shownSwing);
  else if (!liveFresh)
    oled.println("WAIT RACKET / RADIO");
  else if (!(racketLive.flags & GYRO_OK))
    oled.println("GYRO ERROR");
  else if (!synced || now - lastSync > 5000000)
    oled.println("WAIT CLOCK SYNC");
  else
    oled.printf("READY SWING #%lu\n", shownSwing);
  printLiveCheck(now, liveFresh);
  printResult("RACKET", racketResult.peak, racketResult.average, racketResult.flags,
              haveRacketResult, 0, liveFresh && (racketLive.flags & VALID));
  printResult("WRIST", wristResult.peak, wristResult.average, wristResult.flags, swing > 0,
              wristRecordingFlags, wrist.fresh(now));
  printResult("ELBOW", elbowResult.peak, elbowResult.average, elbowResult.flags, swing > 0,
              elbowRecordingFlags, elbow.fresh(now));
  printRecordingCheck();
  // Fixed reference from seven valid racket captures in the Nov. 23 full-power lab run.
  oled.println("6.80 g  SD 0.23");
  // Match the full-power range in compact_export.py.
  if (compactShadowCapture)
    oled.println("SHADOW - NOT SAVED");
  else if (!racketRecordingGood())
    oled.println("RANGE: --");
  else if (racketResult.average >= 6.3f && racketResult.average <= 7.3f)
    oled.println("IN RANGE");
  else
    oled.println("NOT IN RANGE");
  oledFrameOffset = 0;
  oledNeedsWindow = true;
}
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.printf("CALIBRATION %s preliminary_static\n", ARM_CALIBRATION_ID);
  Serial.println(
      "ARM COMPACT V2 WINDOW1500: INFO LIST GET <name> CAPTURE SAVE_MANUAL PACK_DEMO <id> FILL_COMPACT");
  Serial.println(
      "Raw capture retained; live/summary g calibrated; synthetic demos are nominal uncalibrated test inputs");
  compactFsReady = LittleFS.begin(false);
  refreshArmFreeBytes();
  Serial.println(compactFsReady
                     ? "COMPACT_STORAGE ready; automatic 1.5-second real swing saving enabled"
                     : "COMPACT_STORAGE ERROR mount failed; no format attempted");
  prepareCS(18);
  prepareCS(19);
  SPI.begin(6, 2, 7);
  wrist.begin();
  elbow.begin();
  Wire.begin(8, 9);
  Wire.setClock(400000);
  Wire.setTimeOut(10);
  haveOLED = oled.begin(SSD1306_SWITCHCAPVCC, oledAddress, true, false);
  Wire.setClock(400000);
  Wire.setTimeOut(3);
  if (haveOLED) {
    oled.setTextSize(1);
    oled.setTextColor(SSD1306_WHITE);
    oled.setTextWrap(false);
  } else
    Serial.println("OLED missing at 0x3C");
  if (!beginRadio()) {
    Serial.println("FATAL radio error");
    while (true)
      delay(1000);
  }
  compactBootId = esp_random();
  requestSync();
}
bool oledRefreshEnabled = true;

bool runSensorDiagnostics(const String &command) {
  if (command == "DIAG_SPI_500" || command == "DIAG_SPI_1000") {
    if (capturing || diagnosticActive)
      return true;
    const unsigned clock = command == "DIAG_SPI_500" ? 500000 : 1000000;
    sensorSPI = SPISettings(clock, MSBFIRST, SPI_MODE3);
    Serial.printf("DIAG_SPI_OK %u\n", clock);
    return true;
  }
  if (command == "DIAG_OLED_OFF" || command == "DIAG_OLED_ON") {
    if (capturing || diagnosticActive)
      return true;
    oledRefreshEnabled = command == "DIAG_OLED_ON";
    Serial.println(oledRefreshEnabled ? "DIAG_OLED_ON_OK" : "DIAG_OLED_OFF_OK");
    return true;
  }
  if (command == "DIAG_WRIST_FIRST" || command == "DIAG_ELBOW_FIRST") {
    if (capturing || diagnosticActive)
      return true;
    elbowFirst = command == "DIAG_ELBOW_FIRST";
    Serial.printf("DIAG_ORDER %s\n", elbowFirst ? "ELBOW_FIRST" : "WRIST_FIRST");
    return true;
  }
  if (command != "DIAG_START" && command != "DIAG_DUMP")
    return false;
  if (capturing || diagnosticActive)
    return true;
  if (command == "DIAG_START") {
    oledCompletedFrames = oledTransferErrors = 0;
    wrist.diagnostics.clearForStationaryTest();
    elbow.diagnostics.clearForStationaryTest();
    Serial.println("DIAG_STARTED");
  } else {
    Serial.printf("DIAG_ORDER %s\n", elbowFirst ? "ELBOW_FIRST" : "WRIST_FIRST");
    wrist.diagnostics.dump(wrist);
    elbow.diagnostics.dump(elbow);
    Serial.printf("DIAG_OLED frames=%lu errors=%lu\n", (unsigned long)oledCompletedFrames,
                  (unsigned long)oledTransferErrors);
    Serial.println("DIAG_REPORT_END");
  }
  return true;
}

void readUSB() {
  static String command;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r')
      continue;
    if (c == '\n') {
      command.trim();
      if (!runSensorDiagnostics(command)) {
        runValidationCommand(command);
        if (!capturing && (command.startsWith("DROP_") || command.startsWith("PACK_") ||
                           command == "FILL_COMPACT"))
          refreshArmFreeBytes();
      }
      command = "";
    } else if (command.length() < 160)
      command += c;
  }
}

void finishSwing(int64_t now) {
  if (capturing && now >= startUs + WINDOW_US + PERIOD_US &&
      (compactManualCapture || haveRacketResult ||
       now >= startUs + WINDOW_US + SHADOW_RESULT_WAIT_US)) {
    drainArmSensors();
    wristResult = wrist.history.summarize(startUs);
    elbowResult = elbow.history.summarize(startUs);
    compactShadowCapture =
        !compactManualCapture && haveRacketResult && racketResult.sequence == SHADOW_RESULT;
    if (compactShadowCapture) {
      wristRecordingFlags = elbowRecordingFlags = 0;
      Serial.printf("SHADOW #%lu no recording written\n", (unsigned long)swing);
    } else
      compactSavePhysical();
    capturing = false;
    Serial.printf("XYZ ABS PEAK #%lu wrist=%.3f/%.3f/%.3f elbow=%.3f/%.3f/%.3f g\n",
                  (unsigned long)swing, wristResult.x, wristResult.y, wristResult.z,
                  elbowResult.x, elbowResult.y, elbowResult.z);
    Serial.printf(
        "RESULT #%lu wrist peak=%.3f avg=%.3f n=%lu flags=%u | elbow peak=%.3f avg=%.3f n=%lu flags=%u\n",
        (unsigned long)swing, wristResult.peak, wristResult.average,
        (unsigned long)wristResult.samples, wristResult.flags, elbowResult.peak,
        elbowResult.average, (unsigned long)elbowResult.samples, elbowResult.flags);
  }
}

void updateDisplay(int64_t now) {
  static int64_t lastDraw = 0;
  // Hold the previous OLED frame during capture; update after 1 s completes.
  if (oledRefreshEnabled && haveOLED && !capturing && !diagnosticActive) {
    if (oledFrameOffset == oledFrameBytes && now - lastDraw >= 250000) {
      lastDraw = now;
      drawScreen(now);
    }
    sendOledChunk();
  }
}

void loop() {

  drainArmSensors();
  processRadio();
  readUSB();
  const int64_t now = esp_timer_get_time();
  if (diagnosticActive && now >= diagnosticStart + 3000000)
    finishDiagnostic();
  finishSwing(now);
  static int64_t lastRequest = 0, lastHealth = 0;
  if (now - lastRequest >= 1000000) {
    lastRequest = now;
    requestSync();
  }
  if (!capturing && !diagnosticActive && now - lastHealth >= 1000000) {
    lastHealth = now;
    wrist.checkIdentity();
    elbow.checkIdentity();
  }
  updateDisplay(now);
  yield();
}
