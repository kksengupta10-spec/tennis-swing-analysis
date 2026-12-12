#include "SimpleLab.h"
#include "Gyro.h"
#include <LittleFS.h>
#include <Preferences.h>
#include "RacketStorage.h"
SimpleSensor sensor(18, "RACKET");
uint32_t session = 0, swing = 0;
int64_t triggerUs = 0, lastSwingUs = -3000000, lastArmUs = 0;
bool capturing = false, haveResult = false;
LabPacket result;
// Lab default: retain all gyro-triggered events for review, including light hits.
// Use SHADOW_AUTO_ON for practice sessions that should discard low-impact events.
bool shadowAutoEnabled = false, forceRecording = false;

bool resetSession() {
  if (capturing) {
    Serial.println("SESSION ERROR: swing capture in progress");
    return false;
  }
  Preferences counters;
  if (!counters.begin("strapsense", false)) {
    Serial.println("SESSION ERROR: cannot open saved session counter");
    return false;
  }
  const uint32_t previous = counters.getUInt("last_session", 0);
  const bool saved = previous != UINT32_MAX &&
                     counters.putUInt("last_session", previous + 1) == sizeof(uint32_t);
  counters.end();
  if (!saved) {
    Serial.println("SESSION ERROR: cannot advance saved session counter");
    return false;
  }
  session = previous + 1;
  capturing = haveResult = swingArmed = false;
  lastSwingUs = -3000000;
  Serial.printf("Session %lu ready; wait for arm synchronization, stop, then swing.\n",
                (unsigned long)session);
  return true;
}
void sendEvent() {
  LabPacket p;
  p.type = SWING_EVENT;
  p.session = session;
  p.swing = swing;
  p.t1 = triggerUs;
  sendPacket(p);
}
void sampleGyro(int64_t now) {
  if (!icmAvailable || now - gyroLastReadUs < 10000)
    return;
  gyroLastReadUs = now;
  uint8_t raw[6];
  gyroValid = icmRead(0x33, raw, 6);
  int16_t axes[3] = {};
  if (!gyroValid) {
    bufferGyroSample(now, axes, false);
    swingArmed = false;
    return;
  }
  // The gyro sends two bytes per axis, high byte first.
  float speedSquared = 0;
  for (int axis = 0; axis < 3; ++axis) {
    const int16_t value = int16_t(uint16_t(raw[axis * 2]) << 8 | raw[axis * 2 + 1]);
    axes[axis] = value;
    const float dps = value / 16.4f;
    speedSquared += dps * dps;
  }
  bufferGyroSample(now, axes, true);
  gyroSpeedDps = sqrtf(speedSquared);
  // Wait for the racket to slow down before arming the next swing.
  if (gyroSpeedDps < TRIGGER_DPS / 2) {
    swingArmed = true;
  }
  if (gyroSpeedDps < TRIGGER_DPS || !swingArmed)
    return;
  swingArmed = false;
  if (capturing || now - lastSwingUs < 3000000 || !lastArmUs || now - lastArmUs > 5000000)
    return;
  if (swing == UINT32_MAX)
    return;
  forceRecording = false;
  ++swing;
  triggerUs = lastSwingUs = now;
  capturing = true;
  haveResult = false;
  sendEvent();
  Serial.printf("SWING #%lu gyro=%.1f dps; collect 0..1000ms\n", (unsigned long)swing,
                gyroSpeedDps);
}
void setup() {
  Serial.begin(115200);
  delay(800);
  Serial.println(
      "SIMPLE RACKET V5 WINDOW1500 - GYRO SWING / 0..1000ms TOTAL g + XYZ ABS PEAK");
  racketStorageBegin();
  if (!loadSwingNumber(swing)) {
    Serial.println("SWING COUNTER ERROR");
    while (true)
      delay(1000);
  }
  Serial.printf("Last swing #%lu\n", (unsigned long)swing);
  prepareCS(18);
  SPI.begin(6, 2, 7);
  sensor.begin();
  Wire.begin(8, 9);
  Wire.setClock(400000);
  Wire.setTimeOut(10);
  icmAvailable = startICM20948();
  if (icmAvailable)
    Serial.printf("Gyro ready: trigger %.0f dps, rearm <%.0f dps\n", TRIGGER_DPS,
                  TRIGGER_DPS / 2);
  else
    Serial.println("GYRO ERROR: check ICM I2C8/9 at 0x68 or 0x69; capture disabled");
  if (!beginRadio()) {
    Serial.println("FATAL radio error");
    while (true)
      delay(1000);
  }
  if (!resetSession()) {
    while (true)
      delay(1000);
  }
}
bool runSensorDiagnostics(const String &command) {
  if (command != "DIAG_START" && command != "DIAG_DUMP")
    return false;
  if (capturing) {
    Serial.println("DIAG_BUSY");
    return true;
  }
  if (command == "DIAG_START") {
    sensor.diagnostics.clearForStationaryTest();
    Serial.println("DIAG_STARTED");
  } else {
    sensor.diagnostics.dump(sensor);
    Serial.println("DIAG_REPORT_END");
  }
  return true;
}

void readArmMessages() {
  ReceivedPacket r;
  while (xQueueReceive(radioQueue, &r, 0) == pdTRUE) {
    const LabPacket &p = r.p;
    if (p.type == SYNC_REQUEST) {
      lastArmUs = r.arrived;
      LabPacket reply = p;
      reply.type = SYNC_REPLY;
      reply.session = session;
      reply.t2 = r.arrived;
      reply.t3 = esp_timer_get_time();
      sendPacket(reply);
    } else if (p.type == RESET_REQUEST && p.session == session)
      resetSession();
  }
}

void readUSB() {
  static String command;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r')
      continue;
    if (c == '\n') {
      command.trim();
      if (command == "R")
        resetSession();
      else if ((command == "SHADOW_AUTO_ON" || command == "SHADOW_AUTO_OFF") && !capturing) {
        shadowAutoEnabled = command == "SHADOW_AUTO_ON";
        Serial.printf("SHADOW_AUTO %s\n", shadowAutoEnabled ? "ON" : "OFF");
      } else if ((command == "TEST_TRIGGER" || command == "TEST_SHADOW") &&
                 swing != UINT32_MAX && !capturing && sensor.history.count >= 1000) {
        forceRecording = command == "TEST_TRIGGER";
        ++swing;
        triggerUs = lastSwingUs = esp_timer_get_time();
        capturing = true;
        haveResult = false;
        sendEvent();
        Serial.println("TEST_TRIGGER_SENT raw_sensor_test_not_a_swing");
      } else {
        if (command == "INFO") {
          Serial.printf("LAST_SWING %lu\n", (unsigned long)swing);
          Serial.printf("SHADOW_AUTO %s\n", shadowAutoEnabled ? "ON" : "OFF");
        }
        if (!runSensorDiagnostics(command))
          racketStorageCommand(command);
      }
      command = "";
    } else if (command.length() < 120)
      command += c;
  }
}

void repeatSwingMessage(int64_t now) {
  static int64_t lastEvent = 0;
  if ((capturing || haveResult) && now - triggerUs < WINDOW_US + 200000 &&
      now - lastEvent >= 30000) {
    lastEvent = now;
    if (haveResult && result.sequence == SHADOW_RESULT)
      sendPacket(result);
    else
      sendEvent();
  }
}

void finishSwing(int64_t now) {
  if (capturing && now >= triggerUs + WINDOW_US + PERIOD_US) {
    sensor.drain();
    WindowStats stats = sensor.history.summarize(triggerUs);
    const bool shadow =
        shadowAutoEnabled && !forceRecording && sensor.history.isLowImpact(triggerUs, stats);
    if (!shadow)
      stats.flags |= saveRacketRecording(sensor.history, session, swing, triggerUs);
    result = LabPacket();
    result.type = SWING_RESULT;
    result.session = session;
    result.swing = swing;
    putStats(result, stats);
    if (shadow) {
      result.sequence = SHADOW_RESULT;
      // Send the decision before syncing the swing counter to flash.
      sendPacket(result);
      Serial.printf("SHADOW #%lu no recording written\n", (unsigned long)swing);
    }
    if (!storeSwingNumber(swing))
      Serial.println("SWING COUNTER ERROR: cannot persist last swing");
    Serial.printf("XYZ ABS PEAK #%lu racket=%.3f/%.3f/%.3f g\n", (unsigned long)swing,
                  stats.x, stats.y, stats.z);
    capturing = false;
    haveResult = true;
    sendPacket(result);
    Serial.printf("RESULT #%lu peak=%.3f avg=%.3f g n=%lu flags=%u\n", (unsigned long)swing,
                  stats.peak, stats.average, (unsigned long)stats.samples, stats.flags);
  }
}

void sendLiveReadings(int64_t now) {
  static int64_t lastLive = 0;
  if (now - lastLive >= 250000) {
    lastLive = now;
    LabPacket p;
    p.type = LIVE;
    p.session = session;
    p.swing = swing;
    p.x = sensor.x;
    p.y = sensor.y;
    p.z = sensor.z;
    p.gyro = gyroSpeedDps;
    p.flags = sensor.liveFault;
    if (sensor.fresh(now))
      p.flags |= VALID;
    if (gyroValid && now - gyroLastReadUs < 100000)
      p.flags |= GYRO_OK;
    sendPacket(p);
    if (haveResult)
      sendPacket(result); // Retry lost result packets.
  }
}

void loop() {

  sensor.drain();
  readArmMessages();
  readUSB();
  const int64_t now = esp_timer_get_time();
  sampleGyro(now);
  static int64_t lastHealth = 0;
  repeatSwingMessage(now);
  finishSwing(now);
  sendLiveReadings(now);
  if (!capturing && now - lastHealth >= 1000000) {
    lastHealth = now;
    sensor.checkIdentity();
  }
  yield();
}
